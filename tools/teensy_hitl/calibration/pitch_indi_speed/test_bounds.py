"""Compile the exact controller helper for the edge checks, separate from the 10-20 m/s SIL manoeuvres."""
from pathlib import Path
import subprocess,tempfile,sys,os
root=Path(__file__).resolve().parents[2]
source=root.parents[1]/'src'
cpp=(source/'control/pitch_indi/pitch_indi_controller.cpp').read_text(encoding='utf8')
start=cpp.index('float pitchEffectiveness(')
function=cpp[start:cpp.index('\n}',start)+2]
test='''#include <Arduino.h>
#include "air_sensor/airspeed_filter.h"
#include <cstdio>
#include <limits>
#include <initializer_list>
#include "parameters/control_parameters.h"
float ControlParameters::indi_pitch_effectiveness = -275.768f;
float ControlParameters::indi_pitch_eff_ref_mps = 15.f;
float ControlParameters::airspeed_min = 10.f;
float ControlParameters::airspeed_max = 20.f;
using namespace ControlParameters;
'''+function+'''
int main() {
  const float values[] = {-1, 0, 7.5f, 9.999f, 10, 12, 15, 17.5f, 20, 20.01f, 22.2f,
                          std::numeric_limits<float>::infinity(),std::numeric_limits<float>::quiet_NaN()};
  const double expected[] = {-1,10,10,10,10,12,15,17.5,20,20,20,-1,-1};
  for(float ref : {10.f, 12.5f, 15.f, 17.5f, 20.f}) {
    indi_pitch_eff_ref_mps = ref;
    for (unsigned j=0;j<sizeof(values)/sizeof(*values);j++) {
      const float g=pitchEffectiveness(values[j]);
      const double ratio=expected[j]<0 ? 1.0 : expected[j]/ref;
      if(!finiteAirspeedValue(g) || std::abs(g + 275.768*ratio*ratio) > .0002)return 1;
    }
    if(pitchEffectiveness(ref)!=indi_pitch_effectiveness)return 2;
    std::printf("Reference %g m/s OK\\n",double(ref));
  }
  airspeed_min = 12.f;
  airspeed_max = 18.f;
  if (pitchEffectiveness(11.f) != pitchEffectiveness(12.f) ||
      pitchEffectiveness(19.f) != pitchEffectiveness(18.f)) return 3;
  airspeed_min = 19.f;
  if (pitchEffectiveness(12.f) != indi_pitch_effectiveness) return 4;
}
'''
compiler=Path(sys.argv[1])
env=os.environ.copy()
env['PATH']=str(compiler.parent)+os.pathsep+env['PATH']
(root/'_work').mkdir(exist_ok=True)
with tempfile.TemporaryDirectory(dir=root/'_work') as tmp:
    d=Path(tmp)
    (d/'check.cpp').write_text(test,encoding='utf8')
    for flag in ['-O2','-ffast-math']:
        subprocess.run([compiler,'-std=c++17','-O2',flag,'-DCOFLY_BUILD_HIL=1','-DCOFLY_BUILD_SIL=1','-DCOFLY_AIRCRAFT_COUNT=3',
            '-I'+str(root/'host/sil/include'),'-I'+str(source),'-static','check.cpp','-o','check.exe'],cwd=d,env=env,check=True)
        print(flag,subprocess.check_output([d/'check.exe'],cwd=d,env=env,text=True))
    print('PASS: both endpoints, clipping, unavailable airspeed and interior values.')
