"""Compile the exact controller helper for the edge checks, separate from the 10-20 m/s SIL manoeuvres."""
from pathlib import Path
import subprocess,tempfile,sys,os
root=Path(__file__).resolve().parents[2]
source=root.parents[1]/'src'
cpp=(source/'control/pitch_indi/pitch_indi_controller.cpp').read_text(encoding='utf8')
function=cpp[cpp.index('float pitchEffectiveness('):cpp.index('float elevatorTravelRad(')]
test='''#include <Arduino.h>
#include "air_sensor/airspeed_filter.h"
#include <cstdio>
#include <limits>
float indi_pitch_effectiveness = -275.768f;
'''+function+'''
int main() {
  const float values[] = {-1, 0, 7.5f, 9.999f, 10, 12, 15, 17.5f, 20, 20.01f, 22.2f,
                          std::numeric_limits<float>::infinity(),std::numeric_limits<float>::quiet_NaN()};
  const double expected[] = {15,10,10,10,10,12,15,17.5,20,20,20,15,15};
  for (unsigned j=0;j<sizeof(values)/sizeof(*values);j++) {
     const float g=pitchEffectiveness(values[j]);
     if(!finiteAirspeedValue(g) || std::abs(g + 275.768*expected[j]*expected[j]/225.0) > .0001)return 1;
     std::printf("%g %.6f\\n",double(values[j]),double(g));
  }
}
'''
compiler=Path(sys.argv[1])
env=os.environ.copy()
env['PATH']=str(compiler.parent)+os.pathsep+env['PATH']
with tempfile.TemporaryDirectory(dir=root/'_work') as tmp:
    d=Path(tmp)
    (d/'check.cpp').write_text(test,encoding='utf8')
    for flag in ['-O2','-ffast-math']:
        subprocess.run([compiler,'-std=c++17','-O2',flag,'-DCOFLY_BUILD_HIL=1','-DCOFLY_BUILD_SIL=1','-DCOFLY_AIRCRAFT_COUNT=3',
            '-I'+str(root/'host/sil/include'),'-I'+str(source),'-static','check.cpp','-o','check.exe'],cwd=d,env=env,check=True)
        print(flag,subprocess.check_output([d/'check.exe'],cwd=d,env=env,text=True))
    print('PASS: both endpoints, clipping, unavailable airspeed and interior values.')
