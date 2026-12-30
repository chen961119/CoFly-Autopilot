"""Build a desktop-only probe. Leave the virtual parameter schema unchanged."""
from pathlib import Path
import sys,hashlib,json,tempfile
H=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(H/'host/sil'))
import build
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def compile_all(compiler,work):
    assert build.aircraft_count()==3
    src=build.SRC/'control/pitch_indi/pitch_indi_controller.cpp'
    node=H/'host/sil/node.cpp'
    sources=list(build.sources())
    assert sources.count(src)==sources.count(node)==1
    work.mkdir(exist_ok=True,parents=True)
    code=src.read_text(encoding='utf8')
    assert code.count('imu.att[1]) * 5.0f')==1
    assert code.count('g_qe = pitchEffectiveness(imu.localAirspeed);')==1
    old=build.sources
    info={}
    try:
        for tag in ['pairedlead']:
            out=work/'build'/tag
            out.mkdir(exist_ok=True,parents=True)
            text=code
            (out/'law.cpp').write_text(text,encoding='utf8')
            mapping={}
            if tag!='current':
                # Kept in memory until the service asks for the final cycle count. No file I/O in the control loop.
                record="""#include <cstdio>
#include <cstdlib>
#include <initializer_list>
#include "config/aircraft_config.h"
float traceData[25000][14];
unsigned nTrace=0;
void writeAirTrace(){
  char path[2048];
  std::snprintf(path,sizeof(path),R"file(_TRACE_ROOT_/air_%d.bin)file",int(aircraftId()));
  if(auto *f=std::fopen(path,"wb")){
    std::fwrite(traceData,sizeof(traceData[0]),nTrace,f);
    std::fclose(f);
  }
}
"""
                record=record.replace('_TRACE_ROOT_',out.as_posix().replace('%','%%'))
                text=record+'#include "imu/filters.h"\n'+text
                text=text.replace('  float delta_e_cmd_rad = delta_e_hat_rad + delta_delta_e_rad;', '''  static PX4LowPassFilter2p matchedGyro,matchedAccel;
  if(count==0){
    const char* ay=std::getenv("COFLY_TEST_ACC_HZ");
    matchedGyro.set_cutoff_frequency(500.f,40.f);
    matchedAccel.set_cutoff_frequency(500.f,ay?float(std::atof(ay)):20.f);
  }
  const float hatAligned=matchedAccel.apply(matchedGyro.apply(delta_e_hat_rad));
  float delta_e_cmd_rad = hatAligned + delta_delta_e_rad;''')
                before='pitch_des_local_rate_lpf_fc, count == 0, Units::toRadians(10.0f));'
                assert text.count(before)==1
                text=text.replace(before,'pitch_des_local_rate_lpf_fc, count == 0, Units::toRadians(testReferenceLimit()));')
                text=text.replace('namespace {','''namespace {
float testReferenceLimit(){
    static const float limit = [](){ const char* x=std::getenv("COFLY_REF_LIMIT");return x?float(std::atof(x)):10.f;}();
    return limit;
}''',1)
                text=text.replace('  out.q_dot_ref = q_dot_ref_rad_s2;', '''    // Only active in the desktop excitation run. Time is local to one SIL session.
  static const float kacc = [](){ const char* k=std::getenv("COFLY_SIL_KACC");return k?float(std::atof(k)):0.7f;}();
  static const bool probe = std::getenv("COFLY_SIL_PROBE")!=nullptr;
  int injection=0;
  if (probe) {
    for (unsigned t0: {2000000u, 15000000u}) {
      const unsigned t=sampleUs-t0;
      if(t<640000u && std::getenv("COFLY_TEST_ALPHA")){
        injection=1;
        q_dot_ref_rad_s2=Units::toRadians((t<160000u||t>=480000u)?45.f:-45.f);
      }
      if (t>=2000000u && t<3500000u){
        injection=2;
        q_ref_rad_s=Units::toRadians(t<2500000u?5.f:(t<3000000u?-5.f:0.f));
        q_dot_ref_rad_s2=indi_pitch_q_gain*(q_ref_rad_s-q_f_rad_s);
      }
    }
  }
  out.q_dot_ref = q_dot_ref_rad_s2;''')
                assert text.count('indi_pitch_increment_gain * (q_dot_ref_rad_s2 - imu.ang_acc[1])')==1
                text=text.replace('indi_pitch_increment_gain * (q_dot_ref_rad_s2 - imu.ang_acc[1])','kacc * (q_dot_ref_rad_s2 - imu.ang_acc[1])')
                assert text.count('  delta_e_step_rad = constrain(')==1
                text=text.replace('  delta_e_step_rad = constrain(','''  if (nTrace < 25000) {
    float *row=traceData[nTrace++];
    row[0]=float(sampleUs);row[1]=imu.localAirspeed;row[2]=g_qe;
    row[10]=q_ref_rad_s;row[11]=q_f_rad_s;row[12]=kacc;row[13]=float(injection);
    row[3]=q_dot_ref_rad_s2;row[4]=imu.ang_acc[1];row[5]=delta_delta_e_rad;
    row[6]=hatAligned;row[7]=float(delta_e_step_rad>delta_e_step_max_rad || delta_e_step_rad < -delta_e_step_max_rad);
  }
  delta_e_step_rad = constrain(''')
                text=text.replace('  delta_e_cmd_rad = delta_e_cmd_prev_rad + delta_e_step_rad;', '''  delta_e_cmd_rad = delta_e_cmd_prev_rad + delta_e_step_rad;
  traceData[nTrace-1][8]=float(delta_e_cmd_rad>down_rad || delta_e_cmd_rad < -up_rad);''')
                text=text.replace('  delta_e_cmd_prev_rad = delta_e_cmd_rad;', '''  traceData[nTrace-1][9]=delta_e_cmd_rad;
  delta_e_cmd_prev_rad = delta_e_cmd_rad;''')
                traced=out/src.name
                traced.write_text(text,encoding='utf8')
                node_text=node.read_text(encoding='utf8')
                sig='SIL_API uint32_t sil_cycles(){'
                assert node_text.count(sig)==1
                (out/node.name).write_text(node_text.replace(sig,'void writeAirTrace();\n'+sig+'writeAirTrace();'),encoding='utf8')
                pid=build.SRC/'control/pitch_pid/pitch_pid_controller.cpp'
                pt=pid.read_text(encoding='utf8')
                pt='#include <cstdlib>\n#include <initializer_list>\nextern float traceData[25000][14];\nextern unsigned nTrace;\n'+pt
                pt=pt.replace('  out.rateTarget = pid.target();','''  const unsigned t=nTrace*2000u;
  int mode=0;
  if(std::getenv("COFLY_SIL_PROBE")){
    for(unsigned t0:{4000000u,17000000u}){
      const unsigned dt=t-t0;
      if(dt<1500000u){
        pid.setRateTarget(Units::toRadians(dt<500000u?5.f:(dt<1000000u?-5.f:0.f)),1.f);
        mode=2;
      }
    }
  }
  out.rateTarget = pid.target();''')
                pt=pt.rstrip()[:-1]+'''
  float* row=traceData[nTrace++];
  row[0]=float(t); row[1]=imu.localAirspeed; row[4]=imu.ang_acc[1];
  row[9]=-out.pidOutput*Units::toRadians(20.f);
  row[10]=out.rateTarget; row[11]=imu.ang_vel_filtered[1];row[13]=float(mode);
}
'''
                (out/pid.name).write_text(pt,encoding='utf8')
                sens=build.SRC/'sensors/sensor_processing.cpp'
                t=sens.read_text(encoding='utf8')
                pattern='constexpr float cutoffHz[] = {100.0f, 20.0f, 100.0f};'
                assert t.count(pattern)==1
                alt='const char* cfgY = std::getenv("COFLY_TEST_ACC_HZ"); const float cutoffHz[] = {100.0f, cfgY?float(std::atof(cfgY)):20.f, 100.0f};'
                (out/sens.name).write_text('#include <cstdlib>\n'+t.replace(pattern,alt),encoding='utf8')
                mapping={src:traced,node:out/node.name,pid:out/pid.name,sens:out/sens.name}
            build.sources=lambda:[mapping.get(x,x) for x in sources]
            with tempfile.TemporaryDirectory(dir=work) as tmp:build.build(compiler,3,Path(tmp),out)
            assert len({sha(out/f'node_{j}.dll') for j in (1,2,3)})==1
            info[tag]=dict(law=sha(out/'law.cpp'),node=sha(out/'node_1.dll'),parameters=sha(out/'parameters.tsv'))
    finally:build.sources=old
    assert len({d['parameters'] for d in info.values()}|{sha(H/'build/sil/n3/parameters.tsv')})==1
    assert len({d['node'] for d in info.values()})==1
    (work/'build/pairedlead.json').write_text(json.dumps(info,indent=2),encoding='utf8')
    print('Built reference-slope SIL diagnostic node.')
if __name__=='__main__':compile_all(sys.argv[1],Path(sys.argv[2]).resolve())
