"""Build 2 traced SIL variants plus the current desktop node, without changing controller parameters."""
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
        for tag in ['fixed','dynamic','current']:
            out=work/'build'/tag
            out.mkdir(exist_ok=True,parents=True)
            text=code if tag!='fixed' else code.replace('g_qe = pitchEffectiveness(imu.localAirspeed);','g_qe = indi_pitch_effectiveness;')
            (out/'law.cpp').write_text(text,encoding='utf8')
            mapping={}
            if tag!='current':
                # Kept in memory until the service asks for the final cycle count. No file I/O in the control loop.
                record="""#include <cstdio>
#include "config/aircraft_config.h"
static float traceData[25000][10];
static unsigned nTrace=0;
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
                text=record+text
                assert text.count('  delta_e_step_rad = constrain(')==1
                text=text.replace('  delta_e_step_rad = constrain(','''  if (nTrace < 25000) {
    float *row=traceData[nTrace++];
    row[0]=float(sampleUs);row[1]=imu.localAirspeed;row[2]=g_qe;
    row[3]=q_dot_ref_rad_s2;row[4]=imu.ang_acc[1];row[5]=delta_delta_e_rad;
    row[6]=delta_e_hat_rad;row[7]=float(delta_e_step_rad>delta_e_step_max_rad || delta_e_step_rad < -delta_e_step_max_rad);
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
                mapping={src:traced,node:out/node.name}
            build.sources=lambda:[mapping.get(x,x) for x in sources]
            with tempfile.TemporaryDirectory(dir=work) as tmp:build.build(compiler,3,Path(tmp),out)
            assert len({sha(out/f'node_{j}.dll') for j in (1,2,3)})==1
            info[tag]=dict(law=sha(out/'law.cpp'),node=sha(out/'node_1.dll'),parameters=sha(out/'parameters.tsv'))
    finally:build.sources=old
    assert len({d['parameters'] for d in info.values()}|{sha(H/'build/sil/n3/parameters.tsv')})==1
    assert len({d['node'] for d in info.values()})==3
    assert info['current']['law']==info['dynamic']['law']
    (work/'build/manifest.json').write_text(json.dumps(info,indent=2),encoding='utf8')
    print('Validated both laws and the uninstrumented node.')
if __name__=='__main__':compile_all(sys.argv[1],Path(sys.argv[2]).resolve())
