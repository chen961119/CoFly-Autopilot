"""Rebuild the matched SIL candidate from uninstrumented production sources."""
from pathlib import Path
import sys,hashlib,json,tempfile,shutil
H=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(H/'host/sil'))
import build
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def compile_all(compiler,work):
    assert build.aircraft_count()==3
    src=build.SRC/'control/pitch_indi/pitch_indi_controller.cpp'
    sources=list(build.sources())
    assert sources.count(src)==1
    code=src.read_text(encoding='utf8')
    marker='  float delta_e_cmd_rad = delta_e_hat_rad + delta_delta_e_rad;'
    assert code.count(marker)==1 and code.count('Units::toRadians(10.0f)')==1
    code='''#if !defined(COFLY_BUILD_SIL) || !COFLY_BUILD_SIL
#error This experiment is only valid for the desktop SIL.
#endif
#include "imu/filters.h"
'''+code.replace(marker,'''  // One controller per SIL DLL. Match both measurement filters on the estimated surface.
  static PX4LowPassFilter2p matchedGyro, matchedAccel;
  if (count == 0) {
    matchedGyro.set_cutoff_frequency(500.f, 40.f);
    matchedAccel.set_cutoff_frequency(500.f, 20.f);
  }
  const float aligned = matchedAccel.apply(matchedGyro.apply(delta_e_hat_rad));
  float delta_e_cmd_rad = aligned + delta_delta_e_rad;''')
    code=code.replace('Units::toRadians(10.0f)','Units::toRadians(85.0f)')
    assert code.count('indi_pitch_cmd_lpf_fc_hz, dt, count == 0);')==1
    code=code.replace('indi_pitch_cmd_lpf_fc_hz, dt, count == 0);','0.f, dt, count == 0); // SIL paired-filter experiment')
    out=work/'build/clean'
    out.mkdir(exist_ok=True,parents=True)
    dest=out/src.name
    dest.write_text(code,encoding='utf8')
    old=build.sources
    try:
        build.sources=lambda:[dest if x==src else x for x in sources]
        with tempfile.TemporaryDirectory(dir=work) as tmp:build.build(compiler,3,Path(tmp),out)
    finally:build.sources=old
    assert len({sha(out/f'node_{j}.dll') for j in (1,2,3)})==1
    assert sha(out/'parameters.tsv')==sha(H/'build/sil/n3/parameters.tsv')
    info=dict(original=sha(src),law=sha(dest),node=sha(out/'node_1.dll'),parameters=sha(out/'parameters.tsv'))
    (work/'build/clean.json').write_text(json.dumps(info,indent=2),encoding='utf8')
    shutil.copytree(work/'profiles/prev',work/'profiles/clean',dirs_exist_ok=True)
if __name__=='__main__':compile_all(sys.argv[1],Path(sys.argv[2]).resolve())
