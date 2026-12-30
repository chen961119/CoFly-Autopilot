"""Build both SIL libraries from the same tree. Only the INDI outer-loop P differs."""
from pathlib import Path
import sys,hashlib,json,tempfile,shutil
H=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(H/'host/sil'))
import build
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def compile_both(compiler,work):
    assert build.aircraft_count()==3
    src=build.SRC/'control/pitch_indi/pitch_indi_controller.cpp'
    sources=list(build.sources())
    assert sources.count(src)==1
    work.mkdir(exist_ok=True,parents=True)
    p5=src.read_bytes()
    assert p5.count(b'imu.att[1]) * 5.0f')==1
    p3=p5.replace(b'imu.att[1]) * 5.0f',b'imu.att[1]) * 3.0f').replace('俯仰角外环增益为 5 /s'.encode(),'俯仰角外环增益为 3 /s'.encode())
    old=build.sources
    info={}
    try:
        for tag,raw in [('p3',p3),('p5',p5)]:
            out=work/'build'/tag
            out.mkdir(exist_ok=True,parents=True)
            snapshot=out/src.name
            snapshot.write_bytes(raw)
            actual=src if tag=='p5' else snapshot
            build.sources=lambda:[actual if x==src else x for x in sources]
            with tempfile.TemporaryDirectory(dir=work) as tmp:
                build.build(compiler,3,Path(tmp),out)
            assert len({sha(out/f'node_{j}.dll') for j in (1,2,3)})==1
            info[tag]=dict(source=sha(snapshot),node=sha(out/'node_1.dll'),parameters=sha(out/'parameters.tsv'))
    finally:build.sources=old
    assert info['p3']['parameters']==info['p5']['parameters']==sha(H/'build/sil/n3/parameters.tsv')
    assert info['p3']['node']!=info['p5']['node']
    (work/'build/manifest.json').write_text(json.dumps(info,indent=2),encoding='utf8')
    print(info)
if __name__=='__main__':compile_both(sys.argv[1],Path(sys.argv[2]).resolve())
