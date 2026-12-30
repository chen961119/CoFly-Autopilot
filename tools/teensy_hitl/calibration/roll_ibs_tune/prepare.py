"""Create isolated three-board SIL builds. Keep all firmware and default DLLs intact."""
from pathlib import Path
import sys, tempfile, json, hashlib
D = Path(__file__).resolve().parent
H = D.parents[1]
W = H/'runs/roll_ibs_tune_work'
sys.path[:0]=[str(H/'host/sil'),str(D.parent/'pitch_indi_joint')]
import build
from profiles import patched, read
# k1, k2, angle acceleration, TD horizon, jerk, common, opposing, outer boards only
BASE=[.5,6,6,.14,130,.20,.10,0]
TRIALS={'stock24':[.5,24,6,.14,130,.20,.20,0],
        'pid':BASE,'base':BASE,'two':BASE[:-1]+[1],
        'k':[3,10,6,.14,130,.20,.10,0],
        'td':[.5,6,10,.10,180,.20,.10,0],
        'fast':[3,10,10,.10,180,.20,.10,0],
        'gain':[3,10,10,.10,180,.28,.10,0],
        'firm':[5,14,12,.085,220,.25,.08,0]}
TRIALS.update({
    'shaped':[.5,24,4.5,.115,130,.20,.10,0],
    'q18':[1,18,8,0.11,180,0.2,0.1,0],
    'q30':[1,30,8,0.11,180,0.2,0.1,0],
    'q40':[1,40,8,0.11,180,0.2,0.1,0],
    'q22g':[1.5,22,8,0.11,180,0.31,0.1,0],
    'q22':[1.5,22,8,0.11,180,0.2,0.1,0],
    'q28s':[0.7,28,6,0.13,130,0.28,0.1,0],
    'q32s':[0.5,32,6,0.14,130,0.2,0.1,0],
    'c24':[0.5,24,6,0.14,130,0.2,0.1,0],
    'c36':[0.5,36,5,0.15,130,0.2,0.1,0],
    'c40':[0.5,40,4,0.15,130,0.2,0.1,0],
    'c44':[0.5,44,4,0.14,130,0.2,0.1,0],
    'c32':[0.5,32,5,0.13,130,0.2,0.1,0],
    'c52':[0.5,52,4,0.145,130,0.2,0.1,0],
    'two24':[0.5,24,6,0.14,130,0.2,0.1,1],
    'two32':[0.5,32,6,0.14,130,0.2,0.1,1],
})
def change(s,a,b):
    assert s.count(a)==1,a
    return s.replace(a,b)
def compile_nodes(compiler, *, current_allocator=False):
    dst=W/'build/sil/n3'
    dst.mkdir(exist_ok=True,parents=True)
    sources=list(build.sources())
    mapping={}
    specs={'roll_ibs_controller.cpp':[('constexpr float k1 = 0.5f, k2 = 24.0f;', 'const float k1 = trial(0), k2 = trial(1);')],
    'roll_command_model.cpp':[('constexpr float maxAcceleration = 6.0f;', 'const float maxAcceleration = trial(2);'),('constexpr float filterTime = 0.14f;', 'const float filterTime = trial(3);'),('constexpr float maxJerk = 130.0f;', 'const float maxJerk = trial(4);')],
    }
    if not current_allocator:
        # Reproduce the archived trials without putting a legacy mode in flight code.
        specs['ibs_master_mixer.cpp']=[]
    for p in sources:
        if p.name not in specs:continue
        s=p.read_text(encoding='utf8')
        if p.name=='ibs_master_mixer.cpp':
            i=s.index('  const float center = ')
            j=s.index('  servo.update(',i)
            s=s[:i]+(D/'legacy_allocation.inc').read_text(encoding='utf8')+'\n'+s[j:]
        for a,b in specs[p.name]:s=change(s,a,b)
        out=dst/p.name
        out.write_text('''#include <cstdlib>
static float trial(int i){
    static const char* names[]={"IBS_K1","IBS_K2","IBS_ACC","IBS_TIME","IBS_JERK","","","IBS_TWO"};
    static const float v[]={float(std::atof(std::getenv(names[0]))),float(std::atof(std::getenv(names[1]))),
       float(std::atof(std::getenv(names[2]))),float(std::atof(std::getenv(names[3]))),
       float(std::atof(std::getenv(names[4]))),0,0,float(std::atof(std::getenv(names[7])))};
    return v[i];
}
'''+s,encoding='utf8')
        mapping[p]=out
    assert len(mapping)==len(specs)
    original=build.sources
    try:
        build.sources=lambda:[mapping.get(p,p) for p in sources]
        with tempfile.TemporaryDirectory(dir=W) as tmp:build.build(compiler,3,Path(tmp),dst)
    finally:
        build.sources=original
    assert (dst/'parameters.tsv').read_bytes()==(H/'build/sil/n3/parameters.tsv').read_bytes()
    loop=W/'host/interfaces'
    loop.mkdir(exist_ok=True,parents=True)
    (loop/'coflyLoopback.m').write_bytes((H/'host/interfaces/coflyLoopback.m').read_bytes())
    (W/'host/sil').mkdir(exist_ok=True)
    code=(H/'host/sil/sil_boards.py').read_text(encoding='utf8')
    code=change(code,"self.stats = dict(board=board,", """self.stats = dict(ibs=[os.environ['IBS_'+k] for k in ['K1','K2','ACC','TIME','JERK','TWO']],board=board,""")
    (W/'host/sil/sil_boards.py').write_text(code,encoding='utf8')
    (W/'build/sha256.json').write_text(json.dumps({str(p.relative_to(H.parent.parent)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [*sources,*mapping.values(),dst/'node_1.dll',H/'plants/flexible/data/case3.bin',H/'build/flexible_sfun.mexw64']},indent=2))
def prepare(trials):
    for tag,v in trials.items():
        for b in 'ABC':
            ref=H/'plants/flexible/params'/b/'params.cfg'
            raw=ref.read_bytes()
            m=read(raw,b)
            assert m['roll_controller:int']=='1' and m['pitch_controller:int']=='0'
            overrides={'airspeed_control_enabled:int':'0','roll_controller:int':'1' if tag.startswith('pid') else '2'}
            if tag.endswith('_indi'):
                overrides.update({'pitch_controller:int':'1','indi_pitch_q_gain:float':'28','indi_pitch_effectiveness:float':'-275.768'})
            cfg=patched(raw,b,overrides)
            folder=W/'profiles'/tag/b
            folder.mkdir(exist_ok=True,parents=True)
            for p,data in [(folder/'params.cfg',cfg),(folder.parent/'test.txt',(' '.join(map(str,v))+'\n').encode())]:
                if p.exists():assert p.read_bytes()==data
                else:p.write_bytes(data)
if __name__=='__main__':
    prepare(TRIALS)
    if len(sys.argv)>1:compile_nodes(sys.argv[1])
