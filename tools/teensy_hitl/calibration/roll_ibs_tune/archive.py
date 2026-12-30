"""Check isolation of each trial and retain all time histories, profiles and protocol logs."""
import shutil, hashlib, json, csv, zipfile, subprocess
from metrics import *
from prepare import TRIALS
def sync(src,dst):
    dst.parent.mkdir(exist_ok=True,parents=True)
    if not dst.exists() or dst.stat().st_mtime_ns!=src.stat().st_mtime_ns:shutil.copy2(src,dst)
def stage():
    configs=[];matches=[];sessions=set()
    for p in W.glob('*/*/complete.txt'):
        tag=p.parent.name;sc=p.parent.parent.name
        a=tag.removesuffix('_stock')
        src=p.parent
        dest=O/'records'/sc/tag
        raw=next(csv.DictReader((src/'metrics.csv').open()))
        sid=raw['session']
        assert sid not in sessions and raw['pitch']=='0' and int(raw['roll'])==(1 if a=='pid' else 2)
        sessions.add(sid)
        assert len(list(src.glob('rt_run_*sid'+sid+'.mat')))==1
        for f in src.glob('*.csv'): sync(f,dest/f.name)
        for f in (p,next(src.glob('tp*/sil.json'))):sync(f,dest/f.name)
        cfg=np.loadtxt(p)
        np.testing.assert_allclose(cfg,TRIALS[a])
        for b in 'ABC':
            base=read((H/'plants/flexible/params'/b/'params.cfg').read_bytes(),b)
            profile=W/'profiles'/a/b/'params.cfg'
            val=read(profile.read_bytes(),b)
            assert val=={**base,'airspeed_control_enabled:int':'0','roll_controller:int':raw['roll']}
            sync(profile,O/'profiles'/a/b/'params.cfg.sil')
            log=next(src.glob('sil_*sid'+sid+'/'+b+'/datalog.csv'))
            sync(log,dest/b/'datalog.csv')
        sync(W/'profiles'/a/'test.txt',O/'profiles'/a/'test.txt')
        configs.append(dict(scenario=sc,profile=tag,session=sid,pitch_PID=True,
            **dict(zip(['k1','k2','acc_rad_s2','filter_s','jerk_rad_s3','common','opposing','outer_only'],cfg if a!='pid' else ['']*8))))
        if a!=tag:
            for f in src.glob('*.csv'):
                if f.name=='metrics.csv':continue
                assert f.read_bytes()==(src.parent/a/f.name).read_bytes()
                matches.append(dict(profile=a,trace=f.name,sha256=hashlib.sha256(f.read_bytes()).hexdigest()))
    assert len(matches)==12
    write(O/'tables/stock_verification.csv',matches)
    write(O/'tables/configurations.csv',configs)
    sync(W/'build/sha256.json',O/'code/sha256.json')
    for f in D.iterdir():
        if f.is_file():sync(f,O/'code'/f.name)
    sync(D.parent/'pitch_indi_joint/profiles.py',O/'code/dependencies/profiles.py')
    for f in W.glob('*.log'):sync(f,O/'audit'/f.name)
    print(len(configs),'verified sessions. Source and isolated build baseline matched.',flush=True)
if __name__=='__main__':stage()
