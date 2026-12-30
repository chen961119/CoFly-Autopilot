"""Collect and audit independent flexible three-board SIL trials of the pitch INDI."""
from pathlib import Path
from profiles import TRIALS,validate,read
import csv,sys,shutil,json
import numpy as np

CASES={
 'indiTune':('两次抬头与回落',26,[4,7,18,21],'0/0/3/.25  4/0/5/.25  6/0/5/.32  7/0/3/.32  12/0/3/.42  16/0/3/.35  18/0/5/.35  21/0/3/.35'),
 'pitchOnly':('定油门阶跃',18,[6,10],'0/0/3/.30  6/0/5/.30  10/0/3/.30'),
 'pitchHigh':('升速后阶跃',32,[20,24],'0/0/3/.25  6/0/3/.32  12/0/3/.42  16/0/3/.35  20/0/5/.35  24/0/3/.35'),
 'speed20':('升速驻留',42,[],'0/0/3/.25  6/0/3/.32  12/0/3/.42  16.4/0/3/.36  30/0/3/.24'),
 'challenge':('联合机动',18,[2,8,11,14],'0/0/3/.28  2/8/4/.32  5/-8/4/.32  8/0/3/.28  11/0/6/.37  14/0/3/.30'),
 'roll20':('高速滚转',30,[],'0/0/3/.25  6/0/3/.32  12/0/3/.42  16/0/3/.35  18/5/3/.35  21/-5/3/.35  24/0/3/.35')}
CASES={k:CASES[k] for k in ['pitchHigh','speed20','pitchOnly','indiTune','challenge','roll20']}
FILES={'tracking':(50,4),'response':(500,15),'elevator':(500,10),'aileron':(500,13),'segments':(50,7)}
def rows(f):
    with f.open(encoding='utf-8-sig',newline='') as g:return list(csv.DictReader(g))
def write(path,items):
    path.parent.mkdir(parents=True,exist_ok=True)
    with path.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(items[0]));w.writeheader();w.writerows(items)
def cp(a,b):
    b.parent.mkdir(parents=True,exist_ok=True)
    if not b.exists() or b.read_bytes()!=a.read_bytes():shutil.copy2(a,b)
def load(f,T,hz,cols):
    a=np.loadtxt(f,skiprows=1,delimiter=',')
    assert a.shape==(T*hz,cols) and np.isfinite(a).all(),(f,a.shape)
    np.testing.assert_allclose(a[:,0],np.arange(T*hz)/hz,rtol=0,atol=1e-7)
    return a
def calc(out,work=None):
    if work:
        for tag in TRIALS:
            for b in 'ABC':
                v=Path('profiles')/tag/b/'params.cfg'
                cp(work/v,out/v)
    cfg={}
    for tag in TRIALS:
        get=lambda k,b:(out/'profiles'/k/b/'params.cfg').read_bytes()
        cfg[tag]=[validate(get(tag,b),b,tag,read(get('pid',b),b)) for b in 'ABC']
    for b in 'ABC':assert get('p3',b)==get('p5',b)
    anchors={}
    setup=[];results=[];steps=[];win=[];channels=[];controls=[];refs={};sessions=set()
    for sc,(title,T,starts,plan) in CASES.items():
        for tag in TRIALS:
            d=out/'records'/sc/tag
            indi=tag!='pid'
            if work:
                src=work/sc/tag
                if not (src/('indi.csv' if indi else 'segments.csv')).is_file():break
                for k in [*FILES,'metrics']+(['indi'] if indi else []):cp(src/(k+'.csv'),d/(k+'.csv'))
            log,=rows(d/'metrics.csv')
            assert log['pitch']==str(int(indi)) and log['roll']=='1' and log['label']==tag
            sid=log['session']
            assert sid not in sessions
            sessions.add(sid)
            if work:
                assert len(list(src.glob('sil_*sid'+sid)))==1 and len(list(src.glob('rt_run_*sid'+sid+'.mat')))==1
                summaries=list(src.glob('tp*/sil.json'))
                assert len(summaries)==1
                cp(summaries[0],d/'sil.json')
            nodes=json.loads((d/'sil.json').read_text(encoding='utf-8'))
            assert len(nodes)==3
            for j,node in enumerate(nodes,1):
                assert node['board']==j and node['commits']==node['cycles']==T*500 and node['aborted']
                assert node['parameter_acks']>0 and not node['errors'] and 'ibs_trial' not in node
            tr,x,el,ail,seg=[load(d/(k+'.csv'),T,*v) for k,v in FILES.items()]
            np.testing.assert_array_equal(refs.setdefault(sc,tr[:,[0,1,3]]),tr[:,[0,1,3]])
            bcfg=cfg[tag];a=bcfg[0]
            key=dict(id=f'{len(setup)+1:02d}',scenario=sc,profile=tag)
            def margins(listch,pwm):
                lo,hi=[np.array([float(b[f'pwm_servo{c}_{v}_us:int']) for b in bcfg for c in listch]) for v in ['min','max']]
                return np.minimum(pwm-lo,hi-pwm)
            ma=margins([1,2],ail[:,7:13]);me=margins([3],el[:,4:7])
            np.testing.assert_array_equal(x[:,12:14],np.column_stack((ma.min(1),me.min(1))))
            sa,se,sr=[int(np.sum(x[:,i]<=0)) for i in (12,13,14)]
            assert (sa,se,sr)==tuple(int(log[k]) for k in ('satA','satE','satR'))
            theta=x[:,1:4];p=x[:,4:7];q=x[:,7:10];vel=el[:,7:10];de=el[:,1:4]
            assert vel.max()<=20,(key,vel.max())
            e=theta[::10]-tr[:,3,None];rms=lambda y:np.sqrt(np.mean(y*y))
            pr=rms(e[50:]);rr=rms(tr[:,2]-tr[:,1])
            np.testing.assert_allclose([pr,rr],[float(log['pitchRmse']),float(log['rollRmse'])],atol=1.e-8)
            for j,b in enumerate('ABC'):
                channels.append(dict(**key,board=b,theta_rmse=rms(e[50:,j]),peak_q=abs(q[500:,j]).max(),de_min=de[:,j].min(),de_max=de[:,j].max(),
                    min_ele=me[:,j].min(),min_ail=ma[:,2*j:2*j+2].min(),satE=(me[:,j]<=0).sum(),satA=(ma[:,2*j:2*j+2].min(1)<=0).sum()))
            G,K,fc=TRIALS[tag] or ('','','')
            par='固定俯仰 PID    外环 P 5    内环 P 0.2、I 0.3    B_loop_pitch = 1'
            if indi:
                par=f'俯仰 INDI    外环 {tag[1]} /s + 目标斜率前馈    G = {G} /s²    Kq = {K} /s    命令低通 {fc} Hz'
                diag=load(d/'indi.csv',T,50,22)
                assert np.all(diag[2:,19:]==1)
                if tag=='p3':
                    anchors[sc]=diag[0,1:4]
                else:
                    np.testing.assert_allclose(diag[0,1:4]/anchors[sc],5/3,atol=1e-5,rtol=0)
                diff=diag[2:,7:10]-K*(diag[2:,1:4]-diag[2:,4:7])
                assert abs(diff).max()<0.002,abs(diff).max()
                for j,b in enumerate('ABC'):
                    dn=diag[2:,j+13];dh=diag[2:,j+16]
                    controls.append(dict(**key,board=b,initial_qref=diag[0,j+1],command_hits=(abs(dn)>=19.9999).sum(),max_qref=abs(diag[2:,j+1]).max(),peak_qdot_ref=abs(diag[2:,j+7]).max(),
                        peak_qdot_meas=abs(diag[2:,j+10]).max(),qdot_check=abs(diff[:,j]).max(),max_delta_cmd=abs(dn).max(),max_delta_hat=abs(dh).max()))
            setup.append(dict(id=key['id'],scenario=sc,profile=tag,duration_s=T,satA=sa,satE=se,
                roll='分段滚转    外环 7.5    内环 P/I/D/FF  0.18/0.035/0.0002/0.1375    权重 1    舵面 500 Hz，延迟 10 ms',
                pitch=par,outer_P=3 if tag=='p3' else 5,build='p5' if tag=='p5' else 'p3',schedule=plan,session=sid,indi_G=G,indi_Kq=K,indi_fc=fc,est_delay_s='0.01' if indi else '',vmax=vel.max(),
                file=(d/'response.csv').relative_to(out).as_posix()))
            data=[]
            for start in range(T-1):
                sl=slice(start*500,(start+2)*500);j=slice(start*50,(start+2)*50)
                data.append(dict(**key,start=start,stop=start+2,vmin=vel[sl].min(),vmax=vel[sl].max(),rmse=rms(e[j]),qstd=q[sl].std(0).max(),pstd=p[sl].std(0).max(),
                    theta_ptp=np.ptp(theta[sl],axis=0).max(),de_ptp=np.ptp(de[sl],axis=0).max(),q_ptp=np.ptp(q[sl],axis=0).max(),minE=me[sl].min()))
            win.extend(data)
            overs=[]
            for st in starts:
                k=st*50;h=st*500
                before=np.median(tr[k-20:k,3]);after=np.median(tr[k+30:k+100,3]);change=after-before
                assert abs(change)>.1
                for j,b in enumerate('ABC'):
                    y=theta[h:h+1500,j];progress=(y-before)/change
                    first=np.flatnonzero(progress>=.1)
                    reached=np.flatnonzero(progress>=.9)
                    t10=int(first[0]) if len(first) else None
                    t90=int(reached[0]) if len(reached) else None
                    crossings=np.flatnonzero(np.diff((progress>=.9).astype(int)))+1
                    below90=np.flatnonzero(progress<.9)
                    held90=int(below90[-1])+1 if len(below90) else 0
                    outside=np.flatnonzero(abs(1-progress)>.05)
                    settled=int(outside[-1])+1 if len(outside) else 0
                    os=max(0.,((y-after)*np.sign(change)).max());overs.append(os)
                    steps.append(dict(**key,board=b,start=st,V0=vel[h,j],initial=before,goal=after,theta0=theta[h-1,j],overshoot=os,
                        t10_ms=t10*2 if t10 is not None else '',t90_ms=t90*2 if t90 is not None else '',
                        hold90_ms=2*held90 if held90<=1350 else '',crossing90_ms=' '.join(str(2*i) for i in crossings),
                        rise_ms=2*(t90-t10) if t90 is not None else '',settle5_ms=settled*2 if settled<=1350 else '',
                        overshoot_pct=os*100/abs(change),end_bias=after-y[-250:].mean(),peak_q=abs(q[h:h+1500,j]).max()))
            focus=slice(18*500,30*500) if sc=='speed20' else slice(-1000,None)
            results.append(dict(**key,pitch_rmse=pr,roll_rmse=rr,peak_V=vel.max(),max_overshoot=max(overs) if overs else '',
                low_rmse=rms(e[200:500]) if sc=='indiTune' else '',high_rmse=rms(e[900:1200]) if sc=='indiTune' else '',
                peak_q=abs(q[500:]).max(),peak_de=abs(de).max(),tail_qstd=q[focus].std(0).max(),tail_pstd=p[focus].std(0).max(),
                tail_de_ptp=np.ptp(de[focus],axis=0).max(),tail_theta_ptp=np.ptp(theta[focus],axis=0).max(),
                minA=ma.min(),minE=me.min(),minR=x[:,14].min(),satA=sa,satE=se,satR=sr))
        else:continue
        break
    if not work:assert len(results)==len(TRIALS)*len(CASES)
    for name,data in [('conditions',setup),('metrics',results),('steps',steps),('windows',win),('board_metrics',channels),('indi_checks',controls)]:
        if data:write(out/'tables'/(name+'.csv'),data)
    print('Verified',len(results),'runs and',len(steps),'board-level steps.')
if __name__=='__main__':calc(*map(Path,sys.argv[1:]))
