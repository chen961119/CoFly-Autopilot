"""Collect and audit independent flexible three-board SIL trials of the pitch INDI."""
from pathlib import Path
from profiles import TRIALS,validate,read
import csv,sys,shutil,json
import numpy as np

from conditions import CASES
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
        cfg[tag]=[validate(get(tag,b),b) for b in 'ABC']
    for b in 'ABC':assert get('fixed',b)==get('dynamic',b)
    checks=[]
    setup=[];results=[];steps=[];win=[];channels=[];controls=[];refs={};sessions=set()
    for sc,(title,T,starts,plan) in CASES.items():
        for tag in TRIALS:
            d=out/'records'/sc/tag
            indi=True
            if work:
                src=work/sc/tag
                if not (src/'air_3.bin').is_file():break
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
                for j in (1,2,3):cp(src/f'air_{j}.bin',d/f'air_{j}.bin')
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
            assert 10<=vel.min()<=vel.max()<=20,(key,vel.max())
            e=theta[::10]-tr[:,3,None];rms=lambda y:np.sqrt(np.mean(y*y))
            pr=rms(e[50:]);rr=rms(tr[:,2]-tr[:,1])
            np.testing.assert_allclose([pr,rr],[float(log['pitchRmse']),float(log['rollRmse'])],atol=1.e-8)
            for j,b in enumerate('ABC'):
                channels.append(dict(**key,board=b,theta_rmse=rms(e[50:,j]),peak_q=abs(q[500:,j]).max(),de_min=de[:,j].min(),de_max=de[:,j].max(),
                    min_ele=me[:,j].min(),min_ail=ma[:,2*j:2*j+2].min(),satE=(me[:,j]<=0).sum(),satA=(ma[:,2*j:2*j+2].min(1)<=0).sum()))
            G,K,fc=TRIALS[tag] or ('','','')
            law='固定 −275.768' if tag=='fixed' else '−275.768 × (V / 15)²'
            if indi:
                par=f'俯仰 INDI    外环 5 /s    G = {law} /s²    Kq = {K} /s    命令低通 {fc} Hz'
                diag=load(d/'indi.csv',T,50,22)
                assert np.all(diag[2:,19:]==1)
                idx=np.arange(len(vel))
                take=(idx//5)*5+(idx%5>=3)*3
                trace=[]
                for j,b in enumerate('ABC'):
                    t=np.fromfile(d/f'air_{j+1}.bin',dtype='<f4').reshape(-1,10).astype(float)
                    assert len(t)==T*500 and np.isfinite(t).all()
                    np.testing.assert_array_equal(t[:,0],idx*2000)
                    np.testing.assert_allclose(t[:,1],vel[take,j],atol=2e-6,rtol=0)
                    ge=G if tag=='fixed' else G*(np.clip(t[:,1],10,20)/15)**2
                    np.testing.assert_allclose(t[:,2],ge,atol=.0002,rtol=0)
                    np.testing.assert_allclose(t[:,5],.7*(t[:,3]-t[:,4])/t[:,2],atol=3e-7,rtol=0)
                    for c,z in [(3,7),(4,10),(9,13)]:
                        np.testing.assert_allclose(np.rad2deg(t[::10,c]),diag[:,j+z],atol=.0003,rtol=1e-6)
                    trace.append(t)
                    checks.append(dict(**key,board=b,cycles=len(t),airspeed_error=abs(t[:,1]-vel[take,j]).max(),
                        G_error=abs(t[:,2]-ge).max(),increment_error=abs(t[:,5]-.7*(t[:,3]-t[:,4])/t[:,2]).max(),
                        minV=t[:,1].min(),maxV=t[:,1].max(),minG=t[:,2].min(),maxG=t[:,2].max(),
                        step_peak_deg=np.rad2deg(abs(t[:,5]).max()),slew_hits=int(t[:,7].sum()),travel_hits=int(t[:,8].sum()),
                        cmd_peak_deg=np.rad2deg(abs(t[:,9]).max())))
                timeseries=np.column_stack([x[:,0]]+[r[:,i] if i<=2 or i in (7,8) else np.rad2deg(r[:,i]) for i in range(1,10) for r in trace])
                header='t,'+','.join(k+'_'+b for k in ['V','G','qdref','qdmeas','inc','hatBefore','rateHit','travelHit','command'] for b in 'ABC')
                if work and not (d/'schedule.csv').exists():
                    np.savetxt(d/'schedule.csv',timeseries,delimiter=',',header=header,comments='',fmt='%.12g')
                else:np.testing.assert_allclose(np.loadtxt(d/'schedule.csv',skiprows=1,delimiter=','),timeseries,atol=1e-10,rtol=1e-10)
                diff=diag[2:,7:10]-K*(diag[2:,1:4]-diag[2:,4:7])
                assert abs(diff).max()<0.002,abs(diff).max()
                for j,b in enumerate('ABC'):
                    dn=diag[2:,j+13];dh=diag[2:,j+16]
                    controls.append(dict(**key,board=b,initial_qref=diag[0,j+1],command_hits=(abs(dn)>=19.9999).sum(),max_qref=abs(diag[2:,j+1]).max(),peak_qdot_ref=abs(diag[2:,j+7]).max(),
                        peak_qdot_meas=abs(diag[2:,j+10]).max(),qdot_check=abs(diff[:,j]).max(),max_delta_cmd=abs(dn).max(),max_delta_hat=abs(dh).max()))
            setup.append(dict(id=key['id'],scenario=sc,profile=tag,duration_s=T,satA=sa,satE=se,
                roll='分段滚转    外环 7.5    内环 P/I/D/FF  0.18/0.035/0.0002/0.1375    权重 1    舵面 500 Hz，延迟 10 ms',
                pitch=par,outer_P=5,build=tag,vmin=vel.min(),schedule=plan,session=sid,indi_G=G,indi_Kq=K,indi_fc=fc,est_delay_s='0.01' if indi else '',vmax=vel.max(),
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
                    steps.append(dict(**key,board=b,start=st,V0=vel[h,j],initial=before,goal=after,theta0=theta[h-1,j],G0=trace[j][h,2],overshoot=os,
                        t10_ms=t10*2 if t10 is not None else '',t90_ms=t90*2 if t90 is not None else '',
                        hold90_ms=2*held90 if held90<=1350 else '',crossing90_ms=' '.join(str(2*i) for i in crossings),
                        rise_ms=2*(t90-t10) if t90 is not None else '',settle5_ms=settled*2 if settled<=1350 else '',
                        overshoot_pct=os*100/abs(change),end_bias=after-y[-250:].mean(),peak_q=abs(q[h:h+1500,j]).max()))
            focus=slice(18*500,30*500) if sc=='hold20' else slice(-1000,None)
            results.append(dict(**key,pitch_rmse=pr,roll_rmse=rr,peak_V=vel.max(),min_V=vel.min(),max_overshoot=max(overs) if overs else '',
                low_rmse=rms(e[200:500]) if sc=='lowPair' else '',high_rmse=rms(e[900:1200]) if sc=='lowPair' else '',
                peak_q=abs(q[500:]).max(),peak_de=abs(de).max(),tail_qstd=q[focus].std(0).max(),tail_pstd=p[focus].std(0).max(),
                tail_de_ptp=np.ptp(de[focus],axis=0).max(),tail_theta_ptp=np.ptp(theta[focus],axis=0).max(),
                minA=ma.min(),minE=me.min(),minR=x[:,14].min(),satA=sa,satE=se,satR=sr))
        else:continue
        break
    if not work:assert len(results)==len(TRIALS)*len(CASES)
    for name,data in [('conditions',setup),('metrics',results),('steps',steps),('windows',win),('board_metrics',channels),('indi_checks',controls),('schedule_checks',checks)]:
        if data:write(out/'tables'/(name+'.csv'),data)
    print('Verified',len(results),'runs and',len(steps),'board-level steps.')
if __name__=='__main__':calc(*map(Path,sys.argv[1:]))
