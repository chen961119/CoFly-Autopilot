"""Collect, validate, and measure the 3 x 4 pitch comparison. Python and NumPy."""
import csv,sys,shutil
from pathlib import Path
import numpy as np
from profiles import VARS,KEYS,read
# Demand schedule is (s, roll deg, pitch deg, normalized throttle). Yaw = 0.
CASES={
    'pitchOnly':(18,6,'0/0/3/.30  6/0/5/.30  10/0/3/.30'),
    'pitchHigh':(32,20,'0/0/3/.25  6/0/3/.32  12/0/3/.42  16/0/3/.35  20/0/5/.35  24/0/3/.35'),
    'challenge':(18,0,'0/0/3/.28  2/8/4/.32  5/-8/4/.32  8/0/3/.28  11/0/6/.37  14/0/3/.30'),
    'speed20':(42,0,'0/0/3/.25  6/0/3/.32  12/0/3/.42  16.4/0/3/.36  30/0/3/.24')}
FILES=('response','tracking','elevator','aileron','segments','metrics')
LABELS=['当前俯仰','原 PID7 俯仰','原 PID9 俯仰']
def rows(path):
    with path.open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def write(path,items):
    path.parent.mkdir(parents=True,exist_ok=True)
    with path.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(items[0]));w.writeheader();w.writerows(items)
def copydata(src,dst):
    dst.parent.mkdir(parents=True,exist_ok=True)
    if not dst.exists() or src.read_bytes()!=dst.read_bytes():shutil.copy2(src,dst)
def calc(out,work=None):
    if work:
        for b in 'ABC':
            for name in VARS:
                part=Path('profiles')/name/b/'params.cfg'
                copydata(work/part,out/part)
        copydata(work/'parameters.csv',out/'tables/parameters.csv')
    setup=[];metrics=[];steps=[];wins=[];ref={};sessions=set()
    for sc,(T,at,plan) in CASES.items():
        if work and not all((work/sc/name/'segments.csv').exists() for name in VARS):break
        for ix,name in enumerate(VARS):
            ident=f'{len(setup)+1:02d}'
            key=dict(id=ident,scenario=sc,profile=name)
            folder=out/'records'/sc/name
            if work:
                for stem in FILES:copydata(work/sc/name/(stem+'.csv'),folder/(stem+'.csv'))
            m,=rows(folder/'metrics.csv')
            sid=m['session']
            assert sid not in sessions and m['roll']=='1' and m['pitch']=='0' and m['label']==name
            if work:
                assert len(list((work/sc/name).glob('rt_run_*sid'+sid+'.mat')))==1
                assert len(list((work/sc/name).glob('sil_*sid'+sid)))==1
            sessions.add(sid)
            cfg=[]
            for b in 'ABC':
                get=lambda tag:read((out/'profiles'/tag/b/'params.cfg').read_bytes(),b)
                a=get(name);base=get('current')
                assert {k for k in a if a[k]!=base[k]}==(set(KEYS) if ix else set())
                assert a['Ki_pitch_angle:float']==a['Ki_roll_angle:float']==a['Kd_pitch_rate:float']=='0'
                assert a['B_loop_pitch:float']==a['B_loop_roll:float']=='1'
                assert a['Ki_roll_rate:float']=='0.035'
                assert [a[k] for k in KEYS]==[[('3.1' if b=='A' else '3.6'),'0.2','0.16',('0.5' if b=='C' else '0.5729578')],['5.6','0.25','0.36','0.31'],['5.6','0.13','0.27','0.31']][ix]
                cfg.append(a)
            data=[]
            for stem,hz,ncol in zip(FILES,[500,50,500,500,50],[15,4,10,13,7]):
                z=np.loadtxt(folder/(stem+'.csv'),delimiter=',',skiprows=1)
                assert z.shape==(T*hz,ncol) and np.isfinite(z).all()
                np.testing.assert_allclose(z[:,0],np.arange(T*hz)/hz,rtol=0,atol=1e-7)
                data.append(z)
            r,tr,el,ail,seg=data
            np.testing.assert_array_equal(tr[:,[0,1,3]],ref.setdefault(sc,tr[:,[0,1,3]]))
            def margin(chn,pwm):
                lo,hi=[np.array([float(o[f'pwm_servo{c}_{lim}_us:int']) for o in cfg for c in chn]) for lim in ['min','max']]
                return np.minimum(pwm-lo,hi-pwm).min(1)
            ma=margin([1,2],ail[:,7:13]);me=margin([3],el[:,4:7])
            np.testing.assert_array_equal(r[:,12:14],np.column_stack((ma,me)))
            sa,se=int((ma<=0).sum()),int((me<=0).sum())
            assert (sa,se)==(int(m['satA']),int(m['satE']))
            theta,q,speed,de=r[:,1:4],r[:,7:10],el[:,7:10],el[:,1:4]
            assert speed.max()<=20
            e=theta[::10]-tr[:,3,None]
            rms=lambda z:np.sqrt(np.mean(z*z))
            allrmse=rms(e[50:])
            np.testing.assert_allclose(allrmse,float(m['pitchRmse']),atol=1e-8)
            fix='固定分段滚转 PID9    外环 P 9    内环 P/I/D/FF  0.18/0.035/0.0002/0.1375     两轴权重 1     两轴外环 I 0'
            par='俯仰外环 P '+['3.1/3.6/3.6','5.6','5.6'][ix]+'     内环 P/I/D  '+['0.20/0.16/0','0.25/0.36/0','0.13/0.27/0'][ix]+'     前馈 '+['0.57296/0.57296/0.50','0.31','0.31'][ix]+'     舵面 500 Hz，延迟 10 ms'
            setup.append(dict(**key,duration_s=T,ail_ticks=sa,ele_ticks=se,roll=fix,pitch=par,schedule=plan,session=sid,
                        speed_min=speed.min(),speed_max=speed.max(),samples=T*500,file=(folder/'response.csv').relative_to(out).as_posix()))
            metrics.append(dict(**key,pitch_rmse=allrmse,rmse_A=rms(e[50:,0]),rmse_B=rms(e[50:,1]),rmse_C=rms(e[50:,2]),
                        peak_V=speed.max(),peak_q=abs(q[500:]).max(),peak_de=abs(de).max(),min_ele=me.min(),min_ail=ma.min(),sat_ele=se,sat_ail=sa,
                        roll_rmse=rms(tr[:,2]-tr[:,1]),peak_spread=np.ptp(theta[500:],axis=1).max()))
            for start in range(0,T-1):
                use=slice(start*500,(start+2)*500)
                s=e[start*50:(start+2)*50]
                wins.append(dict(**key,start=start,end=start+2,vmin=speed[use].min(),vmax=speed[use].max(),
                    pitch_rmse=rms(s),max_mean_err=abs(s.mean(0)).max(),sigma_q=q[use].std(0).max(),
                    ptp_q=np.ptp(q[use],axis=0).max(),ptp_theta=np.ptp(theta[use],axis=0).max(),ptp_de=np.ptp(de[use],axis=0).max(),min_ele=me[use].min()))
            if at:
                for st in (at,at+4):
                    k=500*st;block=slice(k,k+2000)
                    ref0=np.median(tr[st*50-25:st*50,3]);ref1=np.median(tr[st*50+50:st*50+150,3])
                    for j,b in enumerate('ABC'):
                        y=theta[block,j]
                        prog=(y-ref0)/(ref1-ref0)
                        cross=lambda a:2*int(np.argmax(prog>=a)) if np.any(prog>=a) else ''
                        steps.append(dict(**key,board=b,start=st,V0=speed[k,j],Vmin=speed[block,j].min(),Vmax=speed[block,j].max(),
                            ref_before=ref0,ref_after=ref1,actual_before=theta[k-1,j],t50_ms=cross(.50),t90_ms=cross(.90),
                            overshoot=max(0,((y-ref1)*np.sign(ref1-ref0)).max()),end_mean_error=ref1-y[-250:].mean(),
                            q_peak=abs(q[block,j]).max(),peak_de=abs(de[block,j]).max(),pitch_rmse=rms(e[st*50:st*50+200,j])))
    assert len(setup)==12 or work
    for stem,data in [('conditions',setup),('metrics',metrics),('steps',steps),('windows',wins)]:
        if data:write(out/'tables'/(stem+'.csv'),data)
    print(len(metrics),'SIL runs checked;',len(steps),'board-level step responses;',len(wins),'two-second windows.')
if __name__=='__main__':calc(*map(Path,sys.argv[1:]))
