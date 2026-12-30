"""Audit and measure paired three-aircraft SIL runs using the same pitch gains."""
from pathlib import Path
from profile_config import verify_pair
import sys,shutil,csv
import numpy as np

CASES={
    'train':('常规滚转',12,[1,4,7],'0/0/3/.30  1/5/3/.30  2.4/5/5/.30  4/-5/5/.30  6/-5/3/.30  7/0/3/.30'),
    'roll20':('升速后滚转',30,[18,21,24],'0/0/3/.25  6/0/3/.32  12/0/3/.42  16/0/3/.35  18/5/3/.35  21/-5/3/.35  24/0/3/.35'),
    'challenge':('大指令反向',18,[2,5,8],'0/0/3/.28  2/8/4/.32  5/-8/4/.32  8/0/3/.28  11/0/6/.37  14/0/3/.30'),
    'extended':('分离阶跃',26,[1,6,9,14],'0/0/3/.30  1/5/3/.30  6/0/3/.30  9/-5/3/.30  14/0/3/.30  17/0/5/.35  21/0/3/.30'),
    'speed20':('零滚转升速驻留',42,[],'0/0/3/.25  6/0/3/.32  12/0/3/.42  16.4/0/3/.36  30/0/3/.24')}
FILES=('tracking','response','elevator','aileron','segments','metrics')
CHANNELS=['A1','A2','B1','B2','C1','C2']
def records(path):
    with path.open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def write(path,items):
    path.parent.mkdir(parents=True,exist_ok=True)
    with path.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(items[0]))
        w.writeheader()
        w.writerows(items)

def trace(path):
    def load(name):return np.loadtxt(path/(name+'.csv'),skiprows=1,delimiter=',')
    return [load(f) for f in FILES[:-1]]

TAGS=('original','rate')
def pairs(base):
    return [verify_pair(*[(base/'profiles'/tag/b/'params.cfg').read_bytes() for tag in TAGS],b) for b in 'ABC']

def collect(work,out):
    rows=[];sessions=set()
    pairs(work)
    for tag in TAGS:
        for b in 'ABC':
            part=Path('profiles')/tag/b/'params.cfg'
            (out/part).parent.mkdir(parents=True,exist_ok=True)
            shutil.copy2(work/part,out/part)
    for sc,(name,T,times,plan) in CASES.items():
        if not all((work/sc/tag/'segments.csv').exists() for tag in TAGS):break
        for tag in TAGS:
            src=work/sc/tag
            m,=records(src/'metrics.csv')
            assert m['label']==tag and m['roll']=='1' and m['pitch']=='0'
            sid=m['session']
            assert sid not in sessions
            sessions.add(sid)
            assert len(list(src.glob('sil_*sid'+sid)))==1
            assert len(list(src.glob('rt_run_*sid'+sid+'.mat')))==1
            rel=Path('records')/sc/tag
            (out/rel).mkdir(parents=True,exist_ok=True)
            for stem in FILES:
                f=src/(stem+'.csv');dest=out/rel/f.name
                if not dest.exists() or dest.read_bytes()!=f.read_bytes():shutil.copy2(f,dest)
            v=np.loadtxt(src/'elevator.csv',skiprows=1,delimiter=',',usecols=(7,8,9))
            gains=('原分段内环    0.17188734 / 0.11459156 / 0.0002 / 0.13750987' if tag=='original' else '调整内环    0.18 / 0.035 / 0.0002 / 0.1375')
            rows.append(dict(id=f'{len(rows)+1:02d}',scenario=sc,title=name,duration_s=T,ail_ticks=m['satA'],ele_ticks=m['satE'],
                roll='分段滚转    外环 P 7.5     P / I / D / FF      '+gains,
                pitch='三机俯仰外环 P 5    内环 P 0.2、I 0.3    两轴权重 1    舵面 500 Hz，纯延迟 10 ms    本地差动阻尼开启',
                schedule=plan,session=sid,profile=tag,minimum_V=v.min(),maximum_V=v.max(),roll_rmse=m['rollRmse'],pitch_rmse=m['pitchRmse'],
                file=(rel/'response.csv').as_posix()))
    assert len(rows)>0
    write(out/'tables/conditions.csv',rows)

def analyse(out):
    rows=records(out/'tables/conditions.csv')
    metrics=[];steps=[];events=[];windows=[];channelrows=[];spectra=[]
    profiles=pairs(out);commands={};periods=[]
    assert len({r['session'] for r in rows})==len(rows) and len(rows)%2==0
    fields=('Kp_roll_angle','Ki_roll_angle','B_loop_roll','Kp_roll_rate','Ki_roll_rate','Kd_roll_rate','Kff_roll_rate','Kp_pitch_angle','Ki_pitch_angle','B_loop_pitch','Kp_pitch_rate','Ki_pitch_rate','Kd_pitch_rate','Kff_pitch_rate')
    write(out/'tables/gains.csv',[dict(board=b,profile=tag,**{k:profiles[j][ix][k+':float'] for k in fields}) for j,b in enumerate('ABC') for ix,tag in enumerate(TAGS)])
    for i,r in enumerate(rows):
        sc=r['scenario']
        tag=TAGS[i%2];prm=[z[i%2] for z in profiles]
        assert sc==list(CASES)[i//2] and tag==r['profile']
        name,T,times,plan=CASES[sc];n=T*500
        assert r['schedule']==plan and int(r['duration_s'])==T
        label=dict(id=r['id'],scenario=sc,profile=tag)
        folder=(out/r['file']).parent
        tr,x,el,ail,seg=trace(folder)
        m,=records(folder/'metrics.csv')
        assert m['session']==r['session'] and m['label']==tag and m['pitch']=='0' and m['roll']=='1'
        for dat,sz,hz in [(tr,4,50),(x,15,500),(el,10,500),(ail,13,500),(seg,7,50)]:
            assert dat.shape==(T*hz,sz) and np.isfinite(dat).all(),(sc,dat.shape)
            np.testing.assert_allclose(dat[:,0],np.arange(T*hz)/hz,rtol=0,atol=1.e-7)
        tt,ref,phi,theta=tr.T
        np.testing.assert_array_equal(commands.setdefault(sc,tr[:,[0,1,3]]),tr[:,[0,1,3]])
        t=x[:,0];p=x[:,4:7];q=x[:,7:10];vel=el[:,7:10]
        assert vel.max()<=20
        np.testing.assert_allclose([vel.min(),vel.max()],[float(r['minimum_V']),float(r['maximum_V'])])
        if sc in ('speed20','roll20'):
            # Same two-second interval, periodic Hann window, 0.05 Hz grid.
            y=p[28*500:30*500,1:3]
            u=np.column_stack([np.ones(len(y)),np.linspace(-1,1,len(y))])
            residual=y-u@np.linalg.lstsq(u,y,rcond=None)[0]
            coeff=np.fft.rfft(residual*np.hanning(len(y)+1)[:-1,None],n=10000,axis=0)
            k=1+np.sum(np.abs(coeff[1:])**2,axis=1).argmax()
            phase=abs(np.angle(coeff[k,0]*np.conj(coeff[k,1]),deg=True))
            spectra.append(dict(**label,start=28,stop=30,peak_hz=k*.05,abs_phase_deg=phase,
                                std_pB=y[:,0].std(),std_pC=y[:,1].std()))
        np.testing.assert_array_equal(x[:,10],vel[:,0])
        np.testing.assert_allclose(x[:,11],(p[:,1]-p[:,2])/4,atol=1.e-10)
        def margin(chans,pwm):
            lo=np.array([float(cfg[f'pwm_servo{ch}_min_us:int']) for cfg in prm for ch in chans])
            hi=np.array([float(cfg[f'pwm_servo{ch}_max_us:int']) for cfg in prm for ch in chans])
            return np.minimum(pwm-lo,hi-pwm)
        met=m
        m=margin([1,2],ail[:,7:13]);me=margin([3],el[:,4:7])
        np.testing.assert_array_equal(x[:,12],m.min(1));np.testing.assert_array_equal(x[:,13],me.min(1))
        rr=np.sqrt(np.mean((phi-ref)**2));pr=np.sqrt(np.mean((x[500::10,1:4]-theta[50:,None])**2))
        np.testing.assert_allclose([rr,pr],[float(r['roll_rmse']),float(r['pitch_rmse'])],atol=1.e-8)
        for j,board in enumerate('ABC'):
            channelrows.append(dict(**label,channel=board+'3',cmd_min_us=el[:,j+4].min(),cmd_max_us=el[:,j+4].max(),
                min_margin=me[:,j].min(),limit_samples=(me[:,j]<=0).sum(),min_angle_deg=el[:,j+1].min(),max_angle_deg=el[:,j+1].max()))
        assert int(met['satR'])==int((x[:,14]<=0).sum())
        for j,ch in enumerate(CHANNELS):
            channelrows.append(dict(**label,channel=ch,cmd_min_us=ail[:,j+7].min(),cmd_max_us=ail[:,j+7].max(),
                min_margin=m[:,j].min(),limit_samples=(m[:,j]<=0).sum(),min_angle_deg=ail[:,j+1].min(),max_angle_deg=ail[:,j+1].max()))
        active=(tt>=18) if sc=='roll20' else (tt>=0)
        sat=x[:,12]<=0;hits=np.flatnonzero(sat)
        assert int(r['ail_ticks'])==len(hits) and int(r['ele_ticks'])==int((x[:,13]<=0).sum())
        blocks=np.split(hits,np.flatnonzero(np.diff(hits)>1)+1) if len(hits) else []
        for b in blocks:
            which=np.flatnonzero((m[b]<=0).any(axis=0))
            events.append(dict(**label,start=t[b[0]],last=t[b[-1]],duration_ms=2*len(b),channels='/'.join(CHANNELS[ch] for ch in which)))
        if sc in ('speed20','roll20'):
            span=[(26,28),(28,30)] if sc=='roll20' else [(18,20),(20,22),(22,24),(24,26),(26,28),(28,30),(18,30)]
            for a,b in span:
                h=slice(a*500,b*500)
                periods.append(dict(**label,start=a,stop=b,min_v=vel[h].min(),max_v=vel[h].max(),max_p_std=p[h].std(0).max(),
                    std_pA=p[h,0].std(),std_pB=p[h,1].std(),std_pC=p[h,2].std(),max_q_std=q[h].std(0).max(),max_p_abs=abs(p[h]).max(),
                    roll_ptp=np.ptp(phi[a*50:b*50]),theta_ptp=np.ptp(x[h,1:4],axis=0).max(),opp_std=x[h,11].std(),max_da_ptp=np.ptp(ail[h,1:7],axis=0).max()))
        tail=x[-1000:]
        metrics.append(dict(**label,roll_rmse=rr,active_rmse=np.sqrt(np.mean((phi[active]-ref[active])**2)),pitch_rmse=pr,roll_abs_deg=abs(phi).max(),
            Vhi_active=vel[active.repeat(10)].max(),maxV=vel.max(),VA=vel[:,0].max(),VB=vel[:,1].max(),VC=vel[:,2].max(),Vlo_active=vel[active.repeat(10)].min(),
            peak_p=abs(p).max(),peak_opp=abs(x[:,11]).max(),tail_opp_std=tail[:,11].std(),tail_p_std=tail[:,4:7].std(0).max(),
            satR=int(met["satR"]),minR=x[:,14].min(),peak_de=abs(el[:,1:4]).max(),peak_da=abs(ail[:,1:7]).max(),minA=m.min(),minE=me.min(),satA=len(hits),satE=(x[:,13]<=0).sum(),
            first_sat=t[hits[0]] if len(hits) else '',longest_ms=2*max(([len(b) for b in blocks] or [0])),run_s=T))
        for start in range(0,T-1):
            z=x[start*500:(start+2)*500];u=vel[start*500:(start+2)*500]
            windows.append(dict(**label,start=start,Vmin=u.min(),Vmax=u.max(),theta_ptp=np.ptp(z[:,1:4],axis=0).max(),phi_ptp=np.ptp(phi[start*50:(start+2)*50]),
                p_std=z[:,4:7].std(0).max(),q_std=z[:,7:10].std(0).max(),opp_std=z[:,11].std(),minA=z[:,12].min(),minE=z[:,13].min()))
        for at in times:
            j=at*50
            assert abs(ref[j]-ref[j-1])>0.1
            prior=float(np.median(ref[j-20:j]));goal=float(np.median(ref[j+50:j+100]))
            step=goal-prior; sign=np.sign(step)
            # Use the same 3 s window through the last sample before the next step.
            vals=phi[j:j+150];progress=(vals-prior)/step
            def threshold(x):return 20*int(np.flatnonzero(progress>=x)[0]) if (progress>=x).any() else np.nan
            jpeak=(vals*sign).argmax(); rem=np.flatnonzero(abs(vals-goal)>.5)
            s=slice(at*500,(at+3)*500)
            steps.append(dict(**label,start=at,V0=vel[at*500,0],initial=prior,goal=goal,t10_ms=threshold(.1),t90_ms=threshold(.90),rise10_90_ms=threshold(.9)-threshold(.1),
                peak=vals[jpeak],peak_ms=20*jpeak,overshoot_deg=max(0,(vals[jpeak]-goal)*sign),
                settle_05deg_ms=20*(1+int(rem[-1])) if len(rem) and rem[-1]<len(vals)-1 else (0 if not len(rem) else ''),
                peak_p=abs(p[s]).max(),peak_opp=abs(x[s,11]).max(),satA=sat[s].sum(),minA=m[s].min(),
                max_da=abs(ail[s,1:7]).max(),step_abs=abs(step),overshoot_pct=100*max(0,(vals[jpeak]-goal)*sign)/abs(step),minV=vel[s].min(),maxV=vel[s].max()))
    for stem,data in [('metrics',metrics),('steps',steps),('aileron_events',events),('channels',channelrows),('windows',windows),('spectra',spectra),('periods',periods)]:
        if data:write(out/'tables'/(stem+'.csv'),data)
    print('Checked',len(rows),'traces,',len(steps),'step responses and',len(events),'aileron endpoint intervals.')


if __name__=='__main__':
    root=Path(sys.argv[1])
    if len(sys.argv)==3:collect(Path(sys.argv[2]),root)
    else:assert len(records(root/'tables/conditions.csv'))==10
    analyse(root)
