"""Collect the independent three-board tests and audit the single-field contrasts."""
from pathlib import Path
import sys, shutil, csv
import numpy as np
from prepare_pitch_b import read

PROFILES=('pid7_b1','pid7_r1','pid9_b1','pid9_r1')
SCENARIOS={'challenge':(18,[2,5,8]),'train':(12,[1,4,7]),'extended':(26,[1,6,9,14]),
           'speed20':(42,[]),'roll20':(30,[18,21,24])}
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

def collect(work,baseline,out):
    meta={(r['场景'],r['方案']):r for r in records(baseline/'tables/conditions.csv')}
    old={r['run']:r['session'] for r in records(baseline/'tables/runs.csv')}
    sessions=[];rows=[]
    for sc,(T,_) in SCENARIOS.items():
        for tag in PROFILES:
            key=tag[:4]+'_b1'
            src=work/sc/tag
            if not (src/'segments.csv').exists():break
            tag0='speed20' if sc=='roll20' else sc
            row=meta[tag0,key].copy()
            n=T*500
            outdir=out/'records'/sc/tag
            outdir.mkdir(exist_ok=True,parents=True)
            m,=records(src/'metrics.csv')
            assert m['label']==tag and m['pitch']=='0' and m['roll']=='1'
            assert len(list(src.glob('rt_run_*sid'+m['session']+'.mat')))==1
            assert m['session'] not in old.values()
            assert len(list(src.glob('sil_*sid'+m['session'])))==1
            for name in FILES:
                f=src/(name+'.csv')
                dest=outdir/f.name
                if not dest.exists() or dest.stat().st_size!=f.stat().st_size or dest.read_bytes()!=f.read_bytes():
                    shutil.copy2(f,dest)

            for board in 'ABC':
                f=Path('profiles')/tag/board/'params.cfg'
                prior=(baseline/'profiles'/key/board/'params.cfg').read_bytes()
                raw=(work/f).read_bytes()
                b=read(prior,board);a=read(raw,board)
                val='1' if tag!=key else b['B_loop_roll:float']
                target={**b,'B_loop_roll:float':val,'Kp_pitch_angle:float':'3.1' if board=='A' else '3.6',
                        'Kp_pitch_rate:float':'0.2','Ki_pitch_rate:float':'0.16',
                        'Kff_pitch_rate:float':'0.5' if board=='C' else '0.5729578'}
                assert len(a)==141 and b['B_loop_pitch:float']=='1' and a==target,[(k,v,target[k]) for k,v in a.items() if v!=target[k]]
                (out/f).parent.mkdir(exist_ok=True,parents=True)
                shutil.copy2(work/f,out/f)
            ident=f'{len(rows)+1:02d}'
            if sc=='roll20':
                row['指令_秒_滚转度_俯仰度_油门']='0/0/3/.25  6/0/3/.32  12/0/3/.42  16/0/3/.35  18/5/3/.35  21/-5/3/.35  24/0/3/.35'
            if sc=='speed20':
                row['指令_秒_滚转度_俯仰度_油门']='0/0/3/.25  6/0/3/.32  12/0/3/.42  16.4/0/3/.36  30/0/3/.24'
            row.update(编号=ident,场景=sc,方案=tag,时长_s=str(T),Vmin_m_s=m['vMin'],Vmax_m_s=m['vMax'],
                   滚转PID目标权重_A=val,俯仰外环P='3.1/3.6/3.6',俯仰内环P='0.2',俯仰内环I='0.16',
                   俯仰内环FF='0.5729578/0.5729578/0.5',总拍数=str(n),副翼触限拍=m['satA'],升降舵触限拍=m['satE'],
                   滚转RMSE_deg=m['rollRmse'],俯仰RMSE_deg=m['pitchRmse'],参数目录='profiles/'+tag,
                   数据文件=(outdir/'response.csv').relative_to(out).as_posix())
            v=np.loadtxt(src/'elevator.csv',skiprows=1,delimiter=',',usecols=(7,8,9))
            row.update(三机最低空速_m_s=v.min(),三机最高空速_m_s=v.max())
            rows.append(row)
            sessions.append(dict(id=ident,scenario=sc,variant=tag,session=m['session'],steps=n,
                pitch_P=0.2,pitch_I=0.16,roll_B=val))
        else:continue
        break
    assert len(set(x['session'] for x in sessions))==len(rows)>0
    write(out/'tables/conditions.csv',rows);write(out/'tables/runs.csv',sessions)
    print('Collected',len(rows),'independent runs with fixed pitch parameters.')

def trace(path):
    def load(name):return np.loadtxt(path/(name+'.csv'),skiprows=1,delimiter=',')
    return [load(f) for f in FILES[:-1]]

def analyse(out):
    rows=records(out/'tables/conditions.csv')
    metrics=[];steps=[];events=[];windows=[];channelrows=[];spectra=[]
    commands={}; expected=[(sc,name) for sc in SCENARIOS for name in PROFILES]
    for i,r in enumerate(rows):
        sc,tag=expected[i]
        assert sc==r['场景'] and tag==r['方案']
        T,times=SCENARIOS[sc];n=T*500
        label=dict(id=r['编号'],scenario=sc,pid=tag[:4],B=r['滚转PID目标权重_A'])
        tr,x,el,ail,seg=trace((out/r['数据文件']).parent)
        for dat,sz,hz in [(tr,4,50),(x,15,500),(el,10,500),(ail,13,500),(seg,7,50)]:
            assert dat.shape==(T*hz,sz) and np.isfinite(dat).all(),(tag,dat.shape)
            np.testing.assert_allclose(dat[:,0],np.arange(T*hz)/hz,rtol=0,atol=1.e-7)
        tt,ref,phi,theta=tr.T
        np.testing.assert_array_equal(commands.setdefault(sc,tr[:,[0,1,3]]),tr[:,[0,1,3]])
        t=x[:,0];p=x[:,4:7];q=x[:,7:10];vel=el[:,7:10]
        assert vel.max()<=20
        np.testing.assert_allclose([vel.min(),vel.max()],[float(r['三机最低空速_m_s']),float(r['三机最高空速_m_s'])])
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
        prm=[]
        for board in 'ABC':
            data=read((out/r['参数目录']/board/'params.cfg').read_bytes(),board)
            assert data['B_loop_pitch:float']=='1' and data['B_loop_roll:float']==label['B']
            assert data['roll_controller:int']=='1' and data['pitch_controller:int']=='0'
            assert data['B_loop_pitch:float']=='1' and data['Kp_pitch_rate:float']=='0.2' and data['Ki_pitch_rate:float']=='0.16'
            assert data['Kp_pitch_angle:float']==('3.1' if board=='A' else '3.6')
            assert data['Kff_pitch_rate:float']==('0.5' if board=='C' else '0.5729578')
            assert data['Kd_pitch_rate:float']=='0' and data['Ki_pitch_angle:float']=='0'
            if tag.endswith('r1'):
                base=read((out/'profiles'/(tag[:4]+'_b1')/board/'params.cfg').read_bytes(),board)
                assert {**base,'B_loop_roll:float':'1'}==data
            prm.append(data)
        def margin(chans,pwm):
            lo=np.array([float(cfg[f'pwm_servo{ch}_min_us:int']) for cfg in prm for ch in chans])
            hi=np.array([float(cfg[f'pwm_servo{ch}_max_us:int']) for cfg in prm for ch in chans])
            return np.minimum(pwm-lo,hi-pwm)
        m=margin([1,2],ail[:,7:13]);me=margin([3],el[:,4:7])
        np.testing.assert_array_equal(x[:,12],m.min(1));np.testing.assert_array_equal(x[:,13],me.min(1))
        rr=np.sqrt(np.mean((phi-ref)**2));pr=np.sqrt(np.mean((x[500::10,1:4]-theta[50:,None])**2))
        np.testing.assert_allclose([rr,pr],[float(r['滚转RMSE_deg']),float(r['俯仰RMSE_deg'])],atol=1.e-8)
        for j,ch in enumerate(CHANNELS):
            channelrows.append(dict(**label,channel=ch,cmd_min_us=ail[:,j+7].min(),cmd_max_us=ail[:,j+7].max(),
                min_margin=m[:,j].min(),limit_samples=(m[:,j]<=0).sum(),min_angle_deg=ail[:,j+1].min(),max_angle_deg=ail[:,j+1].max()))
        active=(tt>=18) if sc=='roll20' else (tt>=0)
        sat=x[:,12]<=0;hits=np.flatnonzero(sat)
        assert int(r['副翼触限拍'])==len(hits) and int(r['升降舵触限拍'])==int((x[:,13]<=0).sum())
        blocks=np.split(hits,np.flatnonzero(np.diff(hits)>1)+1) if len(hits) else []
        for b in blocks:
            which=np.flatnonzero((m[b]<=0).any(axis=0))
            events.append(dict(**label,start=t[b[0]],last=t[b[-1]],duration_ms=2*len(b),channels='/'.join(CHANNELS[ch] for ch in which)))
        tail=x[-1000:]
        metrics.append(dict(**label,roll_rmse=rr,active_rmse=np.sqrt(np.mean((phi[active]-ref[active])**2)),pitch_rmse=pr,roll_abs_deg=abs(phi).max(),
            maxV=vel.max(),VA=vel[:,0].max(),VB=vel[:,1].max(),VC=vel[:,2].max(),Vlo_active=vel[active.repeat(10)].min(),
            peak_p=abs(p).max(),peak_opp=abs(x[:,11]).max(),tail_opp_std=tail[:,11].std(),tail_p_std=tail[:,4:7].std(0).max(),
            peak_da=abs(ail[:,1:7]).max(),minA=m.min(),minE=me.min(),satA=len(hits),satE=(x[:,13]<=0).sum(),
            first_sat=t[hits[0]] if len(hits) else '',longest_ms=2*max(([len(b) for b in blocks] or [0])),run_s=T))
        for start in range(0,T-1):
            z=x[start*500:(start+2)*500];u=vel[start*500:(start+2)*500]
            windows.append(dict(**label,start=start,Vmin=u.min(),Vmax=u.max(),phi_ptp=np.ptp(phi[start*50:(start+2)*50]),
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
            steps.append(dict(**label,start=at,initial=prior,goal=goal,t10_ms=threshold(.1),t90_ms=threshold(.90),rise10_90_ms=threshold(.9)-threshold(.1),
                peak=vals[jpeak],peak_ms=20*jpeak,overshoot_deg=max(0,(vals[jpeak]-goal)*sign),
                settle_05deg_ms=20*(1+int(rem[-1])) if len(rem) and rem[-1]<len(vals)-1 else (0 if not len(rem) else ''),
                peak_p=abs(p[s]).max(),peak_opp=abs(x[s,11]).max(),satA=sat[s].sum(),minA=m[s].min(),
                max_da=abs(ail[s,1:7]).max(),minV=vel[s].min(),maxV=vel[s].max()))
    for stem,data in [('metrics',metrics),('steps',steps),('aileron_events',events),('channels',channelrows),('windows',windows),('spectra',spectra)]:
        if data:write(out/'tables'/(stem+'.csv'),data)
    print('Checked',len(rows),'traces,',len(steps),'step responses and',len(events),'aileron endpoint intervals.')

if __name__=='__main__':
    if len(sys.argv)==4:collect(*map(Path,sys.argv[1:]))
    elif len(sys.argv)!=2:raise SystemExit('python analyse.py [WORK PITCH_B20] RESULT')
    analyse(Path(sys.argv[-1]))
