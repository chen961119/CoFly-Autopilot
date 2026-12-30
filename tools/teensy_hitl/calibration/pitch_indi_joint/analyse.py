"""Copy and audit the saved three-node native SIL traces, then form comparison tables."""
from measure import *
from profiles import expected,LIMITS,EXPERIMENTS
def collect(root,work,tags):
    for tag in tags:
        for name in ['test.txt']+[b+'/params.cfg' for b in 'ABC']:
            p=Path('profiles')/tag/name
            cp(work/p,root/p.with_suffix('.cfg.sil') if p.suffix=='.cfg' else root/p)
    for sc in CASES:
        for tag in tags:
            src=work/sc/tag
            if not (src/'air_3.bin').exists():continue
            d=root/'records'/sc/tag
            for f in [*src.glob('*.csv'),*src.glob('*.bin')]:
                if f.name!='schedule.csv':cp(f,d/f.name)
            if (src/'sil.json').exists():cp(src/'sil.json',d/'sil.json')
            else:
                log,=src.glob('tp*/sil.json');cp(log,d/'sil.json')

def analyse(root,work=None):
    cfg=json.loads((root/'study.json').read_text(encoding='utf8'))
    cases=cfg['cases']
    tags=list(dict.fromkeys(tag for sc,tag in cases))
    if work:collect(root,work,tags)
    for tag in tags:
        for b in 'ABC':
            base=(root/'profiles/prev'/b/'params.cfg.sil').read_bytes()
            assert (root/'profiles'/tag/b/'params.cfg.sil').read_bytes()==expected(base,b,tag)
    param={(tag,b):read((root/'profiles'/tag/b/'params.cfg.sil').read_bytes(),b) for tag in tags for b in 'ABC'}
    conditions=[];signals=[];probes=[];steps=[];summary=[];seen=set();pair={}
    for ix,(sc,tag) in enumerate(cases,1):
        d=root/'records'/sc/tag
        if not (d/'air_3.bin').is_file():
            if not work:raise FileNotFoundError(d)
            continue
        title,T,starts,plan=CASES[sc];z=load(d)
        n=T*500;assert len(z['q'])==n
        M,=rows(d/'metrics.csv')
        pid=tag=='pid'
        assert (M['label']==tag or (M['label']=='q28f6' and tag=='prev')) and M['pitch']==str(int(not pid)) and M['roll']=='1'
        assert M['session'] not in seen
        seen.add(M['session'])
        nodes=json.loads((d/'sil.json').read_text())
        assert len(nodes)==3
        for b,r in enumerate(nodes,1):
            assert r['board']==b and r['cycles']==r['commits']==n and r['aborted'] and not r['errors'] and r['parameter_acks']>0
        for key in ['target','rollRef']:
            np.testing.assert_array_equal(z[key],pair.setdefault(('slow' if sc in ('soft','hard') else sc,key),z[key]))
        q,G,f,dly,tau,ahz,rf=TRIALS[tag]
        k=0 if pid else .7
        gj={'soft':35,'hard':140}.get(sc,EXPERIMENTS.get(tag,('',70))[1])
        aligned=tag in cfg['matched']
        assert np.max(abs(z['k']-k))<1e-6
        active=z['mode']!=1
        if not pid:assert np.max(abs((z['ar']-q*(z['qr']-z['qf']))[active]))<.002
        mask=np.zeros(n)
        if sc in ('probe','rate'):
            for a in (2,15):
                if sc=='probe':
                    mask[sl(a,a+.64)]=1
                    np.testing.assert_allclose(z['ar'][sl(a,a+.64)],np.tile(np.repeat([45,-45,-45,45],80)[:,None],(1,3)),atol=.0001)
                mask[sl(a+2,a+3.5)]=2
                for b in range(3):
                    qf=z['qf'][sl(a+2,a+3.5),b];qr=z['qr'][sl(a+2,a+3.5),b]
                    np.testing.assert_allclose(qr,np.repeat([5,-5,0],250),atol=.0001)
                    l=sl(a,a+.64)
                    probes.append(dict(scenario=sc,tag=tag,board='ABC'[b],time=a+2,V=z['V'][(a+2)*500,b],
                        q90=crossing(qf[:250],4.5),qrms=rms(qf-qr),pos=max(0.,qf[:250].max()-5),rev=max(0.,-5-qf[250:500].min()),
                        tail=rms(qf[650:]),armse=rms(z['a'][l,b]-z['ar'][l,b]) if sc=='probe' else '',dq=z['q'][a*500+80,b]-z['q'][a*500,b] if sc=='probe' else ''))
        np.testing.assert_array_equal(z['mode'],mask[:,None].repeat(3,1))
        assert z['speed'].min()>=(9.99 if tag in EXPERIMENTS or sc in ('soft','hard') else 10) and z['speed'].max()<=20
        for key in z:assert np.isfinite(z[key]).all()
        assert all(int(M['sat'+name])==np.count_nonzero(z['margin'][:,i]<=0) for i,name in enumerate('AER'))
        assert abs(rms(z['theta'][500::10]-z['target'][500::10,None])-float(M['pitchRmse']))<1e-7
        def peak(v):return abs(v).max()
        rid=dict(id=f'{ix:02d}',scenario=sc,profile=tag)
        conditions.append(dict(**rid,duration_s=T,satA=M['satA'],satE=M['satE'],
            roll='三机柔性 · 分段滚转 P = 7.5  ｜  俯仰外环 P = 5  ｜  空速区间 10–20 m/s  ｜  500 Hz'+(f'  ｜  主翼 GJ {gj} N·m²' if tag in EXPERIMENTS or sc in ('soft','hard') else ''),
            pitch='固定 PID    角速度 P 0.2   I 0.3    FF  A/B 0.573  C 0.5' if pid else f'INDI   Kq {q}    G15 −{G}    舵偏低通 {f} Hz    估计 {dly}+{tau} ms    角加速度 {ahz} Hz    同步滤波 {int(aligned)}    前馈 {LIMITS.get(tag,10)} °/s、{rf} Hz',
            paired=int(aligned),G15=-G,delay=dly,tau=tau,acc=ahz,slope=LIMITS.get(tag,10),ref=rf,
            Kq=q,Ka=k,Hz=f,GJ=gj,schedule=plan,session=M['session'],file=(d/'response.csv').relative_to(root).as_posix()))
        keys='V G ar a inc hat rateHit travelHit u qr qf k mode'.split()
        x=np.column_stack([z['t']]+[z[key] for key in keys])
        p=d/'schedule.csv'
        if not p.exists():
            np.savetxt(p,x,delimiter=',',header='t,'+','.join(key+'_'+b for key in keys for b in 'ABC'),comments='',fmt='%.12g')
        else:np.testing.assert_allclose(x,np.loadtxt(p,skiprows=1,delimiter=','),rtol=1e-10,atol=1e-10)
        for b in range(3):
            lo,hi=[int(param[tag,'ABC'[b]][f'pwm_servo3_{v}_us:int']) for v in ('min','max')]
            pwm=z['pwm'][:,b]
            m=np.minimum(pwm-lo,hi-pwm)
            signals.append(dict(**rid,board='ABC'[b],cycles=n,min_PWM_margin=m.min(),slew=int(z['rateHit'][:,b].sum()),travel=int(z['travelHit'][:,b].sum()),
                max_cmd=peak(z['u'][:,b]),max_inc=peak(z['inc'][:,b]),min_V=z['V'][:,b].min(),max_V=z['V'][:,b].max(),
                q_error_rms=rms(z['qr'][500:,b]-z['qf'][500:,b]),a_error_rms='' if pid else rms(z['ar'][500:,b]-z['a'][500:,b])))
        if sc not in ('probe','rate','band'):
            for a in starts:
                h=int(a*500);window=sl(a,a+3);cmd=z['target']
                i=np.median(cmd[h-200:h]);goal=np.median(cmd[h+300:h+1000]);dy=goal-i
                for b in range(3):
                    y=z['theta'][window,b];pr=(y-i)/dy
                    os=max(0,((y-goal)*np.sign(dy)).max())
                    outside=np.flatnonzero(abs(pr-1)>.05)
                    settled=outside[-1]+1 if len(outside) else 0
                    steps.append(dict(**rid,board='ABC'[b],start=a,V0=z['speed'][h,b],initial=i,goal=goal,overshoot=os,pct=os*100/abs(dy),
                            t90_ms=crossing(pr,.9),settle5_ms=settled*2 if settled<=1350 else '',
                            q_error_rms=rms(z['qr'][window,b]-z['qf'][window,b]),a_error_rms='' if pid else rms(z['ar'][window,b]-z['a'][window,b]),
                            peak_q=peak(z['q'][window,b]),peak_acc_cmd=peak(z['ar'][window,b]),peak_acc=peak(z['a'][window,b])))
        seg=sl(18,30) if sc=='hold20' else sl(T-(1 if sc=='band' else 2),T)
        if sc=='band':
            y=z['theta'][sl(2.5,4.5)];n0,r=1250,z['target'][1700]
            cmd=z['u'];pr=(y-3)/(r-3)
            times=[crossing(pp,.9) for pp in pr.T]
            t90=max(times) if all(str(t) for t in times) else ''
            spec=abs(np.fft.rfft((z['q'][seg,0]-np.mean(z['q'][seg,0]))*np.hanning(500)))
            band=dict(bandOS=max(0,y.max()-r),bandT90=t90,du20=peak(cmd[n0+10]-cmd[n0-1]),qHz=int(np.argmax(spec[1:]))+1)
        else:band=dict(bandOS='',bandT90='',du20='',qHz='')
        summary.append(dict(**rid,**band,**{key:M[key] for key in ['rollRmse','pitchRmse','minA','minE','satA','satE','satR']},
            minR=z['margin'][:,2].min(),vmin=z['speed'].min(),vmax=z['speed'].max(),
            tail_q=z['q'][seg].std(0).max(),tail_a=z['a'][seg].std(0).max(),tail_angle=np.ptp(z['theta'][seg],axis=0).max(),tail_de=np.ptp(z['de'][seg],axis=0).max(),
            tail_inc=z['inc'][seg].std(0).max(),max_overshoot=max([r['overshoot'] for r in steps if r['id']==rid['id']] or [''])))
    for key,batch in [('conditions',conditions),('metrics',summary),('checks',signals),('probe',probes),('steps',steps)]:
        if batch:write(root/'tables'/(key+'.csv'),batch)
    print('Verified',len(summary),'trials,',sum(r['cycles'] for r in signals),'node cycles and',len(steps),'pitch steps')
if __name__=='__main__':analyse(*map(Path,sys.argv[1:]))
