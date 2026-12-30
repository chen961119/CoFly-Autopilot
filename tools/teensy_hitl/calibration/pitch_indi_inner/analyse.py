"""Copy and audit the saved three-node native SIL traces, then form comparison tables."""
from measure import *
def collect(root,work,tags):
    for tag in tags:
        for name in ['kacc.txt']+[b+'/params.cfg' for b in 'ABC']:
            p=Path('profiles')/tag/name
            cp(work/p,root/p)
    for sc in CASES:
        for tag in tags:
            src=work/sc/tag
            if not (src/'air_3.bin').exists():continue
            d=root/'records'/sc/tag
            for f in [*src.glob('*.csv'),*src.glob('*.bin')]:cp(f,d/f.name)
            log,=src.glob('tp*/sil.json');cp(log,d/'sil.json')

def analyse(root,work=None):
    cfg=json.loads((root/'study.json').read_text(encoding='utf8'))
    chosen=cfg.get('choice','')
    tags=cfg['trials']
    if work:collect(root,work,tags)
    param={}
    for tag in tags:
        q,k,f=TRIALS[tag]
        assert float((root/'profiles'/tag/'kacc.txt').read_text())==k
        for b in 'ABC':
            s=read((root/'profiles'/tag/b/'params.cfg').read_bytes(),b)
            param[tag,b]=s
            assert s=={**param['base',b],'indi_pitch_q_gain:float':str(q),'indi_pitch_cmd_lpf_fc_hz:float':str(f)}
    conditions=[];signals=[];samples=[];probes=[];steps=[];summary=[];seen=set();pair={}
    validation=('slow','hold20','highStep','lowPair','challenge','roll20')
    cases=[('probe',tag) for tag in tags if tag!='q28f6']
    cases.extend((sc,tag) for tag in ['base','r6'] for sc in validation)
    if 'q28f6' in tags:cases.extend((sc,'q28f6') for sc in ('probe','highStep','hold20','slow','lowPair','challenge','roll20'))
    for ix,(sc,tag) in enumerate(cases,1):
        d=root/'records'/sc/tag
        if not (d/'air_3.bin').is_file():
            if not work:raise FileNotFoundError(d)
            continue
        title,T,starts,plan=CASES[sc];z=load(d)
        n=T*500;assert len(z['q'])==n
        M,=rows(d/'metrics.csv')
        assert M['label']==tag and M['pitch']==M['roll']=='1'
        assert M['session'] not in seen
        seen.add(M['session'])
        nodes=json.loads((d/'sil.json').read_text())
        assert len(nodes)==3
        for b,r in enumerate(nodes,1):
            assert r['board']==b and r['cycles']==r['commits']==n and r['aborted'] and not r['errors'] and r['parameter_acks']>0
        for key in ['target','rollRef']:
            np.testing.assert_array_equal(z[key],pair.setdefault((sc,key),z[key]))
        q,k,f=TRIALS[tag]
        assert np.max(abs(z['k']-k))<1e-6
        active=z['mode']!=1
        assert np.max(abs((z['ar']-q*(z['qr']-z['qf']))[active]))<.002
        mask=np.zeros(n)
        if sc=='probe':
            probes+=probe(z,tag)
            for a in (2,15):mask[sl(a,a+.64)]=1;mask[sl(a+2,a+3.5)]=2
        np.testing.assert_array_equal(z['mode'],mask[:,None].repeat(3,1))
        assert z['speed'].min()>=10 and z['speed'].max()<=20
        for key in z:assert np.isfinite(z[key]).all()
        assert all(int(M['sat'+name])==np.count_nonzero(z['margin'][:,i]<=0) for i,name in enumerate('AER'))
        assert abs(rms(z['theta'][500::10]-z['target'][500::10,None])-float(M['pitchRmse']))<1e-7
        def peak(v):return abs(v).max()
        rid=dict(id=f'{ix:02d}',scenario=sc,profile=tag)
        conditions.append(dict(**rid,duration_s=T,satA=M['satA'],satE=M['satE'],
            roll='三机柔性 · 分段滚转 P = 7.5  ｜  俯仰外环 P = 5  ｜  空速区间 10–20 m/s  ｜  500 Hz',
            pitch=f'俯仰 INDI    Kq = {q} /s    角加速度修正系数 = {k:g}    命令低通 {f} Hz    G = −275.768 × (V / 15)²',
            Kq=q,Ka=k,Hz=f,schedule=plan,session=M['session'],file=(d/'response.csv').relative_to(root).as_posix()))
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
                q_error_rms=rms(z['qr'][500:,b]-z['qf'][500:,b]),a_error_rms=rms(z['ar'][500:,b]-z['a'][500:,b])))
        if sc!='probe':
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
                            q_error_rms=rms(z['qr'][window,b]-z['qf'][window,b]),a_error_rms=rms(z['ar'][window,b]-z['a'][window,b]),
                            peak_q=peak(z['q'][window,b]),peak_acc_cmd=peak(z['ar'][window,b]),peak_acc=peak(z['a'][window,b])))
        seg=sl(18,30) if sc=='hold20' else sl(T-2,T)
        summary.append(dict(**rid,**{key:M[key] for key in ['rollRmse','pitchRmse','minA','minE','satA','satE','satR']},
            minR=z['margin'][:,2].min(),vmin=z['speed'].min(),vmax=z['speed'].max(),
            tail_q=z['q'][seg].std(0).max(),tail_a=z['a'][seg].std(0).max(),tail_angle=np.ptp(z['theta'][seg],axis=0).max(),tail_de=np.ptp(z['de'][seg],axis=0).max(),
            tail_inc=z['inc'][seg].std(0).max(),max_overshoot=max([r['overshoot'] for r in steps if r['id']==rid['id']] or [''])))
    for key,batch in [('conditions',conditions),('metrics',summary),('checks',signals),('probe',probes),('steps',steps)]:
        if batch:write(root/'tables'/(key+'.csv'),batch)
    print('Verified',len(summary),'trials,',sum(r['cycles'] for r in signals),'node cycles and',len(steps),'pitch steps')
if __name__=='__main__':analyse(*map(Path,sys.argv[1:]))
