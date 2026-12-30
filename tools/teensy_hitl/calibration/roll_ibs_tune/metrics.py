"""Derive response and saturation measures directly from SIL exports."""
from prepare import W, H, D, read
from pathlib import Path
import numpy as np, csv,json
O=H/'runs/roll_ibs_tune'
def arr(p,name):
    return np.loadtxt(p/(name+'.csv'),delimiter=',',skiprows=1)
def write(p,rows):
    p.parent.mkdir(exist_ok=True,parents=True)
    with p.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def summary(p):
    sc=p.parent.name
    tag=p.name.removesuffix('_stock')
    pf=W/'profiles'/tag
    params=[read((pf/b/'params.cfg').read_bytes(),b) for b in 'ABC']
    source=next(csv.DictReader((p/'metrics.csv').open()))
    tr=arr(p,'tracking');x=arr(p,'response');a=arr(p,'aileron');e=arr(p,'elevator')
    cmd=np.loadtxt(p/'command.csv',delimiter=',')
    N=int(cmd[-1,0])*500
    stats=json.loads(next(p.glob('tp*/sil.json')).read_text())
    ibs=source['roll']=='2'
    settings=np.loadtxt(p/'complete.txt')
    assert len(stats)==3 and [z['board'] for z in stats]==[1,2,3]
    for z in stats:
        assert z['aborted'] and not z['errors'] and z['commits']==z['cycles']==N and z['parameter_acks']>0
        if p.name==tag:
            np.testing.assert_allclose(np.array(z['ibs'],float),settings[[0,1,2,3,4,7]])
            if z['board']==1:np.testing.assert_allclose(np.array(z['ibs_trial'].split(','),float),[settings[5],settings[6],0])
    for data,n,c in [(x,N,15),(a,N,16),(e,N,10),(tr,N//10,4)]:
        assert data.shape==(n,c) and np.isfinite(data).all()
        np.testing.assert_allclose(data[:,0],np.arange(n)*N/n*.002,atol=1e-7)
    def margins(chs,y):
        bnd=lambda name:np.array([int(b[f'pwm_servo{ch}_{name}_us:int']) for b in params for ch in chs])
        return np.minimum(y-bnd('min'),bnd('max')-y)
    ma=margins([1,2],a[:,7:13]);me=margins([3],e[:,4:7])
    np.testing.assert_array_equal(x[:,12],ma.min(1));np.testing.assert_array_equal(x[:,13],me.min(1))
    assert e[:,7:].min()>=10-1e-6 and e[:,7:].max()<=20
    t,r,y,h=tr.T
    step_times=cmd[1:,0][np.diff(cmd[:,1])!=0]
    v=e[:,7:]
    m=dict(case=sc,tag=p.name)
    steps=[]
    for start,end in zip(step_times,[*step_times[1:],step_times[-1]+(2 if sc=='screen' else 3)]):
        i,j=round(50*start),round(50*end)
        q=y[i:j];target=r[j-1];old=r[i-1];d=target-old; sign=np.sign(d)
        def reached(level):
            hit=np.where((q-old)/d>=level)[0]
            return hit[0]*20 if hit.size else float('nan')
        over=max(0,float(((q-target)*sign).max()))
        late=np.flatnonzero(abs(q-target)>.5)
        settle=0 if not late.size else (late[-1]+1)*20 if late[-1]+1<len(q) else float('nan')
        steps.append(dict(**m,start_s=start,end_s=end,from_deg=old,to_deg=target,V_A=v[10*i,0],t90_ms=reached(.9),rise_ms=reached(.9)-reached(.1),overshoot_deg=over,overshoot_pct=100*over/abs(d),settle_half_deg_ms=settle,error_end_deg=q[-1]-target))
    i=int(50*step_times[0]);j=int(50*steps[-1]['end_s'])
    q=slice(10*i,10*j)
    t0=x[:,0]>=cmd[-1,0]-2
    pRate=x[:,4:7];opp=x[:,11]
    # Linearly detrend the terminal two seconds before reporting its dominant frequency.
    vtail=pRate[t0];u=np.column_stack((np.ones(1000),np.arange(1000)))
    z=vtail-u@np.linalg.lstsq(u,vtail,rcond=None)[0]
    amp=abs(np.fft.rfft(z*np.hanning(1000)[:,None],axis=0))/250
    freq=.5*np.unravel_index(amp[1:].argmax(),amp[1:].shape)[0]+.5
    q_end=x[t0,7:10]
    q_ac=q_end-u@np.linalg.lstsq(u,q_end,rcond=None)[0]
    q_spec=abs(np.fft.rfft(q_ac*np.hanning(len(q_end))[:,None],axis=0))/250
    q_freq=.5*(1+q_spec[1:].max(1).argmax())
    ctrl=arr(p,'ibs') if ibs else None
    if ibs:
        assert ctrl.shape==(len(t),21)
        if settings[-1]: assert not ctrl[:,15].any()
    metrics=dict(**m,session=source['session'],vmin=v.min(),vmax=v.max(),v_action_min=v[q].min(),v_action_max=v[q].max(),
        rmse=np.mean((r[i:j]-y[i:j])**2)**.5,rmse_all=np.mean((r-y)**2)**.5,
        t90=np.mean([b['t90_ms'] for b in steps]),rise=np.mean([b['rise_ms'] for b in steps]),
        over=max(b['overshoot_deg'] for b in steps),percent=max(b['overshoot_pct'] for b in steps),
        p_tail=vtail.std(0).max(),p_tail_hz=freq,p_tail_amp=amp[1:].max(),p_opp=abs(opp[q]).max(),p_opp_tail=opp[t0].std(),
        roll_tail_ptp=np.ptp(y[-100:]),pitch_rmse=np.mean((x[q,1:4]-np.repeat(h[i:j],10)[:,None])**2)**.5,
        pitch_peak=abs(x[q,1:4]-np.repeat(h[i:j],10)[:,None]).max(),q_tail=x[t0,7:10].std(0).max(),q_tail_hz=q_freq,
        max_da=abs(a[:,1:7]).max(),max_de=abs(e[:,1:4]).max(),minA=ma.min(),minE=me.min(),minR=x[:,14].min(),
        satA_ms=2*np.sum(ma.min(1)<=0),satE_ms=2*np.sum(me.min(1)<=0),satR_ms=2*np.sum(x[:,14]<=0),
        ibs_bound_samples=((ctrl[:,15:18]<=-11.9999)|(ctrl[:,15:18]>=23.9999)).any(1).sum() if ibs else '',
        max_center=abs(ctrl[:,15]).max() if ibs else '')
    assert abs(metrics['rmse_all']-float(source['rollRmse']))<1e-7
    return metrics,steps
if __name__=='__main__':
    allm=[];alls=[];cmds={}
    for file in sorted(W.glob('*/*/complete.txt')):
        p=file.parent
        a,s=summary(p)
        c=arr(p,'tracking')[:,[0,1,3]]
        np.testing.assert_array_equal(c,cmds.setdefault(a['case'],c))
        allm.append(a);alls.extend(s)
        print(a['case'],a['tag'],*[round(float(a[k]),3) for k in ('rmse','t90','over','percent','p_tail','p_opp','minA','satA_ms','pitch_rmse','v_action_max')])
    write(O/'tables/metrics.csv',allm);write(O/'tables/steps.csv',alls)
