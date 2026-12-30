"""Audit 500 Hz SIL signals and compare the same two inner-loop inputs on all three nodes."""
from pathlib import Path
import numpy as np, csv, json, sys, shutil
from profiles import TRIALS,read
from conditions import CASES

def rows(p):
    with p.open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def write(p,items):
    p.parent.mkdir(exist_ok=True,parents=True)
    with p.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(items[0]));w.writeheader();w.writerows(items)
def cp(a,b):
    b.parent.mkdir(exist_ok=True,parents=True)
    if not b.exists() or b.read_bytes()!=a.read_bytes():shutil.copy2(a,b)
def load(d):
    table=lambda k:np.loadtxt(d/(k+'.csv'),skiprows=1,delimiter=',')
    raw,el,indi,cmd=map(table,['response','elevator','indi','tracking'])
    a=np.stack([np.fromfile(d/f'air_{b}.bin',dtype='<f4').reshape(-1,14).astype(float) for b in [1,2,3]],axis=1)
    assert len(raw)==len(a)==len(el)==len(indi)*10==len(cmd)*10
    np.testing.assert_allclose(a[:,:,0],np.tile(np.arange(len(a))[:,None]*2000,(1,3)),rtol=0,atol=0)
    np.testing.assert_allclose(raw[:,0],np.arange(len(a))*.002,atol=1e-8)
    idx=np.arange(len(a));take=(idx//5)*5+(idx%5>=3)*3
    np.testing.assert_allclose(a[:,:,1],el[take,7:10],atol=2e-6,rtol=0)
    np.testing.assert_allclose(a[:,:,2],-275.768*(np.clip(a[:,:,1],10,20)/15)**2,atol=.0002,rtol=0)
    np.testing.assert_allclose(a[:,:,5],a[:,:,12]*(a[:,:,3]-a[:,:,4])/a[:,:,2],atol=3e-7,rtol=0)
    for i,h in [(10,1),(11,4),(3,7),(4,10),(9,13)]:
        np.testing.assert_allclose(np.rad2deg(a[::10,:,i]),indi[:,h:h+3],atol=.0004,rtol=1e-6)
    z=dict(t=raw[:,0],theta=raw[:,1:4],p=raw[:,4:7],q=raw[:,7:10],margin=raw[:,12:15],speed=el[:,7:10],de=el[:,1:4],pwm=el[:,4:7],target=cmd[:,3].repeat(10),roll=cmd[:,2].repeat(10),rollRef=cmd[:,1].repeat(10))
    for i,k in enumerate(['t_us','V','G','ar','a','inc','hat','rateHit','travelHit','u','qr','qf','k','mode']):
        z[k]=np.degrees(a[:,:,i]) if i in (3,4,5,6,9,10,11) else a[:,:,i]
    return z
def sl(u,v):return slice(round(u*500),round(v*500))
def rms(x):return np.sqrt(np.mean(x*x))
def crossing(x,v):
    t=np.flatnonzero(x>=v)
    return 2*int(t[0]) if len(t) else ''
def probe(z,tag):
    q,k,f=TRIALS[tag]
    out=[]
    for t0 in (2,15):
        acc=sl(t0,t0+.64);rate=sl(t0+2,t0+3.5);qpos=sl(t0+2,t0+2.5)
        steady=sl(t0+1,t0+2)
        for j,b in enumerate('ABC'):
            qf=z['qf'][rate,j];qr=z['qr'][rate,j]
            ac=z['a'][acc,j];ar=z['ar'][acc,j]
            np.testing.assert_allclose(qr,np.repeat([5,-5,0],250),atol=.0001)
            np.testing.assert_allclose(ar,np.repeat([45,-45,-45,45],80),atol=.0001)
            out.append(dict(tag=tag,Kq=q,Ka=k,Hz=f,board=b,start=t0,Va=z['V'][acc,j][0],Vq=z['V'][rate,j][0],
                a_rmse=rms(ac-ar),a90_ms=crossing(ac[:80],40.5),a_peak=abs(ac).max(),a_positive=np.mean(ac[50:80]),pulse_mean=ac[:80].mean(),pulse_peak=ac[:80].max(),model_dq=z["q"][t0*500+80,j]-z["q"][t0*500,j],
                q_rmse=rms(qf-qr),q90_ms=crossing(qf[:250],4.5),q_pos_overshoot=max(0,qf[:250].max()-5),
                q_reverse_overshoot=max(0,-5-qf[250:500].min()),stop_peak=abs(qf[545:]).max(),q_end_rms=rms(qf[650:]),q_true_rmse=rms(z['q'][rate,j]-qr),
                qd_in_rate_rms=rms(z['a'][rate,j]-z['ar'][rate,j]),rest_qstd=z['q'][steady,j].std(),rest_astd=z['a'][steady,j].std(),de_span=np.ptp(z['de'][rate,j])))
    return out
def screen(work):
    allp=[]
    for tag in TRIALS:
        d=work/'probe'/tag
        if not (d/'air_3.bin').is_file():continue
        z=load(d)
        out=probe(z,tag);allp.extend(out)
        for t in [2,15]:
            items=[r for r in out if r['start']==t]
            print('%-8s'%tag,t,*('%6.2f'%max(r[k] for r in items) for k in 'Va Vq a_rmse a_peak a_positive q_rmse q90_ms q_pos_overshoot q_reverse_overshoot q_end_rms rest_qstd rest_astd'.split()))
    if allp:write(work/'probe_metrics.csv',allp)
if __name__=='__main__':screen(Path(sys.argv[1]))
