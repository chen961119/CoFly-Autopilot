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
    raw,el,cmd=map(table,['response','elevator','tracking'])
    pid=d.name=='pid'
    indi=cmd if pid else table('indi')
    a=np.stack([np.fromfile(d/f'air_{b}.bin',dtype='<f4').reshape(-1,14).astype(float) for b in [1,2,3]],axis=1)
    assert len(raw)==len(a)==len(el)==len(indi)*10==len(cmd)*10
    np.testing.assert_allclose(a[:,:,0],np.tile(np.arange(len(a))[:,None]*2000,(1,3)),rtol=0,atol=0)
    np.testing.assert_allclose(raw[:,0],np.arange(len(a))*.002,atol=1e-8)
    idx=np.arange(len(a));take=(idx//5)*5+(idx%5>=3)*3
    np.testing.assert_allclose(a[:,:,1],el[take,7:10],atol=2e-6,rtol=0)
    G=0 if pid else TRIALS[d.name][1]
    np.testing.assert_allclose(a[:,:,2],-G*(np.clip(a[:,:,1],10,20)/15)**2,atol=.0002,rtol=0)
    if G:np.testing.assert_allclose(a[:,:,5],a[:,:,12]*(a[:,:,3]-a[:,:,4])/a[:,:,2],atol=3e-7,rtol=0)
    for i,h in [] if pid else [(10,1),(11,4),(3,7),(4,10),(9,13)]:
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
