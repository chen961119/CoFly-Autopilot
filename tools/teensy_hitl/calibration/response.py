from plant import plant, case, RATE_IDX
import numpy as np
from flight_logs import grid, read
from functools import lru_cache

def strips():
    raw=np.fromfile(case.decode(),dtype="<f8")
    assert list(raw[:3])==[3,31,30]
    t=raw[10+31*13:10+31*13+139*30].reshape(30,139)
    return np.array([t[:12,3:11].mean(axis=0),t[[12,13,16,17,20,21],3:11].mean(axis=0)])
foil=strips()
def alpha_map(par,speed):
    # Pitching velocity, elevator and two ailerons acting on the mean
    # specific normal force. Linearized strip forces, a=-1/2.
    s=np.array([.315,.03]); d=np.array([0,.75]); b=foil[:,-1]
    cla=foil[:,3]*par[[2,4]]; cle=foil[:,4]*par[[3,5]]
    lift=s*cla
    return np.array([.7625/(.5*1.225*speed**2),-sum(lift*(d+b))/speed,
                     -s[1]*cle[1],-s[0]*cle[0]])/sum(lift)

def directions():
    raw=np.fromfile(case.decode(),dtype="<f8")
    xyz=raw[10:10+31*3].reshape(31,3)
    R=raw[10+31*3:10+31*12].reshape(31,3,3).transpose(0,2,1)
    dirs=np.zeros((552,2))
    for i,(_,y,z) in enumerate(xyz):
        dirs[i*6:i*6+3,0]=R[i].T@[0.,-z,y]
        dirs[i*6+3:i*6+6,0]=R[i].T@[1.,0.,0.]
        dirs[i*6:i*6+3,1]=R[i].T@[0.,0.,-1.]
    return dirs

def kernel(par,speed,steps=110):
    info,A,B,_=plant(par,speed=speed)
    # Unit pitch rate, unit incidence, common elevator, common aileron pair.
    dirs=directions()
    dirs[:,1]*=speed
    U=np.column_stack([B[:,[1,4,7]].sum(axis=1),B[:,[0,2,3,5,6,8]].sum(axis=1)])
    C=np.zeros(552);C[RATE_IDX[1::3]]=1/3
    eye=np.eye(552)
    F=np.linalg.solve(eye-.001*A,eye)
    Ad=2*F-eye
    Bd=.002*(F@U)
    tap=[]
    for _ in range(steps):
        tap.append(C@Bd)
        C=C@Ad
    return info, C@dirs,np.array(tap[::-1]),A

def smooth(x,h):
    p=np.hanning(h);p=p/p.sum()
    return np.convolve(np.pad(x,(h//2,h//2),mode="edge"),p,mode="valid")

@lru_cache(None)
def dataset(name):
    return grid(name,step=.002)

def segment(name,start,end,delay=.010,steps=110):
    a=dataset(name);t=a['time']
    mask=(t>=start)&(t<end)
    def signal(x):return smooth(x,201)[mask]
    def servo(x,el):
        # first-order lag (15 ms) and delay, at 2 ms
        k=2/17 if el else 1-np.exp(-.002/.015)
        z=np.convolve(np.interp(t-delay,t,x),k*(1-k)**np.arange(120))[:len(x)]
        return signal(z)
    assert np.min(a['airspeed'][mask,0])>=8 and np.max(a['gap'][mask])<=.045
    q=signal(a["ang_vel[1]"].mean(1))
    nz=signal(a["acc[2]"].mean(1))
    e=servo(a["e"].mean(1),True)
    da=servo((a['l']+a['r']).mean(1)*.5,False)
    vals=np.stack([nz,q,e,da],axis=1)
    vals-=vals.mean(axis=0)
    dt=t[mask]
    take=np.arange(0,len(dt)-steps,11)
    windows=take[:,None]+np.arange(steps)[None,:]
    speed=np.median(a['airspeed'][mask,0])
    return dt[take],speed,vals[take],vals[windows,2:],q[take+steps]-q[take]

def evaluate(par,sample,speed=None):
    t,sp,initial,control,observed=sample
    sp=sp if speed is None else speed
    par=np.array(par)
    info,d,k,A=kernel(par,sp,control.shape[1])
    w=d[1]*alpha_map(par,sp)
    w[1]+=d[0]-1
    pred=initial@w+np.einsum("nij,ij->n",control,k)
    return pred,info,A

SWITCHES=(534.51,569.23)
def decay(t0,begin=.065,end=.39):
    # Use native time stamps, shared quadratic trend for manoeuvre, separate
    # quadratures and offsets for B/C to tolerate a fixed board clock offset.
    parts=[]
    for i,c in enumerate('BC'):
        a,p=read('F20'+c)
        t=a['time']-t0
        m=(t>=begin)&(t<end)
        assert np.all(a['currentFlightMode'][m]==0)
        parts.append(np.c_[t[m]-begin,0*t[m]+i,a['ang_vel[1]'][m]])
    t,b,y=np.vstack(parts).T
    best=(np.inf,5,10)
    for step,n in [(.1,29),(.01,10),(.001,10)]:
        f0,g0=best[1:]
        for f in f0+np.arange(-n,n+1)*step:
            for g in g0+np.arange(-n,n+1)*4*step:
                z=np.exp((-g+2j*np.pi*f)*t)
                X=np.column_stack([t**0,b,t,t**2,z.real,z.imag,b*z.real,b*z.imag])
                err=np.mean((y-X@np.linalg.lstsq(X,y,rcond=None)[0])**2)**.5
                if err<best[0]: best=(err,f,g)
    return np.array([*best,len(t)])

def mode(A):
 lam,V=np.linalg.eig(A)
 Q=V[RATE_IDX[1::3]]
 sel=(lam.imag>2*np.pi*3)&(lam.imag<2*np.pi*10)&(np.abs(Q[1]-Q[2])>1.7*np.max(abs(V[RATE_IDX]),axis=0))
 if np.count_nonzero(sel)!=1:raise ValueError("Opposing pitch mode not isolated")
 j=np.flatnonzero(sel)[0]
 return np.array([lam[j].imag/(2*np.pi),-lam[j].real])
