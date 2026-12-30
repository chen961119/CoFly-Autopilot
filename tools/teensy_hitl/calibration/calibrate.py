"""Common pitch and opposing-pitch calibration using F20 training data only."""
import os
os.environ["OPENBLAS_NUM_THREADS"]="1"
import numpy as np
from flight_logs import OUT
from plant import plant
from response import mode,decay,segment,dataset,evaluate,SWITCHES

TRAIN=("F20",535.,542.4)
CHECK=("F20",569.7,579.6)
OTHER=[("F12",187.,193.),("F12",193.,200.9),("F12",201.55,211.15)]

def speed_at(t0):
    a=dataset("F20")
    m=(a["time"]>=t0+.065)&(a["time"]<t0+.39)
    return float(np.median(a["airspeed"][m,0]))

def params(x):
    return np.array([x[0]*.01,x[1]*.005,1.,1.,x[2],x[3]])

def fit(delay=.010,vs=1.,dw=1.,iters=5):
    sample=segment(*TRAIN,delay=delay)
    v=vs*speed_at(SWITCHES[0])
    measurement=decay(SWITCHES[0])[1:3]
    def residual(x):
        # Adjacent predictions overlap. Weight RMS of the whole window once.
        y,_,_=evaluate(params(x),sample,vs*sample[1])
        predicted=mode(plant(params(x),speed=v)[1]) # same manoeuvre, median speed approximation
        r=(y-sample[-1])/(.1*np.sqrt(len(y)))
        return np.r_[r,(predicted-measurement)/[.25,6./dw],
                     (x[2:]-1)/[.45,.5],x[1]/3.]
    x=np.array([-2.,.7,1.1,.75])
    for _ in range(iters):
        r=residual(x)
        J=np.stack([(residual(x+.01*u)-r)/.01 for u in np.eye(4)],axis=1)
        dx=np.linalg.solve(J.T@J+.03*np.eye(4),J.T@r)
        a=np.clip(x-dx,[-4.,0.,.6,.35],[0.,4.,2.2,1.65])
        if np.linalg.norm(a-x)<.0005: break
        x=a
    return params(x)

def trial(option):
    name, kwargs=option
    p=fit(**kwargs)
    info=plant(p,False)[0]
    print(name,p,info[5:8],flush=True)
    return [name,*p,info[5],info[7]]


if __name__=="__main__":
    from concurrent.futures import ThreadPoolExecutor
    import csv
    opts=[("reference",{}),("speed_x0.90",dict(vs=.9)),("speed_x1.10",dict(vs=1.1)),
          ("delay_30ms",dict(delay=.030)),("half_decay_weight",dict(dw=.5))]
    with ThreadPoolExecutor(max_workers=3) as pool:
        rows=list(pool.map(trial,opts))
    with (OUT/"sensitivity.csv").open("w",newline="") as f:
        w=csv.writer(f)
        w.writerow(["fit","tail_mass_delta_kg","added_J_kgm2","wing_cla","aileron","tail_cla","elevator","cg_aft_m","Iyy_kgm2"])
        w.writerows(rows)
    np.savetxt(OUT/"fitted.txt", [rows[0][1:7]])
