"""Window checks for the two dwell tests. No feedback from these estimates to the SIL."""
from pathlib import Path
import sys
import numpy as np
from analyse import rows,write

def make(root):
    out=[]
    for row in rows(root/'tables/metrics.csv'):
        sc=row['scenario']
        if sc not in ('speed20','indiTune'):continue
        folder=root/'records'/sc/row['profile']
        raw=np.loadtxt(folder/'response.csv',delimiter=',',skiprows=1)
        el=np.loadtxt(folder/'elevator.csv',delimiter=',',skiprows=1)
        windows=[(2,4),(8,10),(16,18),(24,26)] if sc=='indiTune' else [(18,30),(28,30)]
        for a,b in windows:
            s=slice(a*500,b*500)
            for i in range(3):
                q=raw[s,i+7]
                win=np.hanning(len(q))
                y=abs(np.fft.rfft((q-q.mean())*win))*2/win.sum()
                k=1+int(np.argmax(y[1:]))
                out.append(dict(id=row['id'],scenario=sc,profile=row['profile'],board='ABC'[i],start=a,end=b,
                        v_min=el[s,i+7].min(),v_max=el[s,i+7].max(),q_std=q.std(),q_pp=np.ptp(q),
                        dominant_hz=k/(b-a),spectral_amp=y[k],theta_pp=np.ptp(raw[s,i+1]),
                        theta_rmse=np.mean((raw[s,i+1]-3)**2)**.5,de_pp=np.ptp(el[s,i+1])))
    write(root/'tables/dwell.csv',out)
    return out
if __name__=='__main__':make(Path(sys.argv[1]))
