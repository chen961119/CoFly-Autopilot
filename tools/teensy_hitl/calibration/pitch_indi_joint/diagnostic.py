"""Window checks for steady portions of the speed and step tests. No feedback from these estimates to the SIL."""
from pathlib import Path
import sys
import numpy as np
from measure import rows,write

def make(root):
    out=[]
    for row in rows(root/'tables/metrics.csv'):
        sc=row['scenario']
        if sc not in ('hold20','lowPair','highStep','longSlow','slow'):continue
        folder=root/'records'/sc/row['profile']
        raw=np.loadtxt(folder/'response.csv',delimiter=',',skiprows=1)
        el=np.loadtxt(folder/'elevator.csv',delimiter=',',skiprows=1)
        ref=np.repeat(np.loadtxt(folder/'tracking.csv',delimiter=',',skiprows=1)[:,3],10)
        windows={'longSlow':[(n,n+2) for n in range(12,48,2)],'slow':[(n,n+2) for n in range(12,18,2)],'lowPair':[(2,4),(8,10),(16,18),(24,26)],
                 'hold20':[(18,30)]+[(n,n+2) for n in range(18,30,2)],
                 'highStep':[(18,20),(22,24),(26,28),(28,30),(30,32)]}[sc]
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
                        theta_rmse=np.mean((raw[s,i+1]-ref[s])**2)**.5,de_pp=np.ptp(el[s,i+1])))
    if out:write(root/'tables/dwell.csv',out)
    return out
if __name__=='__main__':make(Path(sys.argv[1]))
