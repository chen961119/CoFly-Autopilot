"""Summarize 50 Hz tracking and 500 Hz opposing/final motion for paired SIL runs."""
import csv
from pathlib import Path
import sys
import numpy as np

def summarize(root, output=None):
    results=[]
    for file in sorted(root.glob('*/*/metrics.csv')):
        d=file.parent
        with file.open(newline='') as f:
            row=next(csv.DictReader(f))
        row['scenario']=d.parent.name
        t,ref,phi,theta_ref=np.loadtxt(d/'tracking.csv',delimiter=',',skiprows=1).T
        z=np.loadtxt(d/'response.csv',delimiter=',',skiprows=1)
        assert np.isfinite(z).all() and len(z)==10*len(t)
        np.testing.assert_allclose(np.sqrt(np.mean((phi-ref)**2)),float(row['rollRmse']),atol=1e-8)
        np.testing.assert_allclose(np.sqrt(np.mean((z[::10,1:4][t>=1]-theta_ref[t>=1,None])**2)),
                                   float(row['pitchRmse']),atol=1e-8)
        for k,key in [(12,'satA'),(13,'satE'),(14,'satR')]:
            assert np.sum(z[:,k]<=0)==int(row[key])
        # Read the actual RC plateau after each scheduled event.
        events={'train':[1,4,7],'roll_step':[1,4,7],'extended':[1,6,9,14],'challenge':[2,5,8]}
        def t90(time):
            i=np.searchsorted(t,time)
            target=ref[i+75]
            if abs(target-phi[i-1])<1.e-6:return float('nan')
            ix=np.flatnonzero((phi[i:i+150]-phi[i-1])/(target-phi[i-1])>=.9)
            return round(t[i+ix[0]]-time,3) if len(ix) else float('nan')
        row['T90_s']='/'.join(map(str,map(t90,events.get(row['scenario'],[]))))
        row['V_final']=np.mean(z[-500:,10])
        row['opposing_pitch_std']=np.std((z[-1000:,8]-z[-1000:,9])*.5)
        row['pitch_pair_max_deg']=np.max(abs(z[:,2]-z[:,3]))
        row['pitch_tail_std_deg']=np.max(np.std(z[-1000:,1:4],axis=0))
        row['pitch_rate_std_worst_1s']=max(np.max(np.std(q,axis=0)) for q in np.split(z[:,7:10],len(z)//500))
        results.append(row)
    if not results:raise ValueError('No completed trials found')
    with ((output or root)/'summary.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(results[0]))
        w.writeheader()
        w.writerows(results)
    print('Audited',len(results),'closed-loop simulations.')
if __name__=='__main__':
    summarize(Path(sys.argv[1]) if len(sys.argv)>1 else Path(__file__).resolve().parents[1]/'runs/tuning_1223')
