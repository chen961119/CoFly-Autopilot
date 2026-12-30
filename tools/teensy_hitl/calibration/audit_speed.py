"""Constant pitch check. Fixed two-second windows; retain tiny spectral peaks as measurements."""
from pathlib import Path
import csv
import sys
import numpy as np


def spectrum(x):
    x=x-x.mean(0)
    idx=int(np.argmax(np.std(x,axis=0)))
    y=x[:,idx]
    p=np.abs(np.fft.rfft(y*np.hanning(len(y))))**2
    freqs=np.fft.rfftfreq(len(x),.002)
    use=(freqs>=2)&(freqs<=100)
    peak=freqs[use][np.argmax(p[use])]
    return idx,float(np.std(y)),float(peak)


def study(root, output=None):
    windows=[]
    held=any(s in root.parts for s in ('delay10hold','delay20hold'))
    for filename in sorted(root.glob('*/*/elevator.csv')):
        d=filename.parent
        if d.parent.name not in ('speed','plateau','speed2','speed3'):continue
        z=np.loadtxt(d/'response.csv',delimiter=',',skiprows=1)
        de=np.loadtxt(filename,delimiter=',',skiprows=1)
        np.testing.assert_allclose(de[:,0],z[:,0],atol=1e-8)
        assert np.isfinite(de).all()
        # For the pitch and roll hold, verify the RC command after decoding.
        track=np.loadtxt(d/'tracking.csv',delimiter=',',skiprows=1)
        if d.parent.name!='plateau':
            assert np.ptp(track[:,3])<1e-6 and np.ptp(track[:,1])<1e-6
        for a in range(0,len(z)-999,1000):
            v=z[a:a+1000]
            q=v[:,7:10]; theta=v[:,1:4]
            actual=de[a:a+1000,1:4]
            which,qs,hz=spectrum(q)
            idx,es,ehz=spectrum(actual)
            common=q.mean(1)
            left_right=(q[:,1]-q[:,2])/2
            center=q[:,0]-.5*(q[:,1]+q[:,2])
            correlation=(float(np.corrcoef(q[:,1],q[:,2])[0,1])
                         if np.min(q[:,1:].std(0))>1e-12 else float('nan'))
            # For the hold builds a new PWM is sampled at ticks 0, 10, 20, ...
            # Keep the 500 Hz controller endpoint tally separate from the pulse tally.
            windows.append(dict(test=d.parent.name,label=d.name,t0=a/500,t1=a/500+2,
                vmean=np.mean(v[:,10]),vmin=min(v[:,10]),vmax=max(v[:,10]),
                pitch_mean=theta.mean(),pitch_std=max(theta.std(0)),pitch_pp=max(np.ptp(theta,0)),
                q_board='ABC'[which],q_std=qs,q_peak=max(abs(q.flatten())),q_hz=hz,
                q_common_std=common.std(),q_left_right_std=left_right.std(),q_center_std=center.std(),
                q_BC_corr=correlation,pitch_avg_pp=np.ptp(theta.mean(1)),
                de_board='ABC'[idx],de_std=es,de_hz=ehz,de_pp=max(np.ptp(actual,0)),
                ail_clip=np.sum(v[:,12]<=0),ele_clip=np.sum(v[:,13]<=0),
                ele_clip_50Hz=np.sum(v[::10,13]<=0) if held else '',
                roll_p_std=max(v[:,4:7].std(0))))
    if not windows: raise ValueError('Missing speed experiments')
    with ((output or root)/'speed_windows.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,list(windows[0]))
        w.writeheader()
        w.writerows(windows)
    return windows

if __name__=='__main__':
    for x in study(Path(sys.argv[1]) if len(sys.argv)>1 else Path(__file__).resolve().parents[1]/'runs/tuning_1223'):
        if x['t1']%6==0:
            print(x['label'],int(x['t1']),*[round(x[k],4) for k in ('vmean','pitch_pp','q_std','q_hz','de_std','de_hz','roll_p_std')])
