"""Read only the six November flexible-flight CSVs and parameter files.
Use native per-board times. Amplitudes are one-sided harmonic peak amplitudes.
A reported Hz is a grid maximizer, not a precision or a stability estimate.
"""
import numpy as np
from pathlib import Path
import csv
import hashlib
import json
import argparse
FIELDS=('current_time','currentFlightMode','activePitchController','ang_vel[1]','att[1]','targets.pitch','airspeed','ActuatorOutput[2]','pitchPidControlOutput.rateTarget','pitchPidControlOutput.pidOutput','ang_vel_filtered[1]')
BOUNDS={'F12':(170,214),'F20':(486,705)}
FREQ=np.arange(2.,16.001,.05)


import zlib

FLIGHTS={'F12':('20261112张子扬白鹿原第一次飞行试验','刚性连接柔性机翼'),
         'F20':('20261120张子扬白鹿原','柔性1')}

def load_day(base,key,checks):
    fleet=[]
    for board in 'ABC':
        folder=base.joinpath(*FLIGHTS[key],board)
        path,=[p for p in folder.glob('*.csv') if p.stem.lower()!='theta']
        cfg=folder/'params.cfg'
        lines=cfg.read_text(encoding='utf-8-sig').splitlines()
        assert zlib.crc32(('\n'.join(lines[:-1])+'\n').encode())==int(lines[-1].split('=')[1],16)
        values={s.split(':')[0]:float(s.split('=')[1]) for s in lines[2:-1]}
        gains=[values[k+'_pitch_rate'] for k in ('Kp','Ki','Kd','Kff')]
        assert gains==[.31512678,.2864789,0,.5729578]
        with path.open(encoding='utf-8-sig') as f:
            keys=f.readline().strip().split(',')
            raw=np.loadtxt(f,delimiter=',',usecols=[keys.index(k) for k in FIELDS])
        d=dict(zip(FIELDS,raw.T))
        t=d['current_time']*1e-6
        assert np.all(np.diff(t)>0)
        lo,hi=BOUNDS[key]
        good=(t>=lo)&(t<hi)
        checks[key+board]=dict(csv=str(path.relative_to(base)),csv_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
            cfg_sha256=hashlib.sha256(cfg.read_bytes()).hexdigest(),kp_ki_kd_kff=gains,
            angle_kp=values['Kp_pitch_angle'],sample_median_ms=np.median(np.diff(t[good]))*1e3)
        d['limits']=[values['pwm_servo3_min_us'],values['pwm_servo3_max_us']]
        fleet.append(d)
    return fleet

def lag_ms(fleet,start,end):
    # Estimate clock plus transport lag from the common pitch target only.
    # This sensitivity check does not maximize the q phase separation.
    a=fleet[0];t=a['current_time']*1.e-6
    m=(t>=start)&(t<end)
    delays=np.arange(-60,61)
    ans=[]
    for b in fleet[1:]:
        cost=[np.std(np.interp(t[m]+dt*.001,b['current_time']*1e-6,b['targets.pitch'])-a['targets.pitch'][m]) for dt in delays]
        ans.append(int(delays[np.argmin(cost)]))
    return ans

def window(d,t0):
    t=d['current_time']*1e-6
    a,b=np.searchsorted(t,[t0,t0+2])
    if b-a<80 or np.max(np.diff(t[a-1:b+1]))>.045: return
    u=t[a:b]-t0
    z={k:d[k][a:b] for k in FIELDS}
    if np.any(z['activePitchController']!=0):return
    states=np.unique(z['currentFlightMode'])
    if len(states)!=1:return
    op=np.sin(np.pi*u)**2
    X=np.stack((u**0,u-1),axis=1)
    signals=np.stack([np.rad2deg(z['ang_vel[1]']),np.rad2deg(z['att[1]']),z['ActuatorOutput[2]'],np.rad2deg(z['targets.pitch'])],axis=1)
    signals-=X@np.linalg.lstsq(X,signals,rcond=None)[0]
    L=2*np.exp((-2j*np.pi)*(FREQ[:,None]*u))@(signals*op[:,None])/op.sum()
    return states[0],z['airspeed'],signals.std(axis=0),L


def examine(key,fleet,t0,lag):
    data=[window(d,t0) for d in fleet]
    if any(x is None for x in data):return
    modes=[x[0] for x in data]
    if len(set(modes))!=1:return
    v=data[0][1]
    if v.min()<8 or v.max()>22 or np.ptp(v)>6:return
    st=np.stack([x[2] for x in data])
    amps=np.stack([x[3] for x in data])
    j=np.argmax(np.linalg.norm(amps[1:,:,0],axis=0))
    q,th,de,ref=amps[:,j].T
    fr=FREQ[np.argmax(abs(amps[:,:,0]),axis=1)]
    phase=np.angle(q[1]*q[2].conj(),deg=True)
    shifted=(phase+360*FREQ[j]*(lag[0]-lag[1])*.001+180)%360-180
    band=(FREQ>5.99)&(FREQ<8.51)
    band_peak=np.max(abs(amps[:,band,0]),axis=1)
    hits=[]
    for d in fleet:
        t=d['current_time']*1e-6
        values=d['ActuatorOutput[2]'][(t>=t0)&(t<t0+2)]
        hits.append(int(np.isin(values,d['limits']).sum()))
    return dict(day=key,start_s=t0,mode=int(modes[0]),v=np.median(v),vmin=min(v),vmax=max(v),Hz=FREQ[j],
                Hz_B=fr[1],Hz_C=fr[2],phase_BC=phase,phase_lag_test=shifted,
                qA=abs(q[0]),qB=abs(q[1]),qC=abs(q[2]),opp=abs(q[1]-q[2])/2,common=abs(q[1]+q[2])/2,
                thetaB=abs(th[1]),thetaC=abs(th[2]),deB=abs(de[1]),deC=abs(de[2]),refA=abs(ref[0]),
                sdB=st[1,0],sdC=st[2,0],qBandPeakB=band_peak[1],qBandPeakC=band_peak[2],
                loggedHitsB=hits[1],loggedHitsC=hits[2],opposed=int(5.99<=FREQ[j]<=8.51 and min(abs(q[1]),abs(q[2]))>=30 and abs(phase)>=120))

def export(filename,rows):
    with filename.open('w',encoding='utf8',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

def main():
    runs=Path(__file__).resolve().parents[2]/'runs'
    parser=argparse.ArgumentParser()
    parser.add_argument('--source',type=Path,default=runs/'Bailuyuan_202611/flights')
    parser.add_argument('--out',type=Path,default=runs/'pitch_inner_comparison/flight')
    args=parser.parse_args()
    args.out.mkdir(exist_ok=True,parents=True)
    rows=[];selected=[];checks={}
    for key,(start,end) in BOUNDS.items():
        fleet=load_day(args.source,key,checks)
        lag=lag_ms(fleet,start,end)
        checks[key+'_target_lag_BC_ms']=lag
        for i in range(start,end-1):
            x=examine(key,fleet,i,lag)
            if x:rows.append(x)
        for i in ([191] if key=='F12' else [490,532.4,535,567.1,570]):
            selected.append(examine(key,fleet,i,lag))
        for mode in (0,1):
            group=[x for x in rows if x['day']==key and x['mode']==mode]
            print(key,mode,'n=',len(group),'flagged=',sum(x['opposed'] for x in group))
    export(args.out/'windows.csv',rows)
    export(args.out/'examples.csv',selected)
    (args.out/'input_checks.json').write_text(json.dumps(checks,ensure_ascii=False,indent=2),encoding='utf8')

if __name__=='__main__':
    main()
