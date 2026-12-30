"""Recompute pitch drift, symmetric/antisymmetric rates, clipping and oscillation metrics."""
import csv
import hashlib
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
WORK=ROOT/'runs/tuning_1223'
RESULTS=ROOT/'runs/pitch_inner_comparison'
TRIALS={
    'delay30':{'speed':'dec_seg dec_eq rig_inner rig_p rig_iff pid9 dec_p dec_ff dec_low',
               'near':'flex_inner rig_inner'},
    'delay20hold':{'speed':'dec_seg rig_inner rig_eq pid9','near':'flex_inner rig_inner'},
    'delay10hold':{'speed':'dec_seg'},
    'delay10':{'speed':'dec_seg dec_eq rig_inner pid9'}
}

def folder(mode):
    return WORK if mode=='delay10' else WORK/mode/'tools/teensy_hitl/runs/tuning_1223'

def save(path,rows):
    path.parent.mkdir(exist_ok=True,parents=True)
    with path.open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,list(rows[0]))
        w.writeheader()
        w.writerows(rows)

def cfg(p):
    return dict(x.split('=',1) for x in p.read_text(encoding='utf-8-sig').splitlines()[2:-1])

def compare(root,name,profiles):
    for board in 'ABC':
        source=root/'profiles' if (root/'profiles').is_dir() else profiles
        src=source/name/board/'params.cfg'
        assert src.read_bytes()==(profiles/name/board/'params.cfg').read_bytes()
        base='dec_eq' if name=='rig_eq' else 'dec_seg'
        a=cfg(source/base/board/'params.cfg')
        b=cfg(src)
        delta={k.split(':')[0] for k in a if a[k]!=b[k]}
        if name.startswith('rig_') or name=='flex_inner':
            required=set()
            if name in ('rig_eq','rig_inner','rig_p'):required.add('Kp_pitch_rate')
            if name in ('rig_eq','rig_inner','rig_iff'):
                required.add('Ki_pitch_rate')
                if board=='C':required.add('Kff_pitch_rate')
            assert delta==required,(board,name,delta,required)

def analyze(archive=None, output=RESULTS):
    windows=[]
    runs=[]
    ref={}
    # Use the same native-time projection and 0.05 Hz search grid as flight_evidence.
    u=np.arange(1000)*.002
    design=np.stack((u**0,u-1),axis=1)
    tap=np.sin(np.pi*u)**2
    freq=np.arange(2.,16.001,.05)
    proj=2*np.exp((-2j*np.pi)*(freq[:,None]*u))*tap/tap.sum()
    for mode,scenarios in TRIALS.items():
        root=folder(mode) if archive is None else archive/'records'/mode
        for scenario,items in scenarios.items():
            for name in items.split():
                p=root/scenario/name
                if not (p/'elevator.csv').exists():
                    raise FileNotFoundError(p)
                compare(root,name,(WORK if archive is None else archive)/'profiles')
                with (p/'metrics.csv').open() as f: row=next(csv.DictReader(f))
                z,act,track=[np.loadtxt(p/q,delimiter=',',skiprows=1) for q in ['response.csv','elevator.csv','tracking.csv']]
                assert np.isfinite(z).all() and np.isfinite(act).all()
                assert len(z)==(21000 if scenario=='speed' else 17000)==len(track)*10
                np.testing.assert_allclose(z[:,0],act[:,0],atol=1e-8)
                np.testing.assert_allclose(z[:,0],np.arange(len(z))*.002,atol=1e-8)
                tr=track[:,[0,1,3]]
                assert np.ptp(tr[:,1:],axis=0).max()<1e-7
                np.testing.assert_allclose(ref.setdefault(scenario,tr),tr,atol=1e-7)
                hits=z[:,13]<=0
                held=mode.endswith('hold')
                stride=10 if held else 1
                # The target held by the plant updates at k=0,10,20, ... in the 50 Hz builds.
                first=np.flatnonzero(hits[::stride])*stride
                assert int(hits.sum())==int(row['satE']) and int((z[:,12]<=0).sum())==int(row['satA'])
                key=dict(model=mode,scenario=scenario,profile=name)
                runs.append(dict(**key,vmax=z[:,10].max(),ele_cmd_hits=hits.sum(),cmd_count=len(z),
                    ail_cmd_hits=(z[:,12]<=0).sum(),input_hits=len(first),input_frames=len(hits[::stride]),
                    first_input_s=z[first[0],0] if len(first) else '',first_input_V=z[first[0],10] if len(first) else '',
                    min_ele_us=z[:,13].min(),sha256=hashlib.sha256((p/'response.csv').read_bytes()).hexdigest()))
                # Two-second windows, one-second stride. No pooling of overlapping observations.
                for j in range(0,len(z)-999,500):
                    a=z[j:j+1000]
                    q=a[:,7:10]; theta=a[:,1:4]; v=a[:,10]
                    e=act[j:j+1000,1:4]
                    y=np.c_[q,theta]
                    y-=design@np.linalg.lstsq(design,y,rcond=None)[0]
                    spectrum=proj@y
                    i=np.argmax(np.linalg.norm(spectrum[:,1:3],axis=1))
                    c=spectrum[i]
                    where='ABC'[np.ptp(theta,axis=0).argmax()]
                    windows.append(dict(**key,t0_s=j/500,t1_s=j/500+2,V_mean=v.mean(),V_med=np.median(v),
                        V_min=v.min(),V_max=v.max(),q_diff_sd=((q[:,1]-q[:,2])/2).std(),q_mean_sd=q.mean(1).std(),
                        q_BC_corr=np.corrcoef(q[:,1],q[:,2])[0,1],q_AB_corr=np.corrcoef(q[:,0],q[:,1])[0,1],
                        f_Hz=freq[i],q_A=abs(c[0]),q_B=abs(c[1]),
                        q_C=abs(c[2]),phase_BC_deg=np.angle(c[1]*c[2].conj(),deg=True),
                        theta_B=abs(c[4]),theta_C=abs(c[5]),pp_board=where,theta_pp_max=np.ptp(theta,axis=0).max(),
                        theta_avg_pp=np.ptp(theta.mean(1)),de_pp=np.ptp(e,axis=0).max(),ele_cmd_hits=(a[:,13]<=0).sum(),
                        ele_input_hits=(a[::stride,13]<=0).sum()))
    save(output/'runs.csv',runs)
    save(output/'windows.csv',windows)
    print('Verified',len(runs),'trials and',len(windows),'windows.')
    return runs,windows

if __name__=='__main__':
    analyze()
