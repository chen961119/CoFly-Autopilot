"""Re-trim and run the untouched production time integrator on independent windows."""
import os
os.environ["OPENBLAS_NUM_THREADS"]="1"
import json
import csv
import numpy as np
from calibrate import TRAIN,CHECK,OTHER,SWITCHES,speed_at
from response import segment,decay,mode,alpha_map,evaluate,foil,dataset
from flight_logs import OUT
from plant import plant,DEFAULT,short_runs


def table(name, rows):
    with (OUT/(name+".csv")).open("w",newline="") as f:
        w=csv.DictWriter(f,list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def rms(x):
    return np.sqrt(np.mean(x*x))


def main():
    par=np.loadtxt(OUT/"fitted.txt")
    trial={"original":DEFAULT,"candidate":par}
    trim=[]
    for key,p in trial.items():
        info,_,_,y=plant(p,linear=False,command=np.zeros((1000,12)))
        drift=np.max(abs(y-y[0]))
        assert drift<1e-6 and info[2]<1e-7 and abs(info[4]-.7625)<1e-10
        trim.append(dict(profile=key,mass_kg=info[4],cg_aft_mm=info[5]*1000,
                         Ixx=info[6],Iyy=info[7],Izz=info[8],tail_CLa=foil[1,3]*p[4],
                         tail_CLde=foil[1,4]*p[5],tail_Cmde=foil[1,5]*p[5],
                         trim_deg=np.degrees(info[0]),thrust_N=info[1],
                         theta_deg=np.degrees(info[3]),residual=info[2],drift=drift))
    table("trim",trim)
    meta=dict(name="flexible-3-Bailuyuan-pitch-trial",scope="offline only; re-trim before replay",
              version=1,base_case_sha256="c58b78a0351bb6a69bcaee0363feadf80f62339a7e1643037367502240e04b78",
              tail_lumped_mass_delta_kg=par[0],central_pitch_yaw_inertia_add_kgm2=par[1],
              wing_cla_scale=par[2],aileron_scale=par[3],tail_cla_scale=par[4],
              elevator_force_moment_scale=par[5],trim_10mps=trim[1])
    (OUT/"candidate.json").write_text(json.dumps(meta,indent=2),encoding="utf8")
    modal=[]
    for j,t in enumerate(SWITCHES):
        v=speed_at(t)
        fits=np.stack([decay(t,b) for b in (.048,.065,.08,.10)])
        row=dict(start_s=t,V_mps=v,n=fits[1,3],Hz=fits[1,1],decay_per_s=fits[1,2],
                 Hz_min=fits[:,1].min(),Hz_max=fits[:,1].max(),
                 decay_min=fits[:,2].min(),decay_max=fits[:,2].max())
        for key,p in trial.items():
            info,A,B,_=plant(p,speed=v)
            row[key+"_Hz"],row[key+"_decay"]=mode(A)
        modal.append(row)
    table("modes",modal)
    details=[];validation=[]
    for label,seg in zip(("train20","hold20","hold12a","hold12b","hold12c"),[TRAIN,CHECK,*OTHER]):
        sample=segment(*seg)
        t,sp,init,control,obs=sample
        ids=np.arange(0,len(t),10)
        observed=obs[ids]
        row=dict(window=label,from_s=seg[1],to_s=seg[2],V_mps=sp,
                 n=len(ids),persistence_rmse=rms(observed))
        predicted={}
        for key,p in trial.items():
            z0=np.c_[init[:,1],init@alpha_map(p,sp)]
            y=short_runs(p,sp,z0[ids],control[ids])[:,-1]
            predicted[key]=y
            row[key+"_rmse"]=rms(y-observed)
            row[key+"_mae"]=np.mean(abs(y-observed))
            row[key+"_corr"]=np.corrcoef(y,observed)[0,1]
            row[key+"_lin_check"]=rms(y-evaluate(p,sample)[0][ids])
        row["reduction_pct"]=100*(1-row["candidate_rmse"]/row["original_rmse"])
        validation.append(row)
        for i,k in enumerate(ids):
            details.append(dict(window=label,start_s=t[k],measured=observed[i],
                                original=predicted["original"][i],candidate=predicted["candidate"][i]))
        print(label,row["n"],row["original_rmse"],row["candidate_rmse"],flush=True)
    table("windows",details)
    table("validation",validation)
    sub=[r for r in details if r["window"].startswith("hold12")]
    print("F12 pooled",len(sub),*[rms(np.array([r[k]-r["measured"] for r in sub])) for k in ("original","candidate")])

if __name__=="__main__":
    main()
