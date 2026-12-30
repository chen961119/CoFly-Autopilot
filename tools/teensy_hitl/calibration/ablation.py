"""One-at-a-time checks with matched starts, plus an initial-state sensitivity check."""
from calibrate import CHECK, OTHER
from flight_logs import OUT
from response import segment, kernel, alpha_map
from plant import DEFAULT
from validate import table, rms
import numpy as np

def compare():
    p=np.loadtxt(OUT/"fitted.txt")
    variants={"original": DEFAULT, "mass_only": np.r_[p[:2],DEFAULT[2:]],
              "aero_only": np.r_[DEFAULT[:2],p[2:]], "candidate":p}
    results=[]
    for record,windows in (("F20",[CHECK]), ("F12", OTHER)):
        for key,trial in variants.items():
            errors=[]
            for w in windows:
                t,v,init,u,obs=segment(*w)
                _,d,K,_=kernel(trial,v)
                pred=init[:,1]*(d[0]-1)+np.einsum("nij,ij->n",u,K)
                same=pred+d[1]*(init@alpha_map(DEFAULT,v))
                fitted=pred+d[1]*(init@alpha_map(trial,v))
                errors.append(np.stack([obs-fitted,obs-same],axis=1)[::10])
            e=np.vstack(errors)
            results.append(dict(test=record,profile=key,n=len(e),model_alpha_rmse=rms(e[:,0]),
                                shared_alpha_rmse=rms(e[:,1])))
    table("ablation",results)

if __name__=="__main__":
    compare()
