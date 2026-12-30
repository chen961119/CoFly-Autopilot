from pathlib import Path
from itertools import product
import csv,sys,numpy as np,subprocess
def run(work,name,p,conditions):
    grid=work/(name+'_inputs.txt')
    with grid.open('w') as file:
        for v in p:
            for c in conditions:print(*v,*c,file=file)
    result=work/(name+'.csv')
    with grid.open('rb') as src,result.open('wb') as dest:
        subprocess.run([str(work/'screen.exe')],stdin=src,stdout=dest,check=True)
    x=np.loadtxt(result,delimiter=',',skiprows=1).reshape(len(p),len(conditions),-1)
    assert np.all(np.isfinite(x))
    y=x[:,:,11:].max(1)
    # Worst endpoint timing, reversal, post-command residual, acceleration tracking and sustained noise.
    time,os,st,iae,rms,rev,tail,ae,dq,peak,rough,hits=y.T
    score=time*4+os*3+st*.45+iae*1.5+rms*.42+rev*.23+tail*.55+ae*.045-dq*.07+rough*.006+hits*.4
    score+=np.maximum(os-.15,0)*15+np.maximum(tail-.5,0)*5+np.maximum(rev-2.5,0)*3+np.maximum(st-.8,0)*10+np.maximum(rough-30,0)*.08
    ii=np.argsort(score)
    with (work/(name+'_ranking.csv')).open('w',newline='') as dest:
        r=csv.writer(dest);r.writerow('K,G,fc,delay,tau,acc,ref,paired,score,t90,OS,settle,iae,qrms,reverse,tail,arms,dqMax,cmd,rough,hits'.split(','))
        r.writerows(np.column_stack((p,score,y))[ii])
    return np.asarray(p,float)[ii]
if __name__=='__main__':
    work=Path(sys.argv[1])
    param=list(product([18,22,25,28,32,36,42,50,60,70,80],[155,190,215,245,275.768,330,400,520,680,900],[0,4,6,8,10,12,16,22,32,50],[10,18,26],[15],[20,40,70],[5,12],[0,1]))
    param=[v for v in param if v[3]==10 or not v[-1]]
    base=[(28,275.768,6,10,15,20,5,0)]
    pu=run(work,'coarse',param,[(11.5,.85,0),(19.4,.85,0)])
    idx=set()
    for paired in [0,1]:
        for delay in [10,18,26]:
            for filt in [20,40,70]:
                for mask in [pu[:,2]==0,pu[:,2]>0]:
                    i=np.flatnonzero(mask&(pu[:,7]==paired)&(pu[:,3]==delay)&(pu[:,5]==filt))
                    idx.update(i[:22])
    fine=[(int(q),g,int(fc),int(d),tau,int(a),int(r),int(b)) for q,g,fc,d,x,a,r,b in pu[sorted(idx)] for tau in (10,15,20,30)]
    fine=list(dict.fromkeys([*base,*fine]))
    pu=run(work,'refine',fine,[(v,g,pwm) for v in [10.,15.,20.] for g in [.72,.85,.98] for pwm in [0,1]])
    print('Screening:',len(param),'refinement:',len(fine))
