import numpy as np,sys,subprocess,csv
from itertools import product
from pathlib import Path
root=Path(sys.argv[1])
p=list(product([22,24,26,28,30,32,35],[240,260,275.768,300,330,360,390],[5,6,7,8,9],[10],[15],[20],[1,2,3,4,5,7,10],[0],[10,30,50,70,85,100,120,150,180,215,260,320]))
p=[a for a in p if a[2]/a[1]<.026]
sc=[(v,h,0) for v in [11.5,19.4] for h in [.79,.87,.93]]
with (root/'lead_input.txt').open('w') as h:
    for vals in p:
        for c in sc:print(*vals[:8],*c,vals[-1],file=h)
with (root/'lead_input.txt').open('rb') as src,(root/'lead_sweep.csv').open('wb') as dst:
    subprocess.run([str(root/'lead.exe')],stdin=src,stdout=dst,check=True)
x=np.loadtxt(root/'lead_sweep.csv',delimiter=',',skiprows=1).reshape(len(p),len(sc),-1)
assert np.isfinite(x).all()
y=x[:,:,11:-1].max(1)
time,os,st,iae,rms,rev,tail,ae,dq,peak,rough,hits=y.T
score=time*10+os*4+st*.9+iae*3+rms*.6+rev*.16+tail*.35+ae*.025+rough*.005+hits*.65
score+=np.maximum(os-.13,0)*35+np.maximum(tail-.53,0)*10+np.maximum(rev-2.5,0)*3+np.maximum(st-.65,0)*10
ii=np.argsort(score)
with (root/'lead_ranking.csv').open('w',newline='') as dest:
    r=csv.writer(dest);r.writerow('K,G,fc,delay,tau,acc,ref,paired,cap,score,t90,OS,settle,iae,qrms,reverse,tail,arms,dqMax,cmd,rough,hits'.split(','))
    r.writerows(np.column_stack((p,score,y))[ii])
print('Reference sweep:',len(p))
