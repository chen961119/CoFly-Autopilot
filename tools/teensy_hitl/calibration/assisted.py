"""Additional fixed-grid assisted-flight check, no refitting."""
from validate import table, rms, OUT, DEFAULT, np, segment, alpha_map, short_runs
from response import dataset


def blocks():
    a=dataset('F20')
    t=a['time']
    for t0 in range(486,702,4):
        m=(t>=t0-.2)&(t<t0+4.2)
        v=a['airspeed'][m,0]
        # The whole block and Hann shoulders must be in stabilized mode.
        if (np.min(v)>=8 and np.max(v)<=22 and np.ptp(v)<=6 and
            np.all(a['currentFlightMode'][m]==1) and np.max(a['gap'][m])<=.045):
            yield ('F20',t0,t0+4)


def check():
    rows=[]
    candidate=np.loadtxt(OUT/'fitted.txt')
    for seg in blocks():
        t,v,x,u,y=segment(*seg)
        ids=np.arange(0,len(t),10)
        row=dict(from_s=seg[1],to_s=seg[2],v=v,n=len(ids),persistence=rms(y[ids]))
        for key,p in [('original',DEFAULT),('candidate',candidate)]:
            initial=np.c_[x[:,1],x@alpha_map(p,v)]
            r=short_runs(p,v,initial[ids],u[ids])[:,-1]
            row[key]=rms(r-y[ids])
        rows.append(row)
        print(row['from_s'],row['n'],row['original'],row['candidate'],flush=True)
    table('assisted',rows)
    print('pooled',sum(r['n'] for r in rows),*[np.sqrt(np.average([r[k]**2 for r in rows],weights=[r['n'] for r in rows])) for k in ('persistence','original','candidate')])

if __name__=="__main__":
    check()
