"""Compare matched low/high command windows and measure relative pitch throughout the record."""
from measure import *
def assess(root):
    out=[];wins=[];commands=[]
    for m in rows(root/'tables/metrics.csv'):
        sc=m['scenario'];tag=m['profile'];p=root/'records'/sc/tag
        y=load(p);t=y['t'];dt=.002;q=y['q'];freq=500
        relative=q[:,0]-.5*(q[:,1]+q[:,2])
        rID={key:m[key] for key in ('id','scenario','profile','Kacc')}
        T=CASES[sc][1];osc=[];rates=[]
        for s in range(0,len(t)-499,125):
            slc=slice(s,s+500);dq=relative[slc];vel=y['speed'][slc]
            sp=np.abs(np.fft.rfft((dq-dq.mean())*np.hanning(500)))
            mode=int(np.argmax(sp[1:])+1)
            osc.append(dq.std())
            wins.append(dict(**rID,t0=s/500,t1=s/500+1,rel_q_std=dq.std(),dominant_hz=mode,
                Vmin=vel.min(),Vmax=vel.max(),max_q_std=q[slc].std(0).max(),theta_pp=np.ptp(y['theta'][slc],axis=0).max(),
                de_pp=np.ptp(y['de'][slc],axis=0).max(),rate_hits=int(y['rateHit'][slc].sum())))
        holds={'lowPair':[(2,4),(5,7),(8,10),(16,18),(19,21),(22,24),(24,26)],'slow':[(3,6),(7,10),(12,15),(15,18)],
               'hold20':[(18,30)],'highStep':[(18,20),(22,24),(26,28),(30,32)],'challenge':[(3,5),(6,8),(12,14),(16,18)],'longSlow':[(12,48)]}
        if sc in ['soft','hard']:holds[sc]=holds['slow']
        for start,end in holds.get(sc,[]):
            l=sl(start,end);v=y['speed'][l]
            rates.append(dict(**rID,start=start,end=end,Vmin=v.min(),Vmax=v.max(),std_rel=relative[l].std(),
                std_q=q[l].std(0).max(),de_pp=np.ptp(y['de'][l],axis=0).max(),theta_pp=np.ptp(y['theta'][l],axis=0).max()))
        commands.extend(rates)
        hits=np.flatnonzero(y['rateHit'].any(1));idx=np.argmax(osc)
        step=[r for r in rows(root/'tables/steps.csv') if r['id']==m['id']]
        def stat(st,key):
            arr=[r[key] for r in step if float(r['start'])==st]
            return max(map(float,arr)) if arr and all(arr) else ''
        out.append(dict(**rID,max_relative_std=max(osc),win_start=idx*.25,main_freq=wins[-len(osc)+idx]['dominant_hz'],
              max_hold_q=max((v['std_q'] for v in rates),default=''),max_hold_de_pp=max((v['de_pp'] for v in rates),default=''),
              hit_cycles=len(hits),first_hit=t[hits[0]] if len(hits) else '',last_hit=t[hits[-1]] if len(hits) else '',
              low90=stat(4,'t90_ms'),hi90=stat(18,'t90_ms'),lowOS=stat(4,'overshoot'),hiOS=stat(18,'overshoot'),
              lowsettle=stat(4,'settle5_ms'),hisettle=stat(18,'settle5_ms'),minE=m['minE']))
    for fn,values in [('diagnosis',out),('sliding',wins),('level',commands)]:
        if values:write(root/'tables'/(fn+'.csv'),values)
    return out
if __name__=='__main__':assess(Path(sys.argv[1]))
