"""Recheck the 2026-11-20 flexible flight. Angles are converted to degrees; no smoothing of the measured series."""
from pathlib import Path
import sys
import json,hashlib
import numpy as np
from plot import Chart, WIDTH, S, INK, MUTED, COLORS
from PIL import Image, ImageDraw
from analyse import write

def extract(root,source):
    meta=json.loads((root/'flight/sources.json').read_text(encoding='utf8'))
    for k in ['F20A','F20B','F20C']:
        f=source/Path(meta[k]['file'])
        buf=f.read_bytes()
        assert hashlib.sha256(buf).hexdigest()==meta[k]['sha256']
        keys=['current_time','airspeed','throttleControlOutput.filteredAirspeed','ActuatorOutput[3]','currentFlightMode','targets.throttle','acc[2]','att[0]','att[1]','ang_vel[1]','throttleControlOutput.speedControlActive']
        h=buf.split(b'\n',1)[0].decode('utf-8-sig').strip().split(',')
        m=np.fromstring(buf.split(b'\n',1)[1].decode('ascii').replace('\n',',').strip().strip(','),sep=',').reshape(-1,len(h))
        v=np.column_stack([m[:,h.index(x)] for x in keys])
        v[:,0]*=1e-6
        assert np.isfinite(v).all() and (np.diff(v[:,0])>0).all()
        np.savetxt(root/'flight'/(k+'.csv'),v,delimiter=',',header=','.join(['time_s']+keys[1:]),comments='',fmt='%.9g')

def draw(root):
    f=root/'flight/F20A.csv'
    t,v,u,pw,mo,th,az,phi,theta,q,active=np.loadtxt(f,skiprows=1,delimiter=',').T
    phi=np.degrees(phi);theta=np.degrees(theta)
    rows=[]
    for a in range(486,705):
        i=(t>=a)&(t<a+1)
        nz=(v[i]>0).mean()
        r,sr=phi[i].mean(),phi[i].std()
        p,sp=theta[i].mean(),theta[i].std()
        acc=az[i].mean()
        slope=np.polyfit(t[i]-a,v[i],1)[0]
        attitude=i.sum()>=40 and nz>=.9 and abs(r)<=10 and sr<=3 and -5<=p<=10 and sp<=2 and abs(acc-9.81)<=1.5
        ok=attitude and abs(slope)<=1.5
        rows.append(dict(t0=a,t1=a+1,samples=i.sum(),nonzero_fraction=nz,roll_deg=r,roll_std=sr,pitch_deg=p,pitch_std=sp,
                       mean_az=acc,airspeed_slope=slope,median_V=np.median(v[i]),median_filtered=np.median(u[i]),attitude=int(attitude),selected=int(ok)))
    write(root/'flight/segments.csv',rows)
    selected=[x for x in rows if x['selected']]
    speed=np.array([x['median_V'] for x in selected])
    times=np.array([x['t0']+.5 for x in selected])
    w=(t>=486)&(t<705)
    pos=w&(v>0)
    i=v[w].argmax()
    a,b=max(np.flatnonzero(np.diff(np.r_[False,w&(v>16),False].astype(int))).reshape(-1,2),key=lambda k:t[k[1]-1]-t[k[0]])
    m=dict(raw_samples=int(w.sum()),zero_count=int((w&(v==0)).sum()),raw_min=v[w].min(),raw_max=v[w].max(),
         first_min_s=t[w][v[w].argmin()],positive_min=v[pos].min(),positive_min_s=t[pos][v[pos].argmin()],peak_time_s=t[w][i],
         peak_1s_mean=v[abs(t-t[w][i])<=.5].mean(),filtered_peak=u[w].max(),raw_median=np.median(v[w]),over16_count=int(sum(w&(v>16))),
         over16_longest_s=t[b-1]-t[a],over16_from=t[a],over16_through=t[b-1],selected_count=len(selected),
         selected_median=np.median(speed),selected_quantiles=np.percentile(speed,[25,75]).tolist(),median_filtered=np.median([r['median_filtered'] for r in selected]),
         between12and18=int(sum((speed>=12)&(speed<18))),attitude_only_median=np.median([x['median_V'] for x in rows if x['attitude']]),
         within10to20=int(sum((speed>=10)&(speed<=20))))
    for board in 'BC':
        bdata=np.loadtxt(root/'flight'/f'F20{board}.csv',skiprows=1,delimiter=',')
        assert not bdata[:,1:3].any()
    (root/'flight/summary.json').write_text(json.dumps(m,indent=2),encoding='utf8')
    print('Selected seconds',len(speed),np.median(speed),'m/s',m['within10to20'],'within limits')
    p=Chart.__new__(Chart)
    p.height=921
    p.image=Image.new('RGB',(S*WIDTH,S*p.height),'white')
    p.pen=ImageDraw.Draw(p.image)
    p.text(35,36,'11 月 20 日柔性 1    /    A 机空速记录',29,INK,True)
    p.text(WIDTH-35,36,'白鹿原    ·    datalog030.csv',20,INK,True,'rm')
    p.text(35,82,'蓝色为原始空速，橙点为近似平飞片段的 1 秒中位数，浅绿色带为本次 SIL 的 10–20 m/s 范围。',19,MUTED)
    def trace(top,x0,x1,xtick,title,highlight):
        p.text(40,top-36,title,20,INK,True)
        left,right,bot=90,1370,top+188
        X=lambda tt:left+(right-left)*(tt-x0)/(x1-x0)
        Y=lambda vv:bot-188*vv/24
        p.pen.rectangle((S*left,S*Y(20),S*right,S*Y(10)),fill='#e9f4ec')
        for z in [0,5,10,15,20]:
            p.line(left,Y(z),right,Y(z),'#cedee6')
            p.text(left-12,Y(z),str(z),15,MUTED,False,'rm')
        for z in xtick:
            p.line(X(z),top,X(z),bot,'#d3dfe5')
            p.text(X(z),bot+22,str(z),15,MUTED,False,'mm')
        k=(t>=x0)&(t<=x1)
        pts=list(zip(np.rint(S*X(t[k])).astype(int).tolist(),np.rint(S*Y(v[k])).astype(int).tolist()))
        p.pen.line(pts,fill=COLORS[0],width=3)
        if not highlight:
            for z in [486,705]:p.line(X(z),top,X(z),bot,'#157468',2)
        else:
            for tt,vv in zip(times,speed):
                x=X(tt)*S;y=Y(vv)*S
                p.pen.ellipse((x-4*S,y-4*S,x+4*S,y+4*S),fill=COLORS[1],outline='white',width=2)
            px=X(t[w][i]);py=Y(v[w][i])
            p.line(px,py,px+44,py-12,INK,1.2)
            p.text(px+49,py-12,'22.19 m/s',16,INK,True)
    trace(155,0,1080,range(0,1081,90),'完整记录  (m/s)    ·    两条竖线间为校正模型时使用的 486–705 s',False)
    trace(444,486,705,[486,510,535,560,585,610,635,660,685,705],'飞行段放大  (m/s)    ·    保留所有零值，横坐标为记录时钟 (s)',True)
    p.text(40,705,'近似平飞空速分布    /    每段 1 秒',20,INK,True)
    hist,edges=np.histogram(speed,bins=np.arange(8,23,2))
    for i,n in enumerate(hist):
        x=92+108*i;y=844
        if n:p.pen.rectangle((x*S,(y-9*n)*S,(x+68)*S,y*S),fill=COLORS[1] if n==hist.max() else COLORS[0])
        p.text(x+34,y-9*n-16,str(n),16,INK,True,'mm')
        p.text(x+34,y+20,f'{edges[i]}–{edges[i+1]}',15,MUTED,False,'mm')
    p.text(887,747,'筛选段中位数    15.43 m/s',23,INK,True)
    p.text(887,791,'32 段中有 20 段在 12–18 m/s。',18,MUTED)
    p.text(887,827,'记录中 23.1% 的空速为零。',18,MUTED)
    p.text(887,863,'缺少高度或升降率，平飞为近似判断。',18,MUTED)
    p.save(root/'flight/airspeed.png')
if __name__=='__main__':
    root=Path(sys.argv[1])
    if len(sys.argv)>2:extract(root,Path(sys.argv[2]))
    draw(root)
