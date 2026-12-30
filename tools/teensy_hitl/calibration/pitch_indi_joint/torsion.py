"""Modal content of three-node SIL. The common channel is an arithmetic mean, not an inertia-weighted rate."""
from measure import *
from profiles import EXPERIMENTS
from graphs import Page
from plot import S
def evaluate(root):
    records=[]
    data={}
    for r in rows(root/'tables/conditions.csv'):
        tag,sc=r['profile'],r['scenario']
        if not (sc in ['slow','hold20','longSlow','hard','soft'] or sc=='band' and tag in ['prev','noLP','lp12','jns','jnh','m0']):continue
        d=root/'records'/sc/tag
        a=load(d)
        if tag=='gj70':
            for fn in ['tracking.csv','response.csv','elevator.csv','aileron.csv','segments.csv','indi.csv','schedule.csv']:
                assert (d/fn).read_bytes()==(root/'records/slow/p36'/fn).read_bytes(),fn
        data[sc,tag]=a
        h,k={'band':(5,7),'soft':(16,18),'hard':(16,18),'slow':(16,18),'hold20':(18,30),'longSlow':(46,48)}[sc]
        v=sl(h,k);q=a['q'][v]
        q=q-q.mean(0);N=len(q)
        common=q.mean(1);diff=q[:,0]-.5*(q[:,1]+q[:,2])
        span=q[:,1]-q[:,2]
        # Exact orthogonal decomposition of sum of squares on the three sensor axes.
        powers=np.array([3*common.var(),2/3*diff.var(),.5*span.var()])
        np.testing.assert_allclose(powers.sum(),np.sum(q.var(0)))
        F=np.fft.rfftfreq(N,d=.002);window=np.hanning(N)
        fp=np.fft.rfft(diff*window);i=np.argmax(abs(fp[1:]))+1
        spec=np.fft.rfft(q*window[:,None],axis=0)[i]
        phase=np.angle(spec[1:]/spec[0],deg=True)
        theta=a['theta'][v];alpha=theta[:,0]-.5*(theta[:,1]+theta[:,2])
        records.append(dict(id=r['id'],scenario=sc,profile=tag,GJ=r['GJ'],Kq=r['Kq'] if tag!='pid' else '',cap=r['slope'] if tag!='pid' else '',start=h,end=k,df=F[1],
            freq=F[i],A=q[:,0].std(),B=q[:,1].std(),C=q[:,2].std(),BA=phase[0],CA=phase[1],
            common_pct=powers[0]/powers.sum()*100,mid_pct=powers[1]/powers.sum()*100,side_pct=powers[2]/powers.sum()*100,
            diff_rms=diff.std(),relative_angle_pp=np.ptp(alpha),max_de_pp=np.ptp(a['de'][v],axis=0).max(),
            vmin=a['speed'][v].min(),vmax=a['speed'][v].max(),min_us=a['margin'][:,1].min()))
    write(root/'tables/torsion.csv',records)
    for sc,taglist,label in [('slow',['gj35','gj70','gj140'],'匹配 36'),('slow',['j28s','p28','j28h'],'匹配 28'),('band',['jns','noLP','jnh'],'原结构直接关低通')]:
        if any((sc,tag) not in data for tag in taglist):continue
        end=18 if sc=='slow' else 7
        fig=Page('主翼扭转刚度对照　/　'+label,'三机俯仰角速度 q (°/s)。左列为全程，右列放大最后 0.5 s。各子图纵轴不同，数值取最后 2 s。',['中机 A','侧机 B','侧机 C'],3,'频率取 A − (B+C)/2 的主峰，频率分辨率 0.5 Hz。每行只改变 GJ，物理舵机均为 10 ms 延迟和 15 ms 惯性。')
        fig.pen.rectangle((1110*S,110*S,1380*S,151*S),fill='#edf4f7')
        for j,tag in enumerate(taglist):
            a=data[sc,tag]
            rec=next(x for x in records if x['profile']==tag and x['scenario']==sc)
            for col,dt in enumerate([end,.5]):
                v=sl(end-dt,end)
                title=(f"GJ = {rec['GJ']} N·m²　/　A 机 σq = {rec['A']:.3f} °/s" if not col else f"相对俯仰主峰 {rec['freq']:g} Hz　/　相对角峰峰值 {rec['relative_angle_pp']:.3f}°")
                fig.sub(col,j,a['t'][v],list(a['q'][v].T),title)
        fig.save(root/'overview'/('torsion_'+taglist[1]+'.png'))
    if ('soft','pid') in data and ('hard','pid') in data:
        fig=Page('同一俯仰指令下，改变主翼扭转刚度','三机柔性 SIL，A 机俯仰角速度 (°/s)。6 s 抬头，10 s 回落。每列一种刚度，每行一种控制器，各图纵轴独立。',[],4,'三机均按 500 Hz 记录。前馈限值为 85 °/s（匹配 28）、100 °/s（匹配 36）。另见 66 号前馈相同的 Kq 对照。')
        fig.pen.rectangle((31*S,104*S,1385*S,154*S),fill='#edf4f7')
        for i,gj in enumerate([35,70,140]):
            fig.text(238+i*460,129,f'GJ = {gj} N·m²',21,'#193549',True,'mm')
        for ii,(label,pairs) in enumerate([('固定 PID',[('soft','pid'),('slow','pid'),('hard','pid')]),('原 INDI',[('soft','prev'),('slow','prev'),('hard','prev')]),('匹配 28',[('slow',b) for b in ('j28s','p28','j28h')]),('匹配 36',[('slow',b) for b in ('gj35','gj70','gj140')])]):
            for jj,key in enumerate(pairs):
                a=data[key]
                v=a['q'][:,0]
                fig.sub(jj,ii,a['t'],[v],f"{label}　/　末 2 s σ = {v[-1000:].std():.3f}",ncol=3)
        fig.save(root/'overview/stiffness.png')
    return records
if __name__=='__main__':evaluate(Path(sys.argv[1]))
