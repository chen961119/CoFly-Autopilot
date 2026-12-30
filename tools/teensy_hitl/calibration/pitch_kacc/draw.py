"""Full-scale plots plus per-step enlargements and a separate close-up of the flexible mode."""
from graphs import Page
from measure import *
from plot import axes,S
def gain(t):return f'{int(t[1:])/100:.2f}'
def serve(root):
    study=json.loads((root/'study.json').read_text(encoding='utf8'))
    opt=study['choice']
    out=root/'overview';out.mkdir(exist_ok=True,parents=True)
    groups={}
    for sc,t in study['cases']:
        if (root/'records'/sc/t/'air_3.bin').exists():
            groups.setdefault(sc,[]).append(t)
    for sc,available in groups.items():
        tags=[t for t in dict.fromkeys(['a70',opt,'a75','a80','a85','a65','a60']) if t in available][:4]
        if len(tags)<2:continue
        items=[load(root/'records'/sc/t) for t in tags]
        y=items[0];t=y['t'];T=len(t)/500
        names=['Kα = '+gain(tag)+('　基准' if tag=='a70' else '') for tag in tags]
        fig=Page(CASES[sc][0]+'　/　全程对照',f'三机闭环，时长 {T:g} s。各列为 A、B、C 机，同一行采用相同纵轴。除角加速度修正系数外各项保持一致。',names,5)
        for j,(key,unit) in enumerate([('theta','俯仰角 (°)'),('q','俯仰角速度 (°/s)'),('a','角加速度反馈 (°/s²)'),('de','升降舵 (°)'),('speed','空速 (m/s)')]):
            ref=y['target'] if key=='theta' else None
            series=[r[key] for r in items]
            pool=series+([ref] if ref is not None else [])
            lim=axes(min(s.min() for s in pool),max(s.max() for s in pool))
            for b in range(3):fig.sub(b,j,t,[x[:,b] for x in series],'ABC'[b]+' 机　'+unit,ref,3,lim)
        fig.save(out/(sc+'.png'))
        if sc=='longSlow':
            p=Page('持续低速　/　48 s 后段对照','时间窗为最后 2 s，左列俯仰角速度，右列为实际升降舵。全程图和数据另附。',names,3)
            p.pen.rectangle((1110*S,110*S,1380*S,151*S),fill='#edf4f7')
            l=sl(46,48)
            for b in range(3):
                for j,(key,unit) in enumerate([('q','角速度 (°/s)'),('de','升降舵 (°)')]):
                    p.sub(j,b,t[l],[d[key][l,b] for d in items],'ABC'[b]+' 机　'+unit)
            p.save(out/'longSlow_zoom.png')
        tw={'lowPair':[(3.94,5.1),(17.94,19.1)],'slow':[(5.88,7.1),(16.95,17.55)],'rate':[(4,5.5),(17,18.5)],'probe':[(2,2.64),(15,15.64)],'highStep':[(19.9,21.3),(23.9,25.3)],'hold20':[(29,30),(29,30)]}
        if sc in tw:
            label={'lowPair':'左右分别为 4 s 和 18 s 抬头响应。黑虚线为解码后的目标。','slow':'左列为抬头，右列为驻留末段的角速度。','rate':'直接给定 +5、−5、0 °/s，各 0.5 s。左右分别为低速和升速后。','probe':'低速与升速后分别注入 +45、−45、+45 °/s²。','highStep':'20 s 抬头，24 s 回落。','hold20':'29–30 s，左列为俯仰角，右列为角速度。'}[sc]
            key={'rate':'qf','probe':'a'}.get(sc,'theta')
            fig=Page(CASES[sc][0]+'　/　局部对照',label,names,3)
            for col,(start,end) in enumerate(tw[sc]):
                l=sl(start,end)
                if sc in ('slow','hold20') and col:key='q'
                unit={'theta':'俯仰角 (°)','a':'角加速度 (°/s²)','qf':'反馈角速度 (°/s)','q':'角速度 (°/s)'}[key]
                for b in range(3):
                    ref=y['target'][l] if key=='theta' else (y['qr'][l,b] if key=='qf' else (y['ar'][l,b] if key=='a' else None))
                    fig.sub(col,b,t[l],[m[key][l,b] for m in items],'ABC'[b]+' 机　'+unit,ref)
            fig.save(out/(sc+'_detail.png'))
        if sc in ('lowPair','slow'):
            sets=[t for t in (['a65','a70','a72','a75','a80','a85'] if sc=='slow' else ['a70','a75','a80','a85','a90','a100']) if t in available]
            fig=Page('相对俯仰振动　/　'+CASES[sc][0],'左列为全程相对角速度，右列为同一量的短时放大。各行纵轴独立。每行只改一个系数。',[],len(sets),'相对角速度取 qA − (qB + qC) / 2，单位 °/s。σ 为图中右侧时间窗的标准差。限速拍数按三机合计。')
            fig.pen.rectangle((30*S,104*S,1385*S,154*S),fill='#edf4f7')
            fig.text(55,130,'物理舵机与估计均为 10 ms 延迟＋15 ms 惯性　　命令低通 6 Hz　　Kq = 28　　主翼 GJ = 70 N·m²',19,'#16465a',True)
            for j,tag in enumerate(sets):
                a=load(root/'records'/sc/tag);q=a['q'];rel=q[:,0]-.5*(q[:,1]+q[:,2])
                l=sl(5,5.6) if sc=='lowPair' else sl(17,17.6)
                fig.sub(0,j,t,[rel],f'Kα = {gain(tag)}　/　限速 {int(a["rateHit"].sum())} 拍')
                fig.sub(1,j,t[l],[rel[l]],f'Kα = {gain(tag)}　/　σ = {rel[l].std():.3f} °/s')
            fig.save(out/(sc+'_modes.png'))
if __name__=='__main__':serve(Path(sys.argv[1]))
