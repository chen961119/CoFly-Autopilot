"""A-board native-rate overlays and narrow time views. No resampling of the plant outputs."""
import sys
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw
from plot import Chart, S, WIDTH, INK, MUTED, axes, load, CASES, COLORS

def compare(base,case,profiles,title,legend,subtitle,zoom,ticks,out):
    duration,stride,*_=CASES[case]
    runs=[load(base/'records'/case/k,duration) for k in profiles]
    palette=COLORS
    pic=Chart.__new__(Chart)
    pic.height=951
    pic.image=Image.new('RGB',(S*WIDTH,S*pic.height),'white')
    pic.pen=ImageDraw.Draw(pic.image)
    pic.text(33,37,title,29,INK,True)
    pic.text(WIDTH-33,37,'三机柔性 SIL    /    A 机',21,INK,True,'rm')
    pic.text(33,82,subtitle,19,MUTED)
    pic.pen.rectangle((25*S,107*S,(WIDTH-25)*S,159*S),fill='#eef4f7')
    for k,text in enumerate(legend):
        x=50+340*k
        pic.line(x,133,x+50,133,palette[k],4)
        pic.text(x+62,133,text,20,palette[k],True)
    for i in range(3):pic.line(1110+i*20,133,1122+i*20,133,INK,2)
    pic.text(1180,133,'解码指令',20,INK,True)
    for c,(left,right,x0,x1,step,caption) in enumerate([(102,749,0,duration,stride,'全程'),(855,1383,*zoom,ticks,'局部放大')]):
        pic.text(left,189,f'{caption}    {x0:g}–{x1:g} s',21,INK,True)
        xa=lambda t:left+(right-left)*(t-x0)/(x1-x0)
        for j,(key,name) in enumerate([('theta_1','俯仰角  (°)'),('q_1','俯仰角速度  (°/s)'),('de_1','升降舵相对配平  (°)')]):
            top=255+j*225;bot=top+150
            pic.text(left,top-23,name,18,INK,True)
            mask=(runs[0]['ti']>=x0)&(runs[0]['ti']<=x1)
            ts=runs[0]['ti'][mask]
            arr=[r[key][mask] for r in runs]
            ys=list(arr)
            if j==0:
                ref=np.repeat(runs[0]['thetaRef'],10)[mask]
                ys.append(ref)
            lo,hi,yt=axes(min(a.min() for a in ys),max(a.max() for a in ys))
            ya=lambda v:bot-(v-lo)*150/(hi-lo)
            for tick in np.arange(x0,x1+.001,step):
                pic.line(xa(tick),top,xa(tick),bot,'#d6e1e8')
                pic.text(xa(tick),bot+19,f'{tick:g}',15,MUTED,False,'mm')
            for tick in yt:
                pic.line(left,ya(tick),right,ya(tick),'#9eb7c3' if abs(tick)<1e-9 else '#d6e1e8')
                pic.text(left-10,ya(tick),f'{round(tick,5):g}',15,MUTED,False,'rm')
            pic.line(left,top,left,bot,'#99aebb')
            pic.line(left,bot,right,bot,'#99aebb')
            for idx,y in enumerate(arr):
                pts=list(zip(np.rint(S*xa(ts)).astype(int).tolist(),np.rint(S*ya(y)).astype(int).tolist()))
                pic.pen.line(pts,fill=palette[idx],width=round(S*(1.55 if idx else 1.35)))
            if j==0:
                edges=np.r_[0,1+np.flatnonzero(np.diff(ref)),len(ref)]
                for k,h in zip(edges[:-1],edges[1:]):
                    a=xa(ts[k]);b=xa(ts[h]) if h<len(ts) else right
                    if k:pic.line(a,ya(ref[k-1]),a,ya(ref[k]),INK,1.3)
                    while a<b:
                        pic.line(a,ya(ref[k]),min(a+7,b),ya(ref[k]),INK,1.4)
                        a+=12
    pic.text(36,922,'各图纵轴独立缩放。实线为 500 Hz 模型输出，虚线为 50 Hz 解码指令，按上一采样保持。',17,MUTED)
    pic.text(WIDTH-33,922,'时间 (s)',18,INK,True,'rm')
    pic.save(base/'overview'/(out+'.png'))

def draw(base):
    (base/'overview').mkdir(exist_ok=True)
    for sc,heading,hint,zoom,ticks,stem in [
        ('lowPair','中点附近的抬头超调','4 s 抬头时空速约 12.8 m/s。右图放大首次阶跃，左图保留同次仿真中的第二次阶跃。',(3.9,5.4),.3,'first'),
        ('slow','低速抬头与回摆','油门固定 0.17，6 s 抬头，10 s 回到 3°。右图为首次抬头后的响应。',(5.9,8),.3,'slow_zoom'),
        ('highStep','接近 20 m/s 的俯仰阶跃','20 s 抬头，24 s 回落。右图放大抬头后的响应。',(19.9,21.4),.3,'tracking'),
        ('hold20','接近 20 m/s 的升速驻留','俯仰指令固定 3°。右图取收油前的 0.6 s，保留实际角速度和舵偏起伏。',(29.4,30),.1,'dwell'),
        ('challenge','联合机动','2 s 和 5 s 滚转反向，11 s 抬头，14 s 回落并减油。右图放大回落过程。',(13.9,15.4),.3,'combined'),
        ('roll20','滚转引起的俯仰变化','俯仰指令固定 3°。18 s、21 s 和 24 s 依次滚转 +5°、−5°、0°。',(17.5,25.5),1,'coupled')]:
        if (base/'records'/sc/'dynamic'/'indi.csv').exists():
            compare(base,sc,['fixed','dynamic'],heading,['固定舵效','动态舵效  V²'],hint,zoom,ticks,stem)
if __name__=='__main__':draw(Path(sys.argv[1]))