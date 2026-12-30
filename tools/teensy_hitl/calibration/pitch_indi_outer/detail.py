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
    profiles=['pid','p3','p5']
    labels=['固定俯仰 PID','INDI  P = 3','INDI  P = 5']
    for sc,heading,hint,zoom,ticks,stem in [
        ('indiTune','低速抬头的超调与回摆','4 s 抬头时空速约 12.8 m/s，右图放大首次阶跃。左图保留同次仿真的高速抬头与回落。',(3.9,5.4),.3,'low'),
        ('pitchHigh','高速抬头响应','20 s 抬头，24 s 回落。右图放大抬头后的首秒，按实际解码目标判断超调。',(19.9,21.1),.2,'tracking'),
        ('pitchHigh','高速回落响应','20 s 抬头，24 s 回落。右图放大回落后的首秒，按实际解码目标判断超调。',(23.9,25.1),.2,'return'),
        ('pitchOnly','定油门阶跃响应','油门固定 0.30，6 s 抬头，10 s 回落。右图包括两次阶跃。',(5.5,11.5),1,'constant'),
        ('speed20','高速驻留与小幅振荡','俯仰指令固定 3°。右图取收油前的 0.6 s，保留实际角速度和舵偏起伏。',(29.4,30),.1,'dwell'),
        ('challenge','联合机动与大幅回落','2 s 与 5 s 滚转反向，11 s 抬头，14 s 回落并减油。右图放大回落过程。',(13.9,15.1),.2,'combined'),
        ('roll20','高速滚转的俯仰耦合','俯仰指令固定 3°。18 s、21 s 和 24 s 依次滚转 +5°、−5°、0°。',(17.5,25.5),1,'coupled')]:
        if (base/'records'/sc/'p5'/'indi.csv').exists():
            compare(base,sc,profiles,heading,labels,hint,zoom,ticks,stem)
if __name__=='__main__':draw(Path(sys.argv[1]))