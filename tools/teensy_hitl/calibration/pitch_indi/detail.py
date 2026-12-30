"""A-board native-rate overlays and narrow time views. No resampling of the plant outputs."""
import sys
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw
from plot import Chart, S, WIDTH, INK, MUTED, axes, load, CASES, COLORS

def compare(base,case,profiles,title,legend,subtitle,zoom,ticks,out):
    duration,stride,*_=CASES[case]
    runs=[load(base/'records'/case/k,duration) for k in profiles]
    palette=(COLORS[0] if profiles[0]=='pid' else '#94465f',COLORS[1] if profiles[0]=='pid' else '#008170')
    pic=Chart.__new__(Chart)
    pic.height=951
    pic.image=Image.new('RGB',(S*WIDTH,S*pic.height),'white')
    pic.pen=ImageDraw.Draw(pic.image)
    pic.text(33,37,title,29,INK,True)
    pic.text(WIDTH-33,37,'三机柔性 SIL    /    A 机',21,INK,True,'rm')
    pic.text(33,82,subtitle,19,MUTED)
    pic.pen.rectangle((25*S,107*S,(WIDTH-25)*S,159*S),fill='#eef4f7')
    for k,text in enumerate(legend):
        x=50+490*k
        pic.line(x,133,x+50,133,palette[k],4)
        pic.text(x+62,133,text,20,palette[k],True)
    for i in range(3):pic.line(1110+i*20,133,1122+i*20,133,INK,2)
    pic.text(1180,133,'解码指令',20,INK,True)
    for c,(left,right,x0,x1,step,caption) in enumerate([(103,835,0,duration,stride,'全程'),(952,1383,*zoom,ticks,'局部放大')]):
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
    chosen=(base/'selected.txt').read_text().strip()
    compare(base,'indiTune',['start',chosen],'原始 INDI 的持续振荡与调整结果',
      ['原始 INDI    Kq 25    低通 6 Hz','调整 INDI    Kq 35    低通 4 Hz'],
      '两段抬头与回落，纯延迟均为 10 ms。舵效 G 从 −113.65 调为 −275.768 /s²。右图为最后 0.5 s。',(25.5,26),.1,'oscillation')
    compare(base,'pitchHigh',['pid',chosen],'升速后俯仰阶跃的跟踪速度',
      ['固定俯仰 PID','调整 INDI    Kq 35    低通 4 Hz'],
      '20 s 抬头，24 s 回落。两组使用相同滚转和油门指令。右图跨越两个阶跃。',(19.5,25.5),1,'tracking')

if __name__=='__main__':draw(Path(sys.argv[1]))
