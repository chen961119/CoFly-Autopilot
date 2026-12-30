"""Draw full-length SIL comparisons directly from all recorded samples.

Run python overview.py SIL_comparisons OUTPUT. Requires NumPy, Pillow and
Microsoft YaHei (see FONTS). An archived copy may omit both arguments.
"""
import csv
from functools import lru_cache
from pathlib import Path
import argparse
import os

import numpy as np
from PIL import Image, ImageDraw, ImageFont

FONTS=Path(os.environ.get("WINDIR","C:/Windows"))/"Fonts"
NAVY,TEAL,RED,BLUE,VIOLET,GREY='#14384c','#007c71','#bd442c','#235cab','#7a50a6','#485d6c'
WIDTH,S=1200,3
LEFT,RIGHT=100,1152
PITCH,TOP,GAP=217,144,152

@lru_cache(None)
def font(size,bold):
    return ImageFont.truetype(str(FONTS/('msyhbd.ttc' if bold else 'msyh.ttc')),round(S*size))

class Plot:
    def label(self,x,y,value,size=16,c=NAVY,b=False,align='lm'):
        self.p.text((round(x*S),round(y*S)),str(value),font=font(size,b),fill=c,anchor=align)
    def line(self,x,y,a,b,col='#dbe5e9',w=1):
        self.p.line((round(x*S),round(y*S),round(a*S),round(b*S)),fill=col,width=round(w*S))
    def __init__(self,num,title,info,duration,ticks,panels,note):
        self.duration=duration
        self.num=num
        self.ticks=ticks
        self.h=TOP+(panels-1)*PITCH+GAP+80
        self.im=Image.new('RGB',(WIDTH*S,self.h*S),'white')
        self.p=ImageDraw.Draw(self.im)
        self.p.rounded_rectangle((32*S,18*S,94*S,64*S),radius=8*S,fill=NAVY)
        self.label(63,40,f'{num:02}',25,'white',True,'mm')
        self.label(111,40,title,25,NAVY,True)
        self.label(1152,40,f'0–{duration} s   /   全程时序',17,TEAL,True,'rm')
        self.label(35,85,info,17,GREY)
        self.label(38,self.h-24,note,15,GREY)
        self.label(1152,self.h-24,'仿真时间 (s)',17,NAVY,True,'rm')
    def panel(self,j,title,limits,ticks,series):
        top=TOP+j*PITCH
        lo,hi=limits
        y=lambda v: top+GAP*(hi-v)/(hi-lo)
        x=lambda t: LEFT+(RIGHT-LEFT)*t/self.duration
        self.label(LEFT-2,top-23,title,18,NAVY,True)
        for t in self.ticks:
            self.line(x(t),top,x(t),top+GAP,'#e5ecee')
            self.label(x(t),top+GAP+18,f'{t:g}',15,GREY,align='mm')
        for v in ticks:
            self.line(LEFT,y(v),RIGHT,y(v),'#a1b7bf' if v==0 else '#d4e2e8')
            self.label(LEFT-13,y(v),f'{v:g}',15,GREY,align='rm')
        self.line(LEFT,top,LEFT,top+GAP,'#98b4c1')
        self.line(LEFT,top+GAP,RIGHT,top+GAP,'#98b4c1')
        space=RIGHT
        for name,c,t,v in reversed(series):
            w=font(16,True).getlength(name)/S
            self.label(space,top-23,name,16,c,True,'rm')
            space-=w+43
            if name=='指令':
                self.line(space,top-23,space+13,top-23,c,2)
                self.line(space+19,top-23,space+33,top-23,c,2)
            else:self.line(space,top-23,space+33,top-23,c,3)
            space-=25
        assert space>LEFT+font(18,True).getlength(title)/S,(title,space)
        for name,c,t,v in series:
            assert len(t)==len(v) and (len(t)==self.duration*500 or len(t)==self.duration*50)
            assert t[0]==0 and abs(t[-1]+self.duration/len(t)-self.duration)<1e-7
            assert np.isfinite(v).all() and min(v)>=lo and max(v)<=hi,(name,title,min(v),max(v))
            px=np.rint(S*x(t)).astype(int)
            py=np.rint(S*y(v)).astype(int)
            if name=='指令':
                # Draw the decoded command as a zero-order hold. Dashes are only a line style.
                for k in range(len(t)-1):
                    if (px[k]//(9*S))%2==0:
                        self.p.line((int(px[k]),int(py[k]),int(px[k+1]),int(py[k])),fill=c,width=5)
                    if py[k]!=py[k+1]:
                        self.p.line((int(px[k+1]),int(py[k]),int(px[k+1]),int(py[k+1])),fill=c,width=4)
            else:
                # No decimation. Trace all 500 Hz motion/PWM or 50 Hz logger samples.
                self.p.line(list(zip(px.tolist(),py.tolist())),fill=c,width=4 if len(t)>12000 else 5)
    def save(self,dst):
        png=dst/f'{self.num:02}.png'
        self.im.resize((1920,round(self.h*1.6)),Image.Resampling.LANCZOS).save(png)
        print(png,flush=True)

def draw(base,dst):
    dst.mkdir(exist_ok=True,parents=True)
    with (base/'tables/conditions.csv').open(encoding='utf-8-sig') as f:
        idx={int(r['编号']):base/r['数据文件'] for r in csv.DictReader(f)}
    @lru_cache(None)
    def data(n):
        d=idx[n]
        z=np.loadtxt(d,delimiter=',',skiprows=1)
        early=n in (1,2,3,4)
        tr=np.loadtxt(d.with_name('roll_traces.csv' if early else 'tracking.csv'),delimiter=',',skiprows=1)
        return z,tr
    def curve(n,k,name,c):
        z,tr=data(n)
        if isinstance(k,int):return name,c,z[:,0],z[:,k]
        return name,c,tr[:,0],tr[:,dict(roll=n+1 if n<5 else 2,rollref=1,pitchref=3)[k]]
    def ref(n,kind='pitchref'):return curve(n,kind,'指令',NAVY)
    def runs(k,labels):return [curve(n,k,name,c) for n,name,c in labels]

    labels=[(76,'76  柔性降参',TEAL),(77,'77  刚性内环',RED)]
    p=Plot(1,'更换俯仰内环，比较近飞行空速下的响应','柔性三机   /   分段滚转 PID   /   升降舵固定延迟 30 ms   /   滚转指令 0°，俯仰指令 3°，阶梯给油',34,np.arange(0,35,2),4,
           '两行俯仰角采用不同纵轴量程。第 77 号在约 15 m/s 时已出现两侧反向振荡。')
    p.panel(0,'A 机空速 (m/s)',(9,19),[10,12,14,16,18],runs(10,labels))
    for j,(n,name,c) in enumerate(labels):
        lines=[curve(n,i,'ABC'[i-1]+' 机',col) for i,col in enumerate((BLUE,RED,TEAL),1)]
        p.panel(j+1,name+'　俯仰角 (°)',[(1.2,3.3),(-4.7,10)][j],[[1.5,2,2.5,3],[-4,0,4,8]][j],lines+[ref(n)])
    p.panel(3,'升降舵 PWM 余量 (μs)',(-10,240),[0,50,100,150,200],runs(13,labels))
    p.save(dst)

    for group,title,explain,options in [
        (2,'只调整俯仰内环，比较振荡出现的时间','升降舵固定延迟 30 ms，副翼 10 ms，舵面 500 Hz 更新',
         [(82,'柔性降参',TEAL),(84,'恢复 Ki 和 C 机 Kff',BLUE),(85,'恢复刚性内环全部参数',RED),(86,'只恢复 Kp',VIOLET)]),
        (3,'固定柔性内环，比较舵面更新与延迟','延迟按升降舵 / 副翼顺序标注，一阶惯性保持 15 ms',
         [(32,'10 / 10 ms，500 Hz',TEAL),(93,'10 / 10 ms，50 Hz',BLUE),(82,'30 / 10 ms，500 Hz',RED),(89,'20 / 20 ms，50 Hz',VIOLET)])]:
        p=Plot(group,title,'分段滚转 PID   /   俯仰指令 3°，30 s 开始收油   /   '+explain,42,np.arange(0,43,3),4,
               '四行采用相同纵轴量程。每条俯仰响应曲线按原始 500 Hz 记录的 21,000 个采样点绘制。')
        for j,(n,name,c) in enumerate(options):
            p.panel(j,f'{n}   '+name,(-15,15) if group==2 else (-9,13),[-12,-6,0,6,12] if group==2 else [-8,-4,0,4,8,12],
                    [curve(n,2,'B 机俯仰角 (°)',c),ref(n)])
        p.save(dst)

    labels=[(15,'15  原分段',BLUE),(19,'19  PID7',RED),(20,'20  PID9',TEAL)]
    p=Plot(4,'分段 PID 大指令跟踪与副翼余量','柔性三机   /   舵面固定延迟 10 ms   /   直通油门   /   滚转 ±8°，俯仰 3° 至 6°',18,np.arange(0,19,1.5),3,
           '虚线为实际解码指令。另用 42 s 升速试验检验高速触限，编号为 32、39、41。')
    p.panel(0,'整机滚转角 (°)',(-11,11),[-8,-4,0,4,8],runs('roll',labels)+[ref(15,'rollref')])
    p.panel(1,'B 机俯仰角 (°)',(1,7),[1,2,3,4,5,6,7],runs(2,labels)+[ref(15)])
    p.panel(2,'副翼 PWM 余量 (μs)',(-5,170),[0,40,80,120,160],runs(12,labels))
    p.save(dst)

    labels=[(1,'01  等效 PID',NAVY),(2,'02  原始增量',RED),(3,'03  统一增益',BLUE),(4,'04  分解增益',TEAL)]
    p=Plot(5,'首轮滚转对比，检查反相振荡与副翼余量','柔性三机   /   空速闭环   /   ±5° 双阶跃   /   IBS 关闭本地差动阻尼，保留零和约束',12,np.arange(0,13),4,
           '反相滚转角速度取 (pB − pC) / 4。中间两行采用不同纵轴量程。')
    p.panel(0,'整机滚转角 (°)',(-6,6),[-5,0,5],runs('roll',labels)+[ref(1,'rollref')])
    p.panel(1,'原始增量　反相滚转角速度 (°/s)',(-62,62),[-60,-30,0,30,60],runs(4,labels[1:2]))
    p.panel(2,'统一与分解　反相滚转角速度 (°/s)',(-.3,.3),[-.2,-.1,0,.1,.2],runs(4,labels[2:]))
    p.panel(3,'副翼 PWM 余量 (μs)',(-10,235),[0,50,100,150,200],runs(5,labels))
    p.save(dst)

    labels=[(35,'0.42',RED),(38,'0.32',VIOLET),(37,'0.25',BLUE),(36,'0.20',TEAL)]
    p=Plot(6,'改变同相增益，比较 A 机滚转角速度','IBS + INDI   /   反相增益 0.10   /   舵面固定延迟 10 ms   /   直通油门，30 s 开始收油',42,np.arange(0,43,3),4,
           '前三行纵轴量程相同。最后一行纵轴放大 100 倍，以显示小幅波动。')
    for j,(n,name,c) in enumerate(labels):
        p.panel(j,f'{n}   同相增益 {name}'+('　纵轴放大 100 倍' if j==3 else ''),(-170,170) if j<3 else (-1.7,1.7),
                [-150,-75,0,75,150] if j<3 else [-1.5,-.75,0,.75,1.5],[curve(n,4,'A 机滚转角速度 p (°/s)',c)])
    p.save(dst)

    labels=[(29,'29  分段 PID9',BLUE),(23,'23  IBS + PID9',RED),(26,'26  IBS + INDI',TEAL)]
    p=Plot(7,'滚转与俯仰联合指令下的三组响应','柔性三机   /   直通油门   /   舵面固定延迟 10 ms   /   滚转阶跃 1、6、9、14 s，俯仰阶跃 17、21 s',26,np.arange(0,27,2),4,
           '虚线为实际解码指令。第 23 号和第 26 号的部分响应接近，曲线有重叠。')
    p.panel(0,'整机滚转角 (°)',(-6,6),[-5,0,5],runs('roll',labels)+[ref(29,'rollref')])
    p.panel(1,'B 机俯仰角 (°)',(1,5.5),[1,2,3,4,5],runs(2,labels)+[ref(29)])
    p.panel(2,'B 机俯仰角速度 q (°/s)',(-16,16),[-15,-10,-5,0,5,10,15],runs(8,labels))
    p.panel(3,'副翼 PWM 余量 (μs)',(108,155),[110,120,130,140,150],runs(12,labels))
    p.save(dst)


if __name__=='__main__':
    cli=argparse.ArgumentParser(description='由归档原始时序绘制七组全程对照图')
    cli.add_argument('base',type=Path,nargs='?',default=Path(__file__).resolve().parents[4])
    cli.add_argument('dst',type=Path,nargs='?')
    args=cli.parse_args()
    draw(args.base,args.dst or args.base/'overview')
