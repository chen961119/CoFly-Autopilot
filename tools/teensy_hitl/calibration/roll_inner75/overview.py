"""Three-aircraft SIL plots, native timestamps. Python, NumPy, Pillow, Microsoft YaHei.
Usage: python -B overview.py ROOT OUT   (ROOT/case/{original,rate}/*.csv)
"""
from functools import lru_cache
import os
from pathlib import Path
import sys
import numpy as np
from PIL import Image, ImageDraw, ImageFont

LAYOUT={
    'tracking':(50, 't ref phi thetaRef'),
    'response':(500,'ti theta_1 theta_2 theta_3 p_1 p_2 p_3 q_1 q_2 q_3 air opp ail ele rud'),
    'elevator':(500,'ti de_1 de_2 de_3 us_1 us_2 us_3 speeds_1 speeds_2 speeds_3'),
    'aileron':(500,'ti da_1 da_2 da_3 da_4 da_5 da_6 pwmA_1 pwmA_2 pwmA_3 pwmA_4 pwmA_5 pwmA_6'),
    'segments':(50,'t segRef_1 segRef_2 segRate_1 segRate_2 segOut_1 segOut_2')
}
DURATION={'train':12,'roll20':30,'challenge':18,'speed20':42,'extended':26}
INK, MUTED, GRID='#12344c','#496476','#d4e1e8'
A,B,C='#1a55b0','#d65114','#00846e'
CMD=('ref','thetaRef')
S=3
WIDTH,STEP,TOP,H=1470,189,225,116
HEIGHT=0
FONTS=Path(os.getenv('WINDIR','C:/Windows'))/'Fonts'

def load(folder,duration):
    data={}
    for stem,(hz,names) in LAYOUT.items():
        f=folder/(stem+'.csv')
        with f.open(encoding='utf-8-sig') as src:
            assert src.readline().strip().split(',')==names.split(),f
            raw=np.loadtxt(src,delimiter=',')
        assert raw.shape==(hz*duration,len(names.split())) and np.isfinite(raw).all(),f
        np.testing.assert_allclose(raw[:,0],np.arange(duration*hz)/hz,atol=1e-7,rtol=0)
        data.update(zip(names.split(),raw.T))
    np.testing.assert_allclose(data['opp'],(data['p_2']-data['p_3'])/4,atol=1e-9)
    np.testing.assert_allclose(data['air'],data['speeds_1'],atol=1e-9)
    return data

@lru_cache(None)
def font(size,bold):
    return ImageFont.truetype(str(FONTS/('msyhbd.ttc' if bold else 'msyh.ttc')),S*size)

def scale(arrays,zero=False):
    lo=min(np.min(a) for a in arrays)
    hi=max(np.max(a) for a in arrays)
    if zero:lo=min(lo,0.)
    span=max(hi-lo,0.01)
    unit=10**np.floor(np.log10(span/4))
    tick=min([unit*n for n in (1,2,2.5,5,10)],key=lambda x:abs(1.14*span/x-4.6))
    lo-=.08*span
    hi+=.08*span
    return lo,hi,np.arange(np.ceil(lo/tick),np.floor(hi/tick)+1)*tick

class Plot:
    def __init__(self,title,subtitle,headers):
        self.im=Image.new('RGB',(WIDTH*S,HEIGHT*S),'white')
        self.pen=ImageDraw.Draw(self.im)
        self.label(30,32,title,31,INK,True)
        self.label(WIDTH-34,32,'三机柔性 SIL　/　外环 P = 7.5',23,INK,True,'rm')
        self.label(31,81,subtitle,19,MUTED)
        for j,(color,text) in enumerate(zip([A,B,INK],['原分段','调整内环','解码指令'])):
            left=872+190*j
            self.line(left,81,left+33,81,color,3 if j!=2 else 2)
            if j==2:self.line(left+13,81,left+20,81,'white',3)
            self.label(left+43,81,text,18,color,True)
        for col,(main,detail) in enumerate(headers):
            x=29+col*721
            self.pen.rectangle((x*S,112*S,(x+687)*S,160*S),fill='#eaf3f7')
            self.label(x+14,135,main,22,INK,True)
            self.label(x+669,135,detail,18,MUTED,False,'rm')
        self.label(31,HEIGHT-30,'整机滚转角与解码指令 50 Hz，其余曲线 500 Hz。舵面更新 500 Hz，纯延迟 10 ms。PWM 余量为 0 表示指令触限。',17,MUTED)
        self.label(WIDTH-35,HEIGHT-30,'仿真时间 (s)',19,INK,True,'rm')

    def label(self,x,y,msg,size,color=INK,bold=False,anchor='lm'):
        self.pen.text((round(x*S),round(y*S)),msg,font=font(size,bold),fill=color,anchor=anchor)

    def line(self,x,y,x2,y2,color=GRID,width=1):
        self.pen.line(tuple(round(a*S) for a in (x,y,x2,y2)),fill=color,width=round(width*S))

    def panel(self,col,row,series,ticks,limits,highlight,k):
        lo,hi,yt=limits
        left=102+col*721
        right=left+586
        top=TOP+k*STEP
        bottom=top+H
        x=lambda t:left+(right-left)*(t-ticks[0])/(ticks[-1]-ticks[0])
        y=lambda z:bottom-H*(z-lo)/(hi-lo)
        self.label(left-3,top-30,row[0],20,INK,True)
        if row[1] in ('ail','ele'):
            for (_,_,vals,color),xend in zip(series,[right-103,right]):
                self.label(xend,top-30,f'{vals.min():.0f} μs',17,color,True,'rm')
        for t in ticks:
            self.line(x(t),top,x(t),bottom)
            self.label(x(t),bottom+19,f'{t:g}',16,MUTED,False,'mm')
        for z in yt:
            self.line(left,y(z),right,y(z),'#9db5c2' if z==0 else GRID)
            self.label(left-11,y(z),'0' if z==0 else f'{z:g}',16,MUTED,False,'rm')
        self.line(left,top,left,bottom,'#94afbd')
        self.line(left,bottom,right,bottom,'#94afbd')
        for key,t,z,color in series:
            if key in CMD:
                starts=np.flatnonzero(np.r_[True,np.diff(z)!=0])
                for i,j in zip(starts,np.r_[starts[1:],len(t)-1]):
                    a,b=x(t[i]),x(t[j])
                    if i:self.line(a,y(z[i-1]),a,y(z[i]),INK,1.35)
                    while a<b:
                        self.line(a,y(z[i]),min(a+8,b),y(z[i]),INK,1.65)
                        a+=14
            else:
                xx=np.rint(S*x(t)).astype(int)
                yy=np.rint(S*y(z)).astype(int)
                self.pen.line(list(zip(xx.tolist(),yy.tolist())),fill=color,width=5 if len(series)>2 else 6)

    def save(self,path):
        self.im.resize((WIDTH*3//2,HEIGHT*3//2),Image.Resampling.LANCZOS).save(path)
        print(path,flush=True)

ROWS=[
 ('整机滚转角 (°)','phi','ref'),
 ('B 机滚转角速度 p (°/s)','p_2',None),
 ('两侧反相分量 (pB − pC) / 4 (°/s)','opp',None),
 ('A 机俯仰角 (°)','theta_1','thetaRef'),
 ('A 机空速 (m/s)','air',None),
 ('C 机右副翼相对配平偏角 (°)','da_6',None),
 ('三机副翼最小 PWM 余量 (μs)','ail',None),
 ('三机升降舵最小 PWM 余量 (μs)','ele',None)]
def draw(out,path,title,sub,boxes,rows=ROWS,shared=False):
    global HEIGHT
    HEIGHT=TOP+STEP*len(rows)+8
    fig=Plot(title,sub,[(b[1],b[2]) for b in boxes])
    for k,row in enumerate(rows):
        repeat=[]
        for runs,_,_,ticks in boxes:
            curves=[]
            for run,key,color in [(runs[0],row[1],A),(runs[1],row[1],B),(runs[0],row[2],INK)]:
                if key is None:continue
                z=run[key]
                t=run['t' if len(z)==len(run['t']) else 'ti']
                use=(t>=ticks[0]-1.e-8)&(t<=ticks[-1]+1.e-8)
                curves.append((key,t[use],z[use],color))
            repeat.append(curves)
        for i,series in enumerate(repeat):
            arrays=[z for group in (repeat if shared else [series]) for _,_,z,_ in group]
            zero=row[1] in ('ail','ele')
            fig.panel(i,row,series,boxes[i][-1],scale(arrays,zero),False,k)
    fig.save(out/(path+'.png'))

def make(root,out):
    out.mkdir(parents=True,exist_ok=True)
    def get(sc):
        folder=root/sc
        if not (folder/'rate/segments.csv').exists():return None
        a,b=[load(folder/tag,DURATION[sc]) for tag in ('original','rate')]
        for k in ('ref','thetaRef'):np.testing.assert_array_equal(a[k],b[k])
        return [a,b]
    reg,high,big,ext,hold=[get(k) for k in ('train','roll20','challenge','extended','speed20')]
    if reg and high:
        draw(out,'roll','±5° 滚转　/　完整时程','两列均为原分段与调整内环的同工况对比。',[
            (reg,'常规机动','0～12 s · 4 s 反向',np.arange(0,13,2)),
            (high,'升速后机动','0～30 s · 21 s 反向',np.arange(0,31,3))])
    if big and ext:
        draw(out,'other','大指令与分离阶跃　/　完整时程','分段滚转外环 P = 7.5，三机俯仰参数固定。',[
            (big,'±8° 大指令反向','0～18 s',np.arange(0,19,3)),
            (ext,'±5° 分离阶跃','0～26 s',np.arange(0,27,2))])
    if reg and high and big:
        rows1=[('整机滚转角 (°)','phi','ref'),('B 机滚转角速度 p (°/s)','p_2',None),('C 机滚转角速度 p (°/s)','p_3',None),
         ('C 机右副翼相对配平偏角 (°)','da_6',None),('副翼最小 PWM 余量 (μs)','ail',None)]
        draw(out,'challenge','大指令反向　/　超调与舵面动作','右列展开反向后的 3 秒，峰值以解码平台为基准。',[
            (big,'完整指令','0～18 s',np.arange(0,19,3)),(big,'从 +8° 到 −8°','5～8 s',np.linspace(5,8,7))],rows1)
        rows2=[('整机滚转角 (°)','phi','ref'),('两侧反相分量 (°/s)','opp',None),
            ('B 机左副翼相对配平偏角 (°)','da_3',None),('副翼最小 PWM 余量 (μs)','ail',None)]
        draw(out,'reversal','±5° 反向　/　同步放大','角度响应、机间波动和舵面指令采用相同纵轴范围。',[
            (reg,'常规空速','4～7 s',np.linspace(4,7,7)),(high,'升速后','21～24 s',np.linspace(21,24,7))],rows2,True)
    if high and hold:
        draw(out,'hold','零滚转升速与驻留','16.40 s 减油，30 s 收油。右列为 28～30 s 的波动。',[
            (hold,'完整过程','0～42 s',np.arange(0,43,6)),(hold,'驻留末段','28～30 s',np.linspace(28,30,5))])
        z=[('整机滚转角 (°)','phi',None),('B 机滚转角速度 p (°/s)','p_2',None),('C 机滚转角速度 p (°/s)','p_3',None),
           ('A 机俯仰角速度 q (°/s)','q_1',None),('C 机右副翼相对配平偏角 (°)','da_6',None)]
        draw(out,'tail','高速波动　/　28～30 s','下图比较同一时间窗，左右采用相同纵轴范围。',[
            (high,'高速滚转回零后','24 s 滚转指令回零',np.linspace(28,30,5)),(hold,'零滚转升速驻留','30 s 开始收油',np.linspace(28,30,5))],z,True)

if __name__=='__main__':make(*map(Path,sys.argv[1:]))