"""Three-aircraft SIL plots, native timestamps. Python, NumPy, Pillow, Microsoft YaHei.
Usage: python -B overview.py ROOT OUT   (ROOT/case/original/*.csv)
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
ROWS=[
    ('整机滚转角 (°)', [('phi',A),('ref',INK)]),
    ('三机滚转角速度 p (°/s)', [('p_1',A),('p_2',B),('p_3',C)]),
    ('反相分量 (pB − pC) / 4 (°/s)', [('opp',A)]),
    ('三机俯仰角 (°)', [('theta_1',A),('theta_2',B),('theta_3',C),('thetaRef',INK)]),
    ('三机空速 (m/s)', [('speeds_1',A),('speeds_2',B),('speeds_3',C)]),
    ('相对初始配平的副翼变化 (°)', [('da_3',B),('da_6',C)]),
    ('三机 PWM 最小余量 (μs)', [('ail',A),('ele',B)])
]
CMD=('ref','thetaRef')
S=3
WIDTH,STEP,TOP,H=1470,189,225,116
HEIGHT=TOP+STEP*len(ROWS)+8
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
        self.label(WIDTH-34,32,'三机柔性 SIL　/　原分段滚转',23,INK,True,'rm')
        self.label(31,81,subtitle,19,MUTED)
        for j,(color,text) in enumerate(zip([A,B,C,INK],['A 机 / 整机','B 机','C 机','解码指令'])):
            left=814+160*j
            self.line(left,81,left+33,81,color,3 if j!=3 else 2)
            if j==3:self.line(left+13,81,left+20,81,'white',3)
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

    def panel(self,col,row,series,ticks,limits,highlight):
        lo,hi,yt=limits
        left=102+col*721
        right=left+586
        top=TOP+row*STEP
        bottom=top+H
        x=lambda t:left+(right-left)*(t-ticks[0])/(ticks[-1]-ticks[0])
        y=lambda z:bottom-H*(z-lo)/(hi-lo)
        self.label(left-3,top-30,ROWS[row][0],20,INK,True)
        if row in (5,6):
            txt=['B 机左副翼','C 机右副翼'] if row==5 else ['副翼','升降舵']
            for (name,_,vals,color),xend,text in zip(series,[right-138,right],txt):
                if row==6:text+=f' {vals.min():.0f} μs'
                self.label(xend,top-30,text,17,color,True,'rm')
        elif row in (0,1,2,4):
            mx=max(abs(z).max() for k,_,z,_ in series if k not in CMD)
            self.label(right,top-30,('最高 ' if row==4 else '最大绝对值 ')+f'{mx:.2f}',17,MUTED,False,'rm')
        if highlight:
            self.pen.rectangle((round(S*x(4.9)),S*top,round(S*x(5.9)),S*bottom),fill='#fef2d9')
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

def pair(target,runs,is_zoom):
    if is_zoom:
        plot=Plot('大指令反向　/　滚转 ±8°','第 5 秒由 +8° 反向至 −8°，左侧浅色区对应右侧放大时段。',
                  [('完整机动','0～18 s'),('反向附近','4.9～5.9 s')])
        axes=[np.arange(0,19,3),np.linspace(4.9,5.9,6)]
    else:
        plot=Plot('滚转 ±5°　/　两种空速下的完整响应','名义滚转指令为 +5°、−5°、0°。两侧工况的油门与俯仰指令不同。',
                  [('常规阶跃','0～12 s　·　油门固定 0.30'),('升速后阶跃','0～30 s　·　18 s 开始滚转')])
        axes=[np.arange(0,13,2),np.arange(0,31,3)]
    for i,(_,lines) in enumerate(ROWS):
        cols=[]
        for run,ticks in zip(runs,axes):
            curves=[]
            for key,color in lines:
                t=run['t' if len(run[key])==len(run['t']) else 'ti']
                mask=(t>=ticks[0]-1e-8)&(t<=ticks[-1]+1e-8)
                curves.append((key,t[mask],run[key][mask],color))
            cols.append(curves)
        for j,traces in enumerate(cols):
            vals=[z for s in (cols if not is_zoom else [traces]) for _,_,z,_ in s]
            plot.panel(j,i,traces,axes[j],scale(vals,i==6),is_zoom and j==0)
    plot.save(target)

def main(root,out):
    out.mkdir(parents=True,exist_ok=True)
    def get(case):return load(root/case/'original',DURATION[case])
    pair(out/'roll.png',[get('train'),get('roll20')],False)
    challenge=get('challenge')
    pair(out/'challenge.png',[challenge,challenge],True)

if __name__=='__main__':main(*map(Path,sys.argv[1:]))
