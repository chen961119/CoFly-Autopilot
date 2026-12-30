from pathlib import Path
import json,sys
import numpy as np
from PIL import Image,ImageDraw
from plot import Chart,axes,INK,MUTED,WIDTH,S
from measure import load,sl
from conditions import CASES
from profiles import TRIALS,LIMITS
C=('#2259ae','#d35818','#008064','#9243a9')
class Page(Chart):
    def __init__(self,title,desc,names,rows=3,note=None):
        self.height=225+rows*279+29;self.names=names
        self.image=Image.new('RGB',(S*WIDTH,S*self.height),'white')
        self.pen=ImageDraw.Draw(self.image)
        self.text(34,36,title,29,INK,True)
        self.text(WIDTH-36,36,'三机柔性 SIL　/　俯仰',22,INK,True,'rm')
        self.text(34,81,desc,19,MUTED)
        self.pen.rectangle((30*S,105*S,(WIDTH-29)*S,153*S),fill='#edf4f7')
        for i,txt in enumerate(names):
            x=54+i*(273 if len(names)>3 else 355 if len(names)>2 else 480)
            self.line(x,129,x+48,129,C[i],4)
            self.text(x+62,129,txt,21,C[i],True)
        for i in range(5):self.line(1145+13*i,129,1152+13*i,129,INK,2)
        self.text(1220,129,'目标值',20,INK,True)
        self.text(WIDTH-37,self.height-32,'仿真时间 (s)',18,INK,True,'rm')
        self.text(35,self.height-32,note or '飞控与模型按 500 Hz 记录。姿态指令按实际解码值显示。舵偏相对初始配平。',17,MUTED)
    def sub(self,col,row,t,ys,label,ref=None,ncol=2,scale=None):
        width=(WIDTH-26)/ncol
        left=91+col*width;right=width*(col+1)-16;top=218+row*279;bottom=top+190
        self.text(left-45,top-33,label,20,INK,True)
        vals=ys if ref is None else ys+[ref]
        lo,hi,ticks=scale or axes(min(v.min() for v in vals),max(v.max() for v in vals))
        first,last=t[0],t[-1]+.002
        x=lambda v:left+(v-first)*(right-left)/(last-first)
        y=lambda v:bottom-(v-lo)*(bottom-top)/(hi-lo)
        for t0 in np.linspace(first,last,6 if ncol==2 else 5):
            self.line(x(t0),top,x(t0),bottom,'#dbe6ee')
            self.text(x(t0),bottom+19,f'{t0:.3f}'.rstrip('0').rstrip('.'),16,MUTED,False,'mm')
        for v in ticks:
            self.line(left,y(v),right,y(v),'#b0c6d0' if abs(v)<1e-10 else '#dce5e9')
            self.text(left-8,y(v),f'{v:.3f}'.rstrip('0').rstrip('.'),16,MUTED,False,'rm')
        for a,c in zip(ys,C):
            self.pen.line(list(zip(x(t)*S,y(a)*S)),fill=c,width=round(1.65*S))
        if ref is not None:
            for n in range(0,len(t),max(2,len(t)//50)):
                ix=slice(n,n+max(2,len(t)//85))
                self.pen.line(list(zip(x(t[ix])*S,y(ref[ix])*S)),fill=INK,width=round(1.55*S))
            for n in np.where(np.diff(ref)!=0)[0]:self.line(x(t[n]),y(ref[n]),x(t[n]),y(ref[n+1]),INK,1)
