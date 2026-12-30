"""Show native 500 Hz loop signals, including boundaries and three aircraft."""
import numpy as np, sys, json
from pathlib import Path
from PIL import Image, ImageDraw
from plot import Chart, WIDTH, S, COLORS, INK, MUTED, axes
from profiles import TRIALS
from measure import load, sl
from conditions import CASES

class Page(Chart):
    def __init__(self,title,desc,chosen,ref=True):
        self.height=1080
        self.image=Image.new('RGB',(S*WIDTH,S*self.height),'white')
        self.pen=ImageDraw.Draw(self.image)
        self.text(35,36,title,29,INK,True)
        self.text(WIDTH-36,36,'三机柔性 SIL　 /　 500 Hz',21,INK,True,'rm')
        self.text(35,79,desc,19,MUTED)
        self.pen.rectangle((30*S,105*S,(WIDTH-29)*S,153*S),fill='#edf4f7')
        for i,(tag,txt) in enumerate(zip(('base',chosen),('调整前','调整后'))):
            q,a,f=TRIALS[tag];x=59+525*i
            self.line(x,129,x+50,129,COLORS[i],4)
            self.text(x+66,129,f'{txt}    Kq {q}    Kα {a:g}    低通 {f} Hz',21,COLORS[i],True)
        if ref:
            for i in range(5):self.line(1135+13*i,129,1142+13*i,129,INK,2)
            self.text(1210,129,'测试指令',20,INK,True)
        self.text(WIDTH-37,1050,'仿真时间 (s)',18,INK,True,'rm')
        self.text(35,1050,'原始采样点按时间连接，未平滑。q 为飞控角速度反馈，角加速度为飞控实测反馈。',17,MUTED)
    def sub(self,col,row,t,ys,label,ref=None,scale=None,ncol=2):
        width=(WIDTH-22)/ncol
        left=93+col*width;right=width*(col+1)-17
        top=218+row*285;bottom=top+194
        self.text(left-47,top-33,label,20,INK,True)
        if scale is None:
            vals=ys if ref is None else ys+[ref]
            scale=axes(min(min(y) for y in vals),max(max(y) for y in vals))
        lo,hi,ticks=scale
        a,b=t[0],t[-1]+.002
        x=lambda v:left+(v-a)*(right-left)/(b-a)
        y=lambda v:bottom-(v-lo)*(bottom-top)/(hi-lo)
        for t0 in np.linspace(a,b,6 if ncol==2 else 5):
            self.line(x(t0),top,x(t0),bottom,'#dbe6ee')
            self.text(x(t0),bottom+19,f'{t0:.3f}'.rstrip('0').rstrip('.'),16,MUTED,False,'mm')
        for v in ticks:
            self.line(left,y(v),right,y(v),'#b0c6d0' if abs(v)<1e-10 else '#dce5e9')
            self.text(left-10,y(v),f'{v:.3f}'.rstrip('0').rstrip('.'),16,MUTED,False,'rm')
        for z,c in zip(ys,COLORS):
            self.pen.line(list(zip(x(t)*S,y(z)*S)),fill=c,width=round(1.7*S))
        if ref is not None:
            for k in range(0,len(t),max(2,len(t)//50)):
                idx=slice(k,k+max(2,len(t)//85))
                self.pen.line(list(zip(x(t[idx])*S,y(ref[idx])*S)),fill=INK,width=round(1.65*S))
            for k in np.flatnonzero(np.diff(ref)!=0):
                self.line(x(t[k]),y(ref[k]),x(t[k]),y(ref[k+1]),INK,1)

def draw(root):
    tag=json.loads((root/'study.json').read_text(encoding='utf8'))['choice']
    folder=root/'overview';folder.mkdir(exist_ok=True,parents=True)
    for sc in CASES:
        paths=[root/'records'/sc/t for t in ['base',tag]]
        if not all((p/'air_3.bin').exists() for p in paths):continue
        runs=[load(p) for p in paths]
        t=runs[0]['t']
        if sc=='probe':
            for key,ref,title,desc,units in [
                ('a','ar','角加速度单独跟踪','同一组三段脉冲，+45、−45、+45°/s²，持续 160、320、160 ms。左右分别为低速和高速。','°/s²'),
                ('qf','qr','俯仰角速度反向与回零','内环直接跟踪 +5、−5、0°/s，各保持 0.5 s。角加速度反馈保持闭环。','°/s')]:
                p=Page(title,desc,tag)
                for col,t0 in enumerate([2,15] if key=='a' else [4,17]):
                    v=sl(t0,t0+(.64 if key=='a' else 1.5))
                    data=[z[key][v] for z in runs];target=runs[0][ref][v,0]
                    scale=axes(min(target.min(),*(x.min() for x in data)),max(target.max(),*(x.max() for x in data)))
                    for i,b in enumerate('ABC'):
                        speed=runs[0]['speed'][t0*500,i]
                        p.sub(col,i,t[v],[x[:,i] for x in data],f'{b} 机　·　{speed:.2f} m/s　 ({units})',target,scale)
                p.save(folder/('acceleration.png' if key=='a' else 'rate.png'))
        if sc in ('hold20','slow','highStep'):
            stay=sc=='hold20'
            title=CASES[sc][0]+'　/　'+('定姿波动' if stay else '首次抬头')
            p=Page(title,'每列一架飞机。俯仰角为模型输出，下两行为飞控反馈。'+('选取收油前一秒。' if stay else '以实际解码目标计算超调。'),tag,not stay)
            v=sl(29,30) if stay else (sl(5.9,7.5) if sc=='slow' else sl(19.9,21.5))
            for row,(key,txt) in enumerate([('theta','俯仰角 (°)'),('qf','q (°/s)'),('a','角加速度 (°/s²)')]):
                data=[z[key][v] for z in runs]
                scale=axes(min(x.min() for x in data),max(x.max() for x in data))
                for i,b in enumerate('ABC'):
                    p.sub(i,row,t[v],[x[:,i] for x in data],b+' 机　'+txt,runs[0]['target'][v] if not stay and row==0 else None,scale,3)
            p.save(folder/(sc+'_zoom.png'))

if __name__=='__main__':draw(Path(sys.argv[1]))
