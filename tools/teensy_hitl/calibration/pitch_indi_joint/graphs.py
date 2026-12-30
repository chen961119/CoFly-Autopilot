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

def ablation(root):
    p=Page('改变末端低通，振荡如何变化','A 机。每行对应一种设置，左列为全程俯仰角，右列为最后 0.5 s 的角速度。各行纵轴独立标度。',['实际响应'],rows=5,note='统一 Kq = 28，参考舵效 −275.768，低速直通油门 0.23。右图标注最后 1 s 的 A 机角速度标准差。')
    for i,(tag,title) in enumerate([('lp4','4 Hz'),('prev','原 6 Hz'),('lp12','12 Hz'),('noLP','直接关闭'),('m0','匹配滤波后关闭')]):
        s=load(root/'records/band'/tag);l=sl(6.5,7)
        p.sub(0,i,s['t'],[s['theta'][:,0]],title+'　/　俯仰角 (°)',s['target'])
        p.sub(1,i,s['t'][l],[s['q'][l,0]],'角速度 (°/s)　　σ = %.3f °/s'%s['q'][-500:,0].std())
    p.save(root/'overview/filters.png')
    for sc in ['rate','slow','highStep']:
        if sc=='rate':continue
        p=Page('不同控制器的起动差异　/　'+CASES[sc][0],'同一解码俯仰指令。左列显示 A 机阶跃后前 0.2 s，右列显示阶跃前后 1.2 s。',['固定 PID','上轮 INDI','匹配 28','匹配 36'],rows=4,note='PID 命令按 ±20° 归一化换算。下偏为正。升降舵实际偏角相对初始配平。')
        z=[load(root/'records'/sc/tag) for tag in ('pid','prev','p28','p36')]
        h=6 if sc=='slow' else 20
        for j,l in enumerate((sl(h,h+.2),sl(h-.1,h+1.1))):
            for i,(key,txt) in enumerate([('u','升降舵命令 (°)'),('de','升降舵实际偏角 (°)'),('qf','角速度反馈 (°/s)'),('theta','俯仰角 (°)')]):
                p.sub(j,i,z[0]['t'][l],[b[key][l,0] for b in z],txt,z[0]['target'][l] if key=='theta' else None)
        p.save(root/'overview'/('start_'+sc+'.png'))
def draw(root):
    tag=json.loads((root/'study.json').read_text(encoding='utf8'))['choice']
    out=root/'overview';out.mkdir(exist_ok=True,parents=True)
    ablation(root)
    for sc,(title,T,_,plan) in CASES.items():
        if sc in ('band','longSlow','hard','soft'):continue
        tags=['pid','prev','p28','p36'] if sc!='probe' else ['prev','p28','p36']
        names=['固定 PID','上轮 INDI','匹配 28','匹配 36'] if sc!='probe' else ['上轮 INDI','匹配 28','匹配 36']
        dirs=[root/'records'/sc/x for x in tags]
        if not tag or not all((d/'air_3.bin').exists() for d in dirs):continue
        r=[load(d) for d in dirs];t=r[0]['t']
        p=Page(title+'　/　全程对比',f'三机均从 10 m/s 开始，时长 {T} s。每列对应一架飞机，同一行使用相同纵轴。',names,rows=5)
        for i,(key,txt) in enumerate([('theta','俯仰角 (°)'),('q','角速度 q (°/s)'),('a','角加速度反馈 (°/s²)'),('de','升降舵 (°)'),('speed','空速 (m/s)')]):
            target=r[0]['target'] if key=='theta' else None
            values=[z[key] for z in r]+([target] if target is not None else [])
            scale=axes(min(z.min() for z in values),max(z.max() for z in values))
            for b in range(3):p.sub(b,i,t,[z[key][:,b] for z in r],'ABC'[b]+' 机　'+txt,target,3,scale)
        p.save(out/(sc+'.png'))
        if sc in ['probe','rate','slow','highStep','hold20']:
            desc={'probe':'±45 °/s² 直接角加速度脉冲，左右两列分别为低、高速。','rate':'绕开角度环，直接给定 +5、−5、0 °/s，各保持 0.5 s。左右分别为低、高速。','slow':'低速，左列抬头，右列回落。','highStep':'升速后，左列抬头，右列回落。','hold20':'取 29–30 s。左列为俯仰角，右列为模型角速度。'}[sc]
            p=Page(title+'　/　局部对比',desc,names)
            for col in [0,1]:
                a0,b0={'probe':[(2,2.64),(15,15.64)],'rate':[(4,5.5),(17,18.5)],'slow':[(5.9,7.4),(9.9,11.4)],'highStep':[(19.9,21.4),(23.9,25.4)],'hold20':[(29,30),(29,30)]}[sc][col]
                v=sl(a0,b0);key={'probe':'a','rate':'qf','hold20':'q' if col else 'theta'}.get(sc,'theta')
                units={'a':'角加速度反馈 (°/s²)','qf':'角速度反馈 (°/s)','q':'角速度 q (°/s)','theta':'俯仰角 (°)'}[key]
                for i in range(3):
                    ref=r[0]['ar'][v,i] if key=='a' else (r[0]['qr'][v,i] if key=='qf' else (r[0]['target'][v] if key=='theta' else None))
                    p.sub(col,i,t[v],[z[key][v,i] for z in r],'ABC'[i]+' 机　'+units,ref)
            p.save(out/(sc+'_detail.png'))
if __name__=='__main__':draw(Path(sys.argv[1]))
