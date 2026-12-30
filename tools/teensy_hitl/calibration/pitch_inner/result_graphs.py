"""Regenerate the report's vector charts from archived logs. Requires NumPy only."""
import csv
from pathlib import Path
from xml.sax.saxutils import escape
from functools import lru_cache
import numpy as np

BASE = Path(__file__).resolve().parents[4]
RED,TEAL,BLUE,GOLD,PURPLE,NAVY,FAINT = '#c14827','#007c74','#215cad','#a66a00','#794da5','#14364a','#d7e3e8'

class Figure:
    def __init__(self,title,note,height=710):
        self.height=height
        self.buf=[f'<svg xmlns="http://www.w3.org/2000/svg" width="1120" height="{height}" viewBox="0 0 1120 {height}">',
            '<rect width="100%" height="100%" fill="white"/>',
            '<g font-family="Microsoft YaHei, Noto Sans CJK SC, sans-serif" fill="'+NAVY+'">']
        self.txt(28,41,title,25,bold=True)
        self.txt(28,74,note,17,c='#445f70')
    def txt(self,x,y,t,size=16,c=NAVY,anchor='start',bold=False):
        self.buf.append(f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" fill="{c}" text-anchor="{anchor}" font-weight="{700 if bold else 400}">{escape(str(t))}</text>')
    def line(self,x,y,c=FAINT,w=1,dash='none'):
        pts=' '.join(f'{i:.2f},{j:.2f}' for i,j in zip(x,y))
        self.buf.append(f'<polyline points="{pts}" stroke="{c}" stroke-width="{w}" stroke-linecap="round" stroke-linejoin="round" stroke-dasharray="{dash}" fill="none"/>')
    def key(self,x,y,label,c,dash='none'):
        self.line([x,x+34],[y-5]*2,c,3,dash)
        self.txt(x+43,y,label,16,c=c,bold=True)
    def axes(self,top,h,heading,xticks,ylim,yticks,left=91,right=1074,log=False):
        self.txt(left-2,top-19,heading,18,bold=True)
        X=lambda t:left+(np.asarray(t)-xticks[0])*(right-left)/(xticks[-1]-xticks[0])
        def Y(v):
            u=np.asarray(v)
            if log:u=np.log10(u)
            return top+h*(ylim[1]-u)/(ylim[1]-ylim[0])
        for v in yticks:
            self.line([left,right],[Y(v)]*2,'#a3b9c3' if v==0 else FAINT)
            self.txt(left-13,Y(v)+5,f'{v:g}',anchor='end')
        for x in xticks:
            self.line([X(x)]*2,[top,top+h],'#e2e9ed')
            self.txt(X(x),top+h+23,f'{x:g}',anchor='middle')
        def curve(t,v,c,dash='none',w=2.3,dots=False):
            t,v=np.array(t),np.array(v)
            ok=(t>=xticks[0]-1e-7)&(t<=xticks[-1]+1e-7)
            xx,yy=X(t[ok]),Y(v[ok])
            assert np.isfinite(yy).all() and len(yy)>1 and min(yy)>=top-0.1 and max(yy)<=top+h+.1,(heading,c,min(yy),max(yy),top,h)
            self.line(xx,yy,c,w,dash)
            if dots:
                for u,b in zip(xx,yy):
                    self.buf.append(f'<circle cx="{u:.1f}" cy="{b:.1f}" r="2.5" fill="{c}"/>')
        return curve,X,Y
    def finish(self,path,note='仿真时间 (s)'):
        self.txt(1080,self.height-15,note,16,anchor='end')
        self.buf.append('</g></svg>')
        path.write_text('\n'.join(self.buf),encoding='utf8')

def draw(base):
    directory=base/'figures'
    directory.mkdir(exist_ok=True)
    with (base/'tables/conditions.csv').open(encoding='utf-8-sig') as src:
        cases={int(row['编号']):row for row in csv.DictReader(src)}
    @lru_cache(None)
    def read(i,role='response'):
        p=base/cases[i]['数据文件']
        if role!='response':p=p.with_name(role+'.csv')
        return np.loadtxt(p,delimiter=',',skiprows=1)
    def chunks(i,n=500):
        return read(i).reshape(-1,n,15)
    def centers(i,n=500):
        return (np.arange(len(chunks(i,n)))+.5)*n/500
    def pp(i,n=500):
        return np.ptp(chunks(i,n)[:,:,1:4],axis=1).max(1)

    # Aligned time scales, independent clocks. Do not interpolate the real flight trace.
    fig=Figure('01    实飞与仿真中的两侧反向俯仰','三行共用纵轴，分别截取 0.8 秒。实飞保留各机采样时刻，行间未做相位对齐。',825)
    for k,(c,b) in enumerate(zip((NAVY,RED,BLUE),'ABC')):fig.key(770+k*109,116,b+' 机',c)
    with (base/'flight/q_490_492.csv').open(encoding='utf8') as f: obs=list(csv.DictReader(f))
    for j,(i,start,title) in enumerate([(None,490,'11 月 20 日实飞，490 s 起'),(77,12,'77 号，30 ms 固定延迟，12 s 起'),(88,14.6,'88 号，20 ms 加 50 Hz 保持，14.6 s 起')]):
        curve,_,_=fig.axes(133+218*j,139,title+'　q (°/s)',np.arange(9)/10,(-295,295),[-200,-100,0,100,200])
        for k,(c,b) in enumerate(zip((NAVY,RED,BLUE),'ABC')):
            if i is None:
                t,q=np.array([[float(s['time_s']),float(s['q_deg_per_s'])] for s in obs if s['board']==b]).T
            else:
                t,q=read(i)[:,0],read(i)[:,7+k]
            curve(t-start,q,c,w=2,dots=i is None)
    fig.finish(directory/'flight.svg','各自窗口内的时间 (s)')

    fig=Figure('02    恢复比例增益后，振荡提前出现','分段滚转 PID，升降舵纯延迟 30 ms。同一条 42 秒升速轨迹，取前 26 秒观察振幅增长。',732)
    groups=[(82,'82  柔性降参',TEAL,'none'),(84,'84  恢复 Ki 和 C 机 Kff',BLUE,'6 5'),(85,'85  恢复全部内环',RED,'none'),(86,'86  仅恢复 Kp',PURPLE,'8 5')]
    for x,(_,label,c,d) in zip((90,326,631,875),groups):fig.key(x,116,label,c,d)
    curve,X,Y=fig.axes(182,200,'每 0.5 s 内最大的单机俯仰角峰峰值 (°)，对数刻度',np.arange(0,27,2),(-2.35,1.55),[.01,.1,1,10],log=True)
    for i,_,c,d in groups:curve(centers(i,250),pp(i,250),c,d)
    curve,X,Y=fig.axes(480,177,'每 0.5 s 内升降舵 PWM 最小余量 (μs)，零表示触及端点',np.arange(0,27,2),(-8,228),[0,50,100,150,200])
    for i,_,c,d in groups:curve(centers(i,250),chunks(i,250)[:,:,13].min(1),c,d)
    fig.finish(directory/'gain.svg')

    fig=Figure('03    同一组增益下，时序改变了振幅与振型','上图为柔性降参全程。下图换回刚性内环，截取两个时序各 0.6 秒，观察 A、B、C 的相对运动。',708)
    groups=[(32,'32  10 ms',TEAL,'none'),(93,'93  10 ms + 50 Hz',BLUE,'6 4'),(82,'82  30 ms',RED,'none'),(89,'89  20 ms + 50 Hz',PURPLE,'7 4')]
    for x,(_,label,c,d) in zip((89,310,598,822),groups):fig.key(x,113,label,c,d)
    curve,_,_=fig.axes(178,170,'每秒最大单机俯仰角峰峰值 (°)，对数刻度',np.arange(0,43,6),(-2.5,1.5),[.01,.1,1,10],log=True)
    for i,_,c,d in groups:curve(centers(i),pp(i),c,d)
    for k,(c,b) in enumerate(zip((NAVY,RED,BLUE),'ABC')):fig.key(742+k*110,413,b+' 机',c)
    for j,(i,t0,label) in enumerate([(85,14,'85 号，30 ms，B 与 C 反向'),(42,28,'42 号，10 ms，B/C 重合且与 A 反向')]):
        curve,_,_=fig.axes(466,165,label+'　俯仰角 (°)',np.arange(7)/10+t0,(-5,11),[-3,0,3,6,9],left=90+523*j,right=552+523*j)
        for k,c in enumerate((NAVY,RED,BLUE)):curve(read(i)[:,0],read(i)[:,1+k],c,w=2.15)
    fig.finish(directory/'timing.svg')

    fig=Figure('04    比较分段 PID 的大指令跟踪与高速余量','上两行是同一次 18 秒机动，下行为独立的 42 秒升速。俯仰曲线为三机平均姿态。',855)
    for x,label,c,d in [(89,'指令',NAVY,'6 4'),(290,'15 / 32  原分段',BLUE,'none'),(604,'19 / 39  PID7',RED,'none'),(864,'20 / 41  PID9',TEAL,'none')]:fig.key(x,115,label,c,d)
    for j,title in enumerate(['整机滚转角 (°)','三机平均俯仰角 (°)','每秒副翼 PWM 最小余量 (μs)，零表示触及端点']):
        curve,X,Y=fig.axes(178+222*j,143,title,np.arange(0,19,2) if j<2 else np.arange(0,43,6),[(-11,11),(1,7),(-8,168)][j],[[-8,-4,0,4,8],[2,3,4,5,6],[0,50,100,150]][j])
        if j<2:
            t=read(15,'tracking')
            for i,c in [(15,BLUE),(19,RED),(20,TEAL)]:
                v=read(i,'tracking')[:,2] if j==0 else read(i)[::10,1:4].mean(1)
                curve(t[:,0],v,c,w=2.5)
            curve(t[:,0],t[:,1+2*j],NAVY,'6 4',1.7)
        else:
            for i,c in [(32,BLUE),(39,RED),(41,TEAL)]:curve(centers(i),chunks(i)[:,:,12].min(1),c)
    fig.finish(directory/'pid.svg')

    fig=Figure('05    原始增量、统一增益与分解增益','12 秒空速闭环双阶跃。中、下两行放大最后 2 秒，注意纵轴量程不同。',839)
    for x,label,c in [(90,'01  等效 PID',NAVY),(337,'02  原始增量',RED),(594,'03  统一增益',BLUE),(853,'04  分解增益',TEAL)]:fig.key(x,113,label,c)
    curve,_,_=fig.axes(178,138,'关闭 IBS 本地阻尼，整机滚转角 (°)',np.arange(0,13),(-6,6),[-5,0,5])
    y=read(1,'roll_traces')
    for k,c in enumerate((NAVY,RED,BLUE,TEAL)):curve(y[:,0],y[:,k+2],c,'6 4' if k==3 else 'none',2.2)
    curve,_,_=fig.axes(399,132,'原始增量，反相滚转角速度 (°/s)',np.linspace(10,12,11),(-57,57),[-50,-25,0,25,50])
    fig.key(635,380,'02  阻尼关',RED)
    fig.key(871,380,'05  阻尼开',PURPLE,'6 4')
    for i,c,d in [(2,RED,'none'),(5,PURPLE,'6 4')]:curve(read(i)[:,0],read(i)[:,4],c,d,w=2)
    curve,_,_=fig.axes(621,145,'降低增益、阻尼关，反相滚转角速度 (°/s)',np.linspace(10,12,11),(-.163,.163),[-.15,-.075,0,.075,.15])
    fig.key(635,602,'03  统一增益',BLUE)
    fig.key(871,602,'04  分解增益',TEAL)
    for i,c in [(3,BLUE),(4,TEAL)]:curve(read(i)[:,0],read(i)[:,4],c,w=2)
    fig.finish(directory/'allocation.svg')

    fig=Figure('06    副翼没有触限，仍可能有明显振荡','42 秒升速。反相增益固定为 0.10，俯仰使用同一套 INDI。图例标注编号和同相增益。',744)
    groups=[(35,'35   0.42',RED),(38,'38   0.32',PURPLE),(37,'37   0.25',BLUE),(36,'36   0.20',TEAL)]
    for x,(_,label,c) in zip((90,349,619,886),groups):fig.key(x,115,label,c)
    curve,X,Y=fig.axes(176,196,'各机滚转角速度 p 的最大标准差 (°/s)，每秒一窗，对数刻度',np.arange(0,43,6),(-2.2,2.38),[.01,.1,1,10,100],log=True)
    fig.line([X(12),X(38)],[Y(2)]*2,NAVY,1.5,'6 4')
    fig.txt(X(12)-10,Y(2)+5,'筛选值 2',16,anchor='end')
    for i,_,c in groups:curve(centers(i),chunks(i)[:,:,4:7].std(1).max(1),c,dots=True)
    curve,_,_=fig.axes(471,192,'每秒副翼 PWM 最小余量 (μs)',np.arange(0,43,6),(-8,201),[0,50,100,150,200])
    for i,_,c in groups:curve(centers(i),chunks(i)[:,:,12].min(1),c,dots=True)
    fig.finish(directory/'highspeed.svg')

    fig=Figure('07    先替换滚转，再替换俯仰','26 秒联合工况。第一行看完整滚转，后两行分别放大第一次滚转阶跃和俯仰阶跃。',845)
    for x,label,c,d in [(90,'指令',NAVY,'5 4'),(256,'29  分段 PID9',BLUE,'none'),(519,'23  IBS + PID9',RED,'none'),(825,'26  IBS + INDI',TEAL,'6 4')]:fig.key(x,116,label,c,d)
    for j,(title,xticks,ylim,yticks) in enumerate([
        ('整机滚转角 (°)，23、26 号曲线几乎重合',np.arange(0,27,2),(-6,6),[-5,0,5]),
        ('滚转指令上升段 (°)',np.arange(.8,3.21,.2),(-.5,6),[0,1,2,3,4,5]),
        ('三机平均俯仰角 (°)',np.arange(16.5,23.51,.5),(2.35,5.5),[2.5,3,3.5,4,4.5,5])]):
        curve,_,_=fig.axes(178+j*220,137,title,xticks,ylim,yticks)
        tr=read(29,'tracking')
        for i,c,d in [(29,BLUE,'none'),(23,RED,'none'),(26,TEAL,'6 4')]:
            v=read(i,'tracking')[:,2] if j<2 else read(i)[::10,1:4].mean(1)
            curve(tr[:,0],v,c,d,2.5)
        curve(tr[:,0],tr[:,1 if j<2 else 3],NAVY,'5 4',1.8)
    fig.finish(directory/'combined.svg')

if __name__=='__main__':
    import sys
    draw(Path(sys.argv[1]) if len(sys.argv)>1 else BASE)
