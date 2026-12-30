"""Make the timing comparison from archived CSV files using only Python and NumPy."""
from pathlib import Path
import sys
import numpy as np

ROOT = Path(__file__).resolve().parents[3]/'results/tuning'
NAVY, TEAL, BLUE, RED, GOLD, VIOLET = '#15374b','#008375','#2166ad','#bf3f28','#a56c06','#6f55a6'

def render(root):
    def load(mode, profile='dec_seg'):
        return np.loadtxt(root/mode/'speed'/profile/'response.csv',delimiter=',',skiprows=1)
    base, hold, delay, legacy = (load(s) for s in ('','delay10hold','delay30','delay20hold'))
    candidate=load('delay20hold','pid9')
    source=[f'<svg xmlns="http://www.w3.org/2000/svg" width="1120" height="900" viewBox="0 0 1120 900">',
            '<rect width="100%" height="100%" fill="#fff"/>',
            '<g font-family="Microsoft YaHei, Noto Sans CJK SC, sans-serif" font-size="16" fill="'+NAVY+'">']
    add=source.append
    def label(x,y,s,color=NAVY,size=16,align='start',weight=400):
        add(f'<text x="{x}" y="{y}" font-size="{size}" font-weight="{weight}" text-anchor="{align}" fill="{color}">{s}</text>')
    def curve(x,y,color,width=2,dash=''):
        pts=' '.join(f'{u:.2f},{v:.2f}' for u,v in zip(x,y))
        add(f'<polyline fill="none" points="{pts}" stroke="{color}" stroke-width="{width}" stroke-linejoin="round" stroke-dasharray="{dash or "none"}"/>')
    def key(x,y,s,c,dash=''):
        curve([x,x+36],[y-5]*2,c,3,dash)
        label(x+46,y,s,c)
    def axes(top,height,lo,hi,ticks,xticks,log=False):
        def x(t):return 90+(t-xticks[0])*988/(xticks[-1]-xticks[0])
        def y(v):
            if log:v=np.log10(np.maximum(v,10.**lo))
            return top+height*(hi-v)/(hi-lo)
        for tick in ticks:
            curve([90,1078],[y(tick)]*2,'#d3e0e4',1)
            label(74,y(tick)+5,f'{tick:g}',align='end')
        for tick in xticks:
            curve([x(tick)]*2,[top,top+height],'#e0e9ed',1)
            label(x(tick),top+height+23,f'{tick:g}',align='middle')
        return x,y
    label(22,36,'三机升速试验  |  舵面更新周期与固定延迟的影响',size=25,weight=700)
    label(22,67,'滚转指令 0°，俯仰指令 3°。各组使用相同油门阶梯，30 s 开始收油。',size=17)
    label(22,110,'A  中机空速 (m/s)',size=18,weight=700)
    label(1078,110,'12 月 23 日分段 PID，30 ms 固定延迟',align='end')
    x,y=axes(127,116,9,29,[10,15,20,25],np.arange(0,43,6))
    curve(x(delay[::25,0]),y(delay[::25,10]),NAVY,2.6)
    label(22,315,'B  三机中最大的俯仰角速度标准差 (°/s)，每秒一窗，对数刻度',size=18,weight=700)
    groups=[(base,BLUE,'10 ms',''),(hold,GOLD,'10 ms + 50 Hz','5 4'),
            (delay,RED,'30 ms',''),(legacy,VIOLET,'20 ms + 50 Hz','9 5'),
            (candidate,TEAL,'20 ms + 50 Hz，PID9','')]
    for xx,(_,c,name,d) in zip((85,234,453,610,847),groups): key(xx,351,name,c,d)
    x,y=axes(373,202,-2,3,[.01,.1,1,10,100,1000],np.arange(0,43,6),True)
    for z,c,name,d in groups:
        q=z[:,7:10].reshape(42,500,3).std(1).max(1)
        curve(x(np.arange(42)+.5),y(q),c,2.6,d)
    label(1078,622,'仿真时间 (s)',align='end')
    label(22,654,'C  30 ms 固定延迟下三机俯仰角 (°)，局部放大',size=18,weight=700)
    for i,c in enumerate((NAVY,RED,BLUE)):key(760+110*i,654,'ABC'[i]+' 机',c)
    x,y=axes(676,152,-9,15,[-6,0,6,12],np.linspace(28,28.8,9))
    win=delay[14000:14401,:]
    for i,c in enumerate((NAVY,RED,BLUE)):curve(x(win[:,0]),y(win[:,i+1]),c,2.1)
    label(1078,880,'仿真时间 (s)',align='end')
    add('</g></svg>')
    (root/'timing.svg').write_text('\n'.join(source),encoding='utf8')

if __name__=='__main__':
    render(Path(sys.argv[1]) if len(sys.argv)>1 else ROOT)
