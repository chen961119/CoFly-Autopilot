"""SVG illustration of the near-speed comparison, directly from 500 Hz SIL outputs."""
from pathlib import Path
import numpy as np
NAVY,TEAL,RED,BLUE,GREY='#12354b','#00776c','#bc4323','#2458a4','#d8e3e8'
def plot(base):
    d=base/'records/delay30/near'
    x,y=[np.loadtxt(d/n/'response.csv',delimiter=',',skiprows=1) for n in ('rig_inner','flex_inner')]
    w=['<svg xmlns="http://www.w3.org/2000/svg" width="1100" height="712" viewBox="0 0 1100 712">',
        '<rect width="100%" height="100%" fill="#fff"/>',
        '<g font-family="Microsoft YaHei, sans-serif" fill="'+NAVY+'">']
    def curve(t,v,c,l=2,dash='none'):
        pts=' '.join(f'{a:.2f},{b:.2f}' for a,b in zip(t,v))
        w.append(f'<polyline points="{pts}" stroke="{c}" stroke-width="{l}" stroke-dasharray="{dash}" fill="none"/>')
    def txt(a,b,label,size=16,align='start',col=NAVY,bold=400):
        w.append(f'<text x="{a}" y="{b}" text-anchor="{align}" font-size="{size}" font-weight="{bold}" fill="{col}">{label}</text>')
    def axes(top,h,limits,ticks,xticks):
        X=lambda u:88+970*(u-xticks[0])/(xticks[-1]-xticks[0])
        Y=lambda v:top+h*(limits[1]-v)/(limits[1]-limits[0])
        for k in ticks:
            curve([88,1058],[Y(k)]*2,GREY,1)
            txt(74,Y(k)+6,f'{k:g}',align='end')
        for k in xticks:
            curve([X(k)]*2,[top,top+h],GREY,1)
            txt(X(k),top+h+24,f'{k:g}',align='middle')
        return X,Y
    def key(a,b,c,name,style='none'):
        curve([a,a+38],[b-5]*2,c,3,style)
        txt(a+48,b,name,16,col=c)
    txt(24,32,'同一柔性三机对象     /     升降舵固定延迟 30 ms     /     分段滚转 PID',21,bold=700)
    txt(24,74,'A  中机空速 (m/s)',18,bold=700)
    key(692,74,RED,'刚性内环')
    key(876,74,TEAL,'柔性降参','7 4')
    X,Y=axes(92,109,(9.6,16),[10,12,14,15],np.arange(0,16,2))
    for a,c,l in [(x,RED,'none'),(y,TEAL,'7 4')]:
        curve(X(a[:7001:10,0]),Y(a[:7001:10,10]),c,2.6,l)
    txt(24,268,'B  每 0.5 s 内三机中最大的俯仰角峰峰值 (°)',18,bold=700)
    X,Y=axes(285,133,(-.5,11),[0,2,4,6,8,10],np.arange(0,16,2))
    for a,c,l in [(x,RED,'none'),(y,TEAL,'7 4')]:
        pp=np.ptp(a[:7000,1:4].reshape(28,250,3),axis=1).max(axis=1)
        curve(X(np.arange(28)*.5+.25),Y(pp),c,3,l)
    xx=X(10.472)
    curve([xx]*2,[286,417],NAVY,1.7,'4 3')
    txt(xx-12,308,'10.472 s 首次升降舵指令触限',15,'end')
    txt(1060,461,'时间 (s)',align='end')
    txt(24,504,'C  刚性内环，局部俯仰角 (°)',18,bold=700)
    for i,c in enumerate((NAVY,RED,BLUE)):key(705+121*i,504,c,'ABC'[i]+' 机')
    X,Y=axes(523,124,(-3.5,9.5),[-2,0,3,6,8],np.linspace(12,12.8,9))
    for i,c in enumerate((NAVY,RED,BLUE)):curve(X(x[6000:6401,0]),Y(x[6000:6401,i+1]),c,2.15)
    txt(1060,698,'时间 (s)',align='end')
    w.append('</g></svg>')
    (base/'near.svg').write_text('\n'.join(w),encoding='utf8')
if __name__=='__main__':
    plot(Path(__file__).resolve().parents[4])
