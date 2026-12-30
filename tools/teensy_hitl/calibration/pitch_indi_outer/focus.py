"""Native 500 Hz pitch response and hold spectra. No display smoothing."""
from pathlib import Path
import sys
import numpy as np
from PIL import Image,ImageDraw
from plot import Chart, S, WIDTH, INK, MUTED, COLORS, load, CASES, axes
from analyse import rows,CASES
TAGS=('pid','p3','p5')
NAMES=('固定 PID','INDI  P = 3','INDI  P = 5')

def page(title,subtitle,foot):
    p=Chart.__new__(Chart)
    p.height=1018
    p.image=Image.new('RGB',(S*WIDTH,S*p.height),'white')
    p.pen=ImageDraw.Draw(p.image)
    p.text(34,38,title,29,INK,True)
    p.text(WIDTH-34,38,'三机柔性 SIL    /    500 Hz',21,INK,True,'rm')
    p.text(34,82,subtitle,19,MUTED)
    p.pen.rectangle((25*S,107*S,(WIDTH-25)*S,159*S),fill='#eef4f7')
    for j,name in enumerate(NAMES):
        a=64+336*j
        p.line(a,133,a+50,133,COLORS[j],4)
        p.text(a+65,133,name,20,COLORS[j],True)
    p.text(34,989,foot,17,MUTED)
    return p

def panel(p,row,col,x,y,ticks,ylim,caption,band=False):
    l=97+col*685
    r=l+581
    top=225+row*255
    bot=top+180
    x0,x1=ticks[0],ticks[-1]
    lo,hi,ys=ylim
    X=lambda v:l+(r-l)*(v-x0)/(x1-x0)
    Y=lambda v:bot-(bot-top)*(v-lo)/(hi-lo)
    p.text(l,top-34,caption,19,INK,True)
    if band:
        p.pen.rectangle((S*l,round(Y(105)*S),S*r,round(Y(95)*S)),fill='#e7f1e4')
    for t in ticks:
        p.line(X(t),top,X(t),bot,'#dde7eb')
        p.text(X(t),bot+20,f'{t:g}',16,MUTED,False,'mm')
    for t in ys:
        p.line(l,Y(t),r,Y(t),'#b5c8cf' if abs(t)<1e-9 else '#dce5ea')
        p.text(l-10,Y(t),f'{t:g}',16,MUTED,False,'rm')
    p.line(l,top,l,bot,'#a4b5be')
    p.line(l,bot,r,bot,'#a4b5be')
    if band:
        for px in range(l,r-6,11):p.line(px,Y(90),px+6,Y(90),INK,1.1)
    for i,values in enumerate(y):
        keep=(x>=x0-1e-9)&(x<=x1+1e-9)
        val=values[keep]
        assert val.max()<hi+1e-6 and val.min()>lo-1e-6
        pts=list(zip(np.rint(S*X(x[keep])).astype(int).tolist(),np.rint(S*Y(val)).astype(int).tolist()))
        p.pen.line(pts,fill=COLORS[i],width=round(S*(1.55 if not band else 2)))

def stair(root,sc):
    steps=rows(root/'tables/steps.csv')
    data=[load(root/'records'/sc/k,CASES[sc][1]) for k in TAGS]
    p=page('三机俯仰阶跃  /  '+CASES[sc][0],'每架飞机各占一行。左列抬头，右列回落。两种方向均以变化前指令为 0%，变化后指令为 100%。',
           '横轴为阶跃后的时间，单位 ms。虚线为 90%，浅绿区域为目标 ±5% 误差带。三机坐标范围相同。')
    p.text(1355,133,'响应进度 (%)',18,INK,True,'rm')
    result=[]
    for j,t in enumerate(CASES[sc][2]):
        for i,b in enumerate('ABC'):
            rec=[next(d for d in steps if d['scenario']==sc and d['board']==b and int(d['start'])==t and d['profile']==tag) for tag in TAGS]
            init=float(rec[0]['initial'])
            change=float(rec[0]['goal'])-init
            v=[(run['theta_'+str(i+1)][500*t:500*t+501]-init)*100/change for run in data]
            result.append((j,i,v,b,'抬头' if j==0 else '回落',t))
    vals=np.array([x[2] for x in result])
    bounds=(min(-8,vals.min()-3),max(111,vals.max()+3),[0,20,40,60,80,100])
    for j,i,v,b,name,t in result:
        panel(p,i,j,np.arange(501)*2,v,np.arange(0,1001,200),bounds,f'{b} 机    {name}    /    {t} s',True)
    p.save(root/'overview'/('step_'+sc+'.png'))

def hold(root):
    sc='speed20'
    runs=[load(root/'records'/sc/k,42) for k in TAGS]
    p=page('高速驻留  /  俯仰角速度与频谱','左列取收油前 0.6 s 的原始 q，右列取 18–30 s 整段的单边幅值谱。各列三机同尺度。','时间单位 s，频率单位 Hz。去均值后加 Hann 窗，按窗总和归一化，频率分辨率 0.083 Hz。表格中保留到 250 Hz。')
    p.text(1355,133,'幅值 (°/s)',18,INK,True,'rm')
    y=np.array([[r['q_'+str(i+1)][9000:15000] for r in runs] for i in range(3)])
    win=np.hanning(y.shape[-1])
    spec=abs(np.fft.rfft((y-y.mean(-1,keepdims=True))*win,axis=-1))/win.sum()
    spec[:,:,1:-1]*=2
    f=np.fft.rfftfreq(len(win),1/500)
    tbl={'hz':f}
    for i,b in enumerate('ABC'):
        for j,tag in enumerate(TAGS):tbl[b+'_'+tag]=spec[i,j]
    np.savetxt(root/'tables/spectrum.csv',np.column_stack(list(tbl.values())),header=','.join(tbl),comments='',delimiter=',',fmt='%.12g')
    ys=axes(y[:,:,-300:].min(),y[:,:,-300:].max())
    hi=spec[:,:,f<=25].max()*1.1
    for i,b in enumerate('ABC'):
        panel(p,i,0,runs[0]['ti'][14700:15000],y[i,:,-300:],np.linspace(29.4,30,7),ys,f'{b} 机    q (°/s)    /    时间 (s)')
        panel(p,i,1,f,spec[i],np.arange(0,26,5),(0,hi,np.linspace(0,np.floor(hi*20)/20,4).round(2)),f'{b} 机    q 谱幅值 (°/s)    /    频率 (Hz)')
    p.save(root/'overview'/'spectrum.png')

def build(root):
    (root/'overview').mkdir(exist_ok=True)
    for sc in ('pitchHigh','pitchOnly','speed20'):
        if (root/'records'/sc/'p5'/'indi.csv').is_file():
            if sc=='speed20':hold(root)
            else:stair(root,sc)
if __name__=='__main__':build(Path(sys.argv[1]))
