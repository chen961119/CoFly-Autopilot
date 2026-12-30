"""Whole roll tracks and corresponding directional overshoot windows."""
from overview import *
from analyse import records

def plot(root):
    steps=records(root/'tables/steps.csv')
    specs=[('train','常规 ±5°',4,12,2),('roll20','高速 ±5°',21,30,5),('challenge','大指令 ±8°',5,18,3)]
    out=root/'overview'
    out.mkdir(exist_ok=True,parents=True)
    height=1140
    im=Image.new('RGB',(1540*S,height*S),'white')
    pen=ImageDraw.Draw(im)
    def txt(x,y,t,size=19,color=INK,weight=False,anchor='lm'):
        pen.text((x*S,y*S),t,font=font(size,weight),fill=color,anchor=anchor)
    def ln(x1,y1,x2,y2,color=GRID,size=1):
        pen.line([round(x1*S),round(y1*S),round(x2*S),round(y2*S)],width=round(size*S),fill=color)
    txt(34,42,'三机分段滚转    /    角速度内环对比',34,INK,True)
    for j,(label,clr) in enumerate([('原分段',A),('调整内环',B),('解码指令',INK)]):
        x=983+183*j;ln(x,42,x+41,42,clr,4)
        if j==2:ln(x+15,42,x+25,42,'white',5)
        txt(x+51,42,label,21,clr,True)
    txt(35,93,'整机滚转角 (°)     ·     50 Hz 原始记录     ·     两组滚转外环 P = 7.5，俯仰保持固定',21,MUTED)
    for i,(sc,name,at,T,freq) in enumerate(specs):
        y0=133+315*i
        rec=[a for a in steps if a['scenario']==sc and int(a['start'])==at]
        if len(rec)!=2:raise ValueError('Missing paired reversal')
        xdata=[np.loadtxt(root/'records'/sc/key/'tracking.csv',skiprows=1,delimiter=',') for key in ('original','rate')]
        tt,cmd=xdata[0][:,:2].T
        np.testing.assert_array_equal(cmd,xdata[1][:,1])
        for j in range(2):
            left=105 if j==0 else 994
            right=851 if j==0 else 1498
            top=y0+68;bottom=y0+250
            if not j:
                text=name+'　/　全程'
                ticks=np.arange(0,T+1,freq)
                lim=11 if i==2 else 7
                grid=np.array([-8,-4,0,4,8] if i==2 else [-5,-2.5,0,2.5,5])
                lo,hi=-lim,lim
            else:
                text='超调区放大'
                ticks=np.linspace(at+1,at+3,5)
                lo,hi=[(-6.35,-4.25),(-5.88,-4.42),(-10,-6.88)][i]
                grid=[[-6,-5.5,-5,-4.5],[-5.75,-5.5,-5.25,-5,-4.75,-4.5],[-10,-9,-8,-7]][i]
            pen.rectangle(((left-65)*S,y0*S,(right+18)*S,(y0+44)*S),fill='#eaf4f8')
            txt(left-50,y0+22,text,22,INK,True)
            if j==0:
                txt(right,y0+22,f'反向时 A 机空速  {float(rec[0]["V0"]):.2f} m/s',18,MUTED,False,'rm')
            else:
                txt(right-221,y0+22,'超调',18,MUTED,False,'rm')
                for k,(p0,clr) in enumerate(zip(rec,[A,B])):
                    txt(right-105*(1-k),y0+22,f'{float(p0["overshoot_deg"]):.3f}°',20,clr,True,'rm')
            X=lambda z:left+(right-left)*(z-ticks[0])/(ticks[-1]-ticks[0])
            Y=lambda z:bottom-(bottom-top)*(z-lo)/(hi-lo)
            if not j:pen.rectangle((round(X(at+1)*S),top*S,round(X(at+3)*S),bottom*S),fill='#ffefd8')
            for t in ticks:
                ln(X(t),top,X(t),bottom)
                txt(round(X(t)),bottom+22,f'{t:g}',17,MUTED,False,'mm')
            for v in grid:
                ln(left,Y(v),right,Y(v))
                txt(left-10,round(Y(v)),f'{v:g}',17,MUTED,False,'rm')
            ln(left,top,left,bottom,'#a0b4c2');ln(left,bottom,right,bottom,'#a0b4c2')
            sel=(tt>=ticks[0])&(tt<ticks[-1])
            tx,ref=tt[sel],cmd[sel]
            starts=np.flatnonzero(np.r_[True,np.diff(ref)!=0])
            for k,h in zip(starts,np.r_[starts[1:],len(tx)-1]):
                x1,x2=X(tx[k]),X(tx[h])
                if k:ln(x1,Y(ref[k-1]),x1,Y(ref[k]),INK,1.7)
                while x1<x2:
                    ln(x1,Y(ref[k]),min(x1+9,x2),Y(ref[k]),INK,2)
                    x1+=15
            for z,clr in zip(xdata,[A,B]):
                y=z[sel,2]
                if not j:assert min(y)>lo and max(y)<hi
                for k in range(len(y)-1):
                    a0,b0=y[k:k+2]
                    if max(a0,b0)<lo or min(a0,b0)>hi:continue
                    rising=(b0-a0)
                    us=[0.,1.] if abs(rising)<1e-12 else [float(np.clip((v-a0)/rising,0,1)) for v in ([lo,hi] if rising>0 else [hi,lo])]
                    xy=[(X(tx[k]+u*(tx[k+1]-tx[k])),Y(a0+u*rising)) for u in us]
                    ln(*xy[0],*xy[1],clr,3.0)
                if j:
                    k=int(np.argmin(y))
                    x,y0p=X(tx[k]),Y(y[k])
                    pen.ellipse(((x-4)*S,(y0p-4)*S,(x+4)*S,(y0p+4)*S),fill=clr)
    txt(35,1105,'左列浅色区对应右列放大时段。超调取反向后 3 s 内相对解码目标的最大越过量。',19,MUTED)
    txt(1498,1105,'仿真时间 (s)',20,INK,True,'rm')
    im.resize((2310,height*3//2),Image.Resampling.LANCZOS).save(out/'roll_full.png')

if __name__=='__main__':plot(Path(sys.argv[1]))
