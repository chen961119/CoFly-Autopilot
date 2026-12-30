"""Plot the controller's measured airspeed and actual gains without downsampling."""
from pathlib import Path
import sys
from PIL import Image,ImageDraw
from focus import page,panel,NAMES,TAGS
from plot import Chart,CASES,axes,INK,MUTED,COLORS,S,WIDTH
from analyse import rows
import numpy as np

def calibration(base):
    p=Chart.__new__(Chart)
    p.height=705
    p.image=Image.new('RGB',(S*WIDTH,S*p.height),'white')
    p.pen=ImageDraw.Draw(p.image)
    p.text(35,37,'舵效与空速    /    比较参考点',29,INK,True)
    p.text(35,82,'纵轴取绝对值，飞控实际使用的 G 为负。参考点取 15 m/s，10–20 m/s 以外分别保持端点值。',19,MUTED)
    p.pen.rectangle((25*S,107*S,(WIDTH-25)*S,159*S),fill='#eef4f7')
    for k,(clr,label) in enumerate(zip([*COLORS,'#16806b','#7356a4'],['固定 −275.768','动态舵效 V²','校正模型静态导数','校正前模型静态导数'])):
        left=55+333*k
        if k<2:p.line(left,132,left+44,132,clr,4)
        else:p.pen.ellipse(((left+12)*S,126*S,(left+24)*S,138*S),fill=clr)
        p.text(left+55,132,label,19,clr,True)
    X=lambda v:100+(v-8)*1210/14
    Y=lambda v:610-388*v/530
    for v in range(8,23):
        p.line(X(v),205,X(v),610,'#bdcfd7' if v in (10,15,20) else '#e5edf1')
        p.text(X(v),632,str(v),17,INK,False,'mm')
    for a in range(0,501,100):
        p.line(100,Y(a),1310,Y(a),'#cedbe4')
        p.text(88,Y(a),str(a),16,INK,False,'rm')
    p.text(100,187,'|G|  (s⁻²)',18,INK,True)
    p.text(1320,672,'本机空速  (m/s)',18,INK,True,'rm')
    v=np.linspace(8,22,561)
    for idx,y in enumerate([np.full_like(v,275.768),275.768*(np.clip(v,10,20)/15)**2]):
        pts=list(zip(np.rint(S*X(v)).astype(int).tolist(),np.rint(S*Y(y)).astype(int).tolist()))
        p.pen.line(pts,fill=COLORS[idx],width=round(S*3))
    for d in rows(base/'reference/effectiveness.csv'):
        if d['board']!='A':continue
        v,g=float(d['V']),abs(float(d['Gqe_spar']))
        col='#16806b' if d['model']=='installed' else '#7356a4'
        x,y=X(v)*S,Y(g)*S
        p.pen.ellipse((x-7*S,y-7*S,x+7*S,y+7*S),fill=col,outline='white',width=S)
        if v in [15,17]:p.text(X(v)+13,Y(g)+(-16 if v==17 and g>270 else 1),f'{g:.2f}',16,col,True)
    for v in (10,15,20):
        g=275.768*(v/15)**2
        p.text(X(v),Y(g)-23,f'{g:.2f}',18,COLORS[1],True,'mm')
    p.text(100,672,'静态导数取 A 机绕翼梁投影。控制器的动态舵效曲线以未改动的参数值为基准。',16,MUTED)
    p.save(base/'overview/gain.png')

def draw(root):
    (root/'overview').mkdir(exist_ok=True)
    calibration(root)
    for sc,(duration,stride,title,hint) in CASES.items():
        if not (root/'records'/sc/'dynamic/schedule.csv').exists():continue
        runs=np.array([np.loadtxt(root/'records'/sc/tag/'schedule.csv',delimiter=',',skiprows=1) for tag in TAGS])
        p=page('三机反演记录  /  '+title,'左列为飞控实际使用的舵效，右列为限速、限幅和低通之前的舵偏增量。每架飞机各占一行。','时间单位 s。舵偏增量 = 0.7 × (目标角加速度 − 测量角加速度) / G。采样点保留至 500 Hz。')
        for col,k in enumerate([4,13]):
            vals=runs[:,:,k:k+3]
            bounds=axes(vals.min(),vals.max())
            for j,b in enumerate('ABC'):
                label='舵效 G (s⁻²)' if not col else '舵偏增量 (°)'
                panel(p,j,col,runs[0,:,0],vals[:,:,j],np.linspace(0,duration,7 if duration%6==0 else 6 if duration%5==0 else 5),bounds,b+' 机    '+label)
        p.save(root/'overview'/('gain_'+sc+'.png'))
if __name__=='__main__':draw(Path(sys.argv[1]))
