"""Single-variable check with the same reference command and native timestamps."""
import sys
from pathlib import Path
from measure import load, sl
from detail import Page
from plot import INK,S
import detail

def draw(root):
    detail.COLORS=('#2055a5','#cd561d','#007e64')
    runs=['base','r6','q28f6']
    tab={s:[load(root/'records'/s/t) for t in runs] for s in ['probe','slow','highStep','hold20']}
    for i,b in enumerate('ABC'):
        p=Page(b+' 机　/　角速度增益复核','对比三个完整参数组合。橙色和绿色仅改变 Kq。上排和中排黑线为实际指令。','r6')
        p.pen.rectangle((30*S,105*S,1387*S,153*S),fill='#edf4f7')
        for col,txt in enumerate(['原参数    35 / 0.7 / 4 Hz','Kq 25    25 / 0.7 / 6 Hz','Kq 28    28 / 0.7 / 6 Hz']):
            x=62+col*447;c=detail.COLORS[col]
            p.line(x,129,x+56,129,c,4)
            p.text(x+68,129,txt,21,c,True)
        for n,(sc,key,label,a,e,target) in enumerate([
          ('probe','qf','低速反向　q (°/s)',4,5.5,'qr'),
          ('probe','qf','高速反向　q (°/s)',17,18.5,'qr'),
          ('slow','theta','低速抬头　俯仰角 (°)',5.9,7.4,'target'),
          ('highStep','theta','高速抬头　俯仰角 (°)',19.9,21.4,'target'),
          ('hold20','qf','高速驻留　q (°/s)',29,30,None),
          ('hold20','a','高速驻留　俯仰角加速度 (°/s²)',29,30,None)]):
            r=tab[sc];t=sl(a,e)
            ref=None if not target else (r[0][target][t,i] if target=='qr' else r[0][target][t])
            p.sub(n%2,n//2,r[0]['t'][t],[v[key][t,i] for v in r],label,ref)
        p.save(root/'overview'/('compare_'+b+'.png'))
if __name__=='__main__':draw(Path(sys.argv[1]))
