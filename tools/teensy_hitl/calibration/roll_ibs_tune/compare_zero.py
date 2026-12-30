"""Verify matched roll trials and draw native histories for both constraints."""
from prepare_zero import WORK, OUT
from prepare import W as OLD, H
import numpy as np
import figures as fg
import metrics as met
import json, shutil
from pathlib import Path
from matplotlib import pyplot as plt

def pair(sc,old,new):
    before=OLD/sc/old
    now=WORK/sc/new
    for b in 'ABC':
        a=OLD/'profiles'/old/b/'params.cfg'
        assert a.read_bytes()==(WORK/'profiles'/new.removesuffix('_stock')/b/'params.cfg').read_bytes()
    np.testing.assert_array_equal(np.loadtxt(before/'complete.txt'),np.loadtxt(now/'complete.txt'))
    np.testing.assert_array_equal(np.loadtxt(before/'command.csv',delimiter=','),np.loadtxt(now/'command.csv',delimiter=','))
    data=[]
    for p,root in [(before,OLD),(now,WORK)]:
        met.W=fg.W=root
        m,steps=met.summary(p)
        a=met.arr(p,'ibs')
        tr,x,ail,e=fg.traces(sc,p.name)
        delta=a[:,15:18];hat=a[:,18:21]
        m['sum_deg']=abs(delta.sum(1)).max()
        m['increment_sum_deg']=abs((delta-hat).sum(1)).max()
        m['allocation']='angle' if root==WORK else 'accel'
        if root==WORK:
            assert max(m['sum_deg'],m['increment_sum_deg'])<1.e-5
        assert not any(m[key] for key in ['satA_ms','satE_ms','satR_ms'])
        dest=OUT/'records'/sc/p.name
        dest.mkdir(exist_ok=True,parents=True)
        for f in list(p.glob('*.csv'))+[p/'complete.txt',next(p.glob('tp*/sil.json'))]:
            shutil.copy2(f,dest/f.name)
        data.append((m,steps,tr,x,delta,hat))
        fg.names[p.name]=('舵角零和' if root==WORK else '加速度零和')+' · k2 = '+('6' if old=='base' else '24')
        if not (OUT/'plots'/sc/(p.name+'.png')).exists():
            fg.full(sc,p.name);fg.detail(sc,p.name)
    np.testing.assert_array_equal(data[0][2][:,[0,1,3]],data[1][2][:,[0,1,3]])
    return data

def make(sc,sets):
    fig,axs=plt.subplots(6,2,figsize=(15,14),sharex=True,sharey='row')
    for col,rows in enumerate(sets):
        axs[0,col].set_title(['历史对照  k2 = 6','对照组  k2 = 24'][col],fontsize=12)
        for i,(m,steps,tr,x,d,h) in enumerate(rows):
            c,ls=[(fg.orange,'-'),(fg.blue,'--')][i]
            t=tr[:,0];ti=x[:,0];T=len(ti)/500
            if not i:axs[0,col].plot(t,tr[:,1],color=fg.black,lw=1.1,ls=':')
            for j,xx,yy in [(0,t,tr[:,2]),(2,t,d.sum(1)),(3,t,(d-h).sum(1)),(4,ti,x[:,11]),(5,ti,x[:,12])]:
                axs[j,col].plot(xx,yy,lw=1.15,c=c,ls=ls)
        axs[1,col].plot(t,rows[1][2][:,2]-rows[0][2][:,2],c=fg.purple,lw=1)
        for j,tx in enumerate(['等效滚转角  (°)','新旧滚转角差  (°)','IBS 舵角之和  (°)','IBS 修正量之和  (°)','(pB − pC)/4  (°/s)','副翼余量  (μs)']):
            fg.style(axs[j,col],tx if col==0 else '',T)
        axs[-1,col].set_xlabel('时间  (s)')
    fg.top(fig,fg.titles[sc]+'   /   加速度零和改为舵角零和','同列仅改变分配约束与限幅方式。修正量为 IBS 支路的命令减去估计舵角。每列叠加两组曲线，第二行专门显示角度差。',
           fg.legend(['指令','原加速度零和','现舵角零和','现值减原值'],[fg.black,fg.orange,fg.blue,fg.purple]),.885)
    fig.subplots_adjust(wspace=.09,bottom=.05)
    fg.save(fig,sc+'/pair.png')

def main():
    fg.O=OUT
    # Old stock nodes used k2=6. New comparisons use isolated trial nodes for k2=6.
    six='angle6' if (WORK/'low/angle6/complete.txt').is_file() else 'angle6_stock'
    if (WORK/'screen/angle6_stock/complete.txt').is_file():
        for f in (WORK/'screen/angle6').glob('*.csv'):
            if f.name!='metrics.csv':assert f.read_bytes()==(WORK/'screen/angle6_stock'/f.name).read_bytes()
    manifest=json.loads((OLD/'build/sha256.json').read_text())
    current=json.loads((WORK/'build/sha256.json').read_text())
    changed=[k for k in manifest.keys()&current.keys() if manifest[k]!=current[k]]
    print('changed inputs',changed)
    assert len(changed)==1 and changed[0].endswith('ibs_master_mixer.cpp')
    out=['''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>三机舵角零和验证</title>
    <style>body{font:16px/1.8 "Microsoft YaHei",sans-serif;color:#1c3651;max-width:1180px;margin:auto;padding:24px}img{width:100%}a{color:#006a87}td,th{text-align:right;padding:6px 10px;border-bottom:1px solid #ccc}th{background:#edf4f7}table{width:100%;font-size:14px}td:first-child{text-align:left}</style><h1>三机 IBS 舵角零和验证</h1>
    <p>左右两列分别对比相同增益下的分配方式。每组均用校正后的 flexible 三机模型，10 m/s 配平起始，2 ms 闭环步长，舵机为 10 ms 延迟加 15 ms 一阶惯性。三机俯仰固定 PID，P/I 为外环 5/0、内环 0.2/0.3。关闭自动空速环，偏航指令为零。全部工况未触及 PWM 端点。结果只适用于所列 SIL 条件。</p>
    <p>新分配在控制器内部约束每架机同向副翼的 IBS 角度，后续的俯仰交联和 PWM 量化不计入零和。t90 为指令阶跃到到达实际指令变化量 90% 的平均时间。超调取各阶跃的最大角度。尾段 p、q 取末两秒三机标准差的最大值。主机舵角命令与估计按 50 Hz 记录，三机真实舵面与角速度按 500 Hz 仿真采样。点表内链接可看完整曲线。</p>''']
    allm=[];alls=[]
    for sc in ['low','challenge','high','screen']:
        sets=[pair(sc,'base',six),pair(sc,'c24','angle24')]
        make(sc,sets)
        cmd=np.loadtxt(WORK/sc/'angle24/command.csv',delimiter=',')
        out.append('<h2>'+fg.titles[sc]+'</h2><p>时刻 s / 滚转 ° / 俯仰 ° / 油门<br>'+'　'.join(' / '.join(f'{a:g}' for a in row[:4]) for row in cmd)+'</p>')
        out.append('<table><tr><th>原图</th><th>空速 m/s</th><th>t90 ms</th><th>超调 °</th><th>尾 p °/s</th><th>尾 q °/s</th><th>副翼余量 μs</th><th>舵角和绝对峰值 °</th><th>内部曲线</th></tr>')
        for data in sets:
            diff=abs(data[0][2][:,2]-data[1][2][:,2]).max()
            for m,steps,*_ in data:
                m['max_phi_difference']=diff
                allm.append(m);alls.extend(steps)
                tag=m['tag']
                out.append(f'<tr><td><a href="plots/{sc}/{tag}.png">{fg.label(tag)}</a></td><td>{m["vmin"]:.1f}～{m["vmax"]:.2f}</td><td>{m["t90"]:.0f}</td><td>{m["over"]:.3f}</td><td>{m["p_tail"]:.3f}</td><td>{m["q_tail"]:.3f}</td><td>{m["minA"]:.0f}</td><td>{m["sum_deg"]:.3g}</td><td><a href="plots/{sc}/{tag}_ibs.png">BA / AC</a></td></tr>')
        out.append(f'</table><a href="plots/{sc}/pair.png"><img src="plots/{sc}/pair.png"></a>')
    met.write(OUT/'metrics.csv',allm);met.write(OUT/'steps.csv',alls)
    (OUT/'Report.html').write_text(''.join(out)+'</html>',encoding='utf8')
    print('verified',len(allm),'runs')
if __name__=='__main__':main()
