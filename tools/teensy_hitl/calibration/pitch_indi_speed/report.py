"""Generate the offline report after analysis, plotting and FIG export."""
from pathlib import Path
import sys
import numpy as np
from analyse import CASES,rows
from diagnostic import make
from profiles import TRIALS

def table(columns,body):
    return '<div class="scroll"><table><thead><tr>'+''.join(f'<th>{s}</th>' for s in columns.split('|'))+'</tr></thead><tbody>'+''.join('<tr>'+''.join(f'<td>{v}</td>' for v in row)+'</tr>' for row in body)+'</tbody></table></div>'

def fmt(m,k,d=3):
    return f'{float(m[k]):.{d}f}' if m[k] else '—'

def span(batch,k):
    vals=[int(r[k]) for r in batch if r[k]]
    if not vals:return '—'
    text=f'{min(vals)}–{max(vals)}' if min(vals)!=max(vals) else str(vals[0])
    return text if len(vals)==len(batch) else text+' *'

def build(root):
    M,S,Q=[rows(root/f'tables/{name}.csv') for name in ('metrics','steps','schedule_checks')]
    D=make(root)
    assert (len(M),len(S),len(Q))==(12,72,36)
    assert sum(int(r['cycles']) for r in Q)==498000
    assert all(float(m[k])==0 for m in M for k in ['satA','satE','satR'])
    assert all(int(x[k])==0 for x in Q for k in ['slew_hits','travel_hits'])
    by={(r['scenario'],r['profile']):r for r in M}
    labels=dict(fixed='固定',dynamic='随空速变化')
    s=[Path(__file__).with_name('header.html').read_text(encoding='utf8')]
    put=s.append
    def number(r):return f'<a href="#run{r["id"]}">#{r["id"]}</a>'
    def img(path,title):
        return f'<a href="{path}.png"><img loading="lazy" src="{path}.png" alt="{title}"></a>'
    def fig(name,title):return img('overview/'+name,title)
    put("""<header id="summary"><div class="tag">三机柔性模型　/　INDI 俯仰　/　6 组配对试验</div>
    <h1>10–20 m/s 空速调度对俯仰跟踪的影响</h1>
    <p class="lead"><b>低速超调减小，高速定姿时角速度波动减小，高速阶跃的超调却增大。</b> 两组均有小幅周期波动。12 次仿真中，舵机 PWM、INDI 舵偏命令和舵偏速率都没有触限。</p>
    <p>固定组与动态组仅改变 INDI 增量计算的分母。表中超调、调节时间和波动分别取三机最大值，可能来自不同飞机。</p>""")
    put(table('对比指标|固定舵效|动态舵效|对应曲线',[
         ['11.55 m/s 抬头超调','0.394°','0.116°','<a href="#slow">低速阶跃</a>'],
         ['11.55 m/s 抬头 5% 调节时间','1.092 s','0.760 s','<a href="#response">阶跃细节</a>'],
         ['19.36 m/s 抬头超调','0.039°','0.114°','<a href="#highStep">高速阶跃</a>'],
         ['19.61–19.73 m/s 俯仰角速度标准差','0.320 °/s','0.219 °/s','<a href="#hold">高速驻留</a>'],
         ['同一驻留段俯仰角峰峰值','0.0357°','0.0380°','<a href="#hold20">全程对比</a>']]))
    put('<p><a href="Viewer.html">打开可缩放曲线</a>　<a href="#full">6 组全程对比</a>　<a href="#gallery">12 张 MATLAB 原图</a>　<a href="README.md">复算方法</a>　<a href="tables/conditions.csv">试验条件</a></p></header>')
    put("""<section id="config"><h2>01　舵效基准和试验条件</h2>
    <p>三机均采用俯仰 INDI，外环 P = 5，Kq = 35 s⁻¹，指令低通 4 Hz，增量系数 0.7，舵机估计延迟 10 ms、时间常数 15 ms，升降舵限幅 ±20°。分段滚转外环 P = 7.5，内环 P / I / D / FF = 0.18 / 0.035 / 0.0002 / 0.1375。两轴 B_loop 均为 1。两组对应的 A、B、C 参数文件逐字节相同。</p>
    <p>CoFly_flexible_3_RT 三机 SIL。脚本直接给油门，关闭自动空速控制。每机从 10 m/s 起飞行，实测范围 10.00–19.73 m/s。控制及舵面记录 500 Hz，本机空速 200 Hz 更新后保持。无硬件烧录。此次没有复现实飞的旧 50 Hz PWM 及额外延迟。</p>
    <p><b>固定组</b> G = −275.768 s⁻²。<b>动态组</b> G = −275.768 × [min(20, max(10, V)) / 15]² s⁻²。V 为每块飞控本机的空速读数，单位 m/s。区间端点和中点对应 −122.564、−275.768、−490.254 s⁻²。这个区间只作用于 INDI 舵效，原油门控制器上下限保持不变。</p>
    <p>Δδe = 0.7 × (目标俯仰角加速度 − 测量俯仰角加速度) / G。相同误差下，10 m/s 时增量为固定组的 2.25 倍，20 m/s 时为 0.5625 倍。闭环误差同时变化，所以超调并不必然按该比例改变。</p>""")
    put(fig('gain','调度曲线和模型静态导数'))
    put("""<h3>为什么之前的舵效参数变大了</h3>
    <p>旧源码默认值为 −113.65 s⁻²，缺少对应的参考空速。前一轮 SIL 取校正模型 A 机 17 m/s 绕翼梁的静态导数 −275.768 s⁻² 作为固定值。绝对值约为默认值的 2.43 倍，相同加速度误差的舵面增量约为原先的 41.2%。这次保留已用的参数数值，按指定区间改设 15 m/s 为基准。</p>
    <p>按相同速度对照，17 m/s 时模型的力矩导数从 −8.733 变为 −7.578，转动惯量从 0.03790 变为 0.02748 kg·m²，二者相除，舵效从 −230.402 变为 −275.768 s⁻²，幅值增加约 19.7%。校正模型在 15 m/s 的静态导数为 −214.708 s⁻²，本次控制器基准的幅值高出 28.4%。<a href="reference/effectiveness.csv">静态导数明细</a></p>
    <p class="note">代码保留默认参数，试验由虚拟参数文件指定 −275.768。实机数据未就绪、超时或非有限时回到基准舵效，若已判为有效但读数为 0，则按下限 10 m/s 处理。边界及异常值单独做函数测试。</p></section>""")
    put("""<section id="flight"><h2>02　柔性实飞空速与区间选择</h2>
    <p>只取 2026-11-20 白鹿原柔性 1。A 机 datalog030.csv 的 486–705 s 内共 9916 点，2287 点为零。原始记录峰值 22.19 m/s，最小正值 2.14 m/s。无法据此确定真实最低飞行空速。B、C 两机记录的空速均为零，未用于估计。</p>
    <p>以姿态、法向加速度、空速有效比例及变化率筛得 32 个近似平飞的 1 s 窗口。各窗空速中位数的中位数为 <b>15.43 m/s</b>，其中 31 个落在 10–20 m/s。只依据姿态等条件、放宽空速变化率限制时为 14.10 m/s。缺少高度和升降率，无法严格判定平飞。</p>
    <p class="note">每秒至少 40 点且正空速占比 ≥ 90%，平均滚转绝对值 ≤ 10°，滚转标准差 ≤ 3°，平均俯仰 −5° 至 10°，俯仰标准差 ≤ 2°，平均 z 轴加速度与 9.81 m/s² 的差值绝对值 ≤ 1.5 m/s²，空速线性斜率绝对值 ≤ 1.5 m/s²。<a href="flight/segments.csv">逐秒结果</a>　<a href="flight/sources.json">原始记录标识</a></p>""")
    put(img('flight/airspeed','柔性飞行空速')+'</section>')
    put("""<section id="response"><h2>03　俯仰阶跃的速度与超调</h2>
    <p>低速 11.55 m/s 抬头时，最大超调下降 70.5%，三机首次到达 90% 均提前约 40 ms。高速 19.36 m/s 抬头时，最大超调增加约 0.075°，同时三机最慢的 5% 调节时间由 472 缩短至 446 ms。高速回落时超调也有所增加。</p>
    <p>脚本中的 5° 经遥控链路解码后约为 4.787°。按实际解码指令计算阶跃幅度和超调。每段统计阶跃后 3 s，首次达到 90% 和保持在目标 ±5% 阶跃幅值以内的时间分别列出，后者需持续至窗口结束且不少于 0.3 s。时间列为 A/B/C 的范围，超调按阶跃方向取三机最大值。<a href="tables/steps.csv">逐机明细</a></p>""")
    body=[]
    for sc,(title,T,starts,plan) in CASES.items():
        for st in starts:
            for tag in TRIALS:
                row=by[sc,tag]
                b=[x for x in S if x['id']==row['id'] and int(x['start'])==st]
                assert len(b)==3
                w=max(b,key=lambda x:float(x['overshoot']))
                body.append([number(row)+' '+title,labels[tag],str(st),fmt(b[0],'V0',2),fmt(b[0],'initial',2)+' → '+fmt(b[0],'goal',2),span(b,'t90_ms'),span(b,'settle5_ms'),fmt(w,'overshoot',4),fmt(w,'overshoot_pct',2)])
    put(table('试验|舵效|时刻 s|A 机初速 m/s|解码指令 °|到 90% ms|5% 调节 ms|超调 °|超调 %',body))
    put(fig('step_slow','低速阶跃')+fig('step_highStep','高速阶跃')+'</section>')
    put("""<section id="hold"><h2>04　高速定姿时的周期波动</h2>
    <p>取升速驻留工况 18–30 s，俯仰指令 3°，滚转指令 0°，油门 0.36。记录实际空速 19.61–19.73 m/s。三机 q 标准差均下降，其中最大值下降 31.4%。三机中最大的俯仰角峰峰值略增，升降舵峰峰值由 0.0912° 变为 0.0898°。两组都有残余波动，当前模型未复现大幅俯仰振荡。</p>
    <p>对 500 Hz 原始 q 序列去均值、加 Hann 窗，取正频率中幅值最大的一项。各机主峰可以不同。<a href="tables/dwell.csv">各驻留窗口</a>　<a href="tables/spectrum.csv">频谱数据</a></p>""")
    ds=[x for x in D if x['scenario']=='hold20' and x['start']==18 and x['end']==30]
    put(table('舵效|飞机|q 标准差 °/s|q 峰峰值 °/s|主峰 Hz|主峰幅值 °/s|俯仰角峰峰值 °|升降舵峰峰值 °',
        [[labels[x['profile']],x['board']]+[fmt(x,k,4) for k in ['q_std','q_pp','dominant_hz','spectral_amp','theta_pp','de_pp']] for x in ds]))
    put(fig('dwell','A 机高速驻留时序')+fig('spectrum','高速驻留频谱')+'</section>')
    put('<section id="limits"><h2>05　六个工况的误差与舵面余量</h2>')
    put('<p>俯仰均方根误差按 50 Hz 解码指令与三机响应计算，跳过前 1 s。滚转按完整时段的等效滚转角计算。舵面余量为各机实际 PWM 距上下限的最小值。峰值增量取 INDI 限制前的校正量，指令峰值取控制器最终命令的绝对值。</p>')
    body=[]
    for m in M:
        q=[r for r in Q if r['id']==m['id']]
        body.append([number(m)+' '+CASES[m['scenario']][0],labels[m['profile']],fmt(m,'peak_V',2),fmt(m,'pitch_rmse',4),fmt(m,'roll_rmse',4)]+
                    [fmt(m,k,0) for k in ['minA','minE','minR']]+[f'{max(float(x[k]) for x in q):.3f}' for k in ['step_peak_deg','cmd_peak_deg']])
    put(table('工况|舵效|最高 m/s|俯仰 RMSE °|滚转 RMSE °|副翼 μs|升降舵 μs|方向舵 μs|增量峰值 °|指令峰值 °',body))
    put("""<p>共核对 498000 个单机控制周期。三类舵面的最小 PWM 余量分别为 47、202、470 μs。联合机动和高速滚转反向时，动态组俯仰均方根误差略有增加。<a href="tables/metrics.csv">全部指标</a>　<a href="tables/schedule_checks.csv">舵效、增量与限幅核对</a>　<a href="tables/board_metrics.csv">逐机指标</a></p>
    <p class="lead">结论限于三机均有有效空速的柔性模型。历史 B/C 机空速记录为零，无法用该次日志验证三机独立调度。高速实飞振荡的原因仍未确定。</p></section>
    <section id="full"><h2>06　六组全程对比、局部放大及实际舵效</h2>
    <p>下列每个工况均按“起始秒 / 滚转角 ° / 俯仰角 ° / 油门”给出脚本，保持到下一项或仿真结束。点击图片查看原尺寸。交互页可切换飞机、隐藏任一组、拖选时间范围。</p></section>""")
    for sc,(title,T,starts,plan) in CASES.items():
        schedule='　｜　'.join(plan.split())
        links='　'.join(number(by[sc,k])+' '+labels[k] for k in TRIALS)
        put(f'<section id="{sc}"><h2>{title}　·　{T} s　<a href="Viewer.html#{sc}">交互放大</a></h2><p class="note">{schedule}</p><p>分组原图　{links}</p>')
        put(fig(sc,title))
        if sc!='hold20':
            put(fig({'lowPair':'first','slow':'slow_zoom','highStep':'tracking','roll20':'coupled','challenge':'combined'}[sc],title+' · A 机局部放大'))
        put(fig('gain_'+sc,title+' · 舵效与增量')+'</section>')
    put('<section id="gallery"><h2>07　12 次三机 SIL 原图</h2><p>每张 MATLAB 图有 10 个坐标区、30 条原始曲线，颜色按飞机区分。每次试验均保留 FIG、PNG、原始 CSV 及三机应答记录。</p>')
    put('　'.join(number(r) for r in M)+'</section>')
    for m in M:
        i,sc,tag=m['id'],m['scenario'],m['profile']
        p=f'records/{sc}/{tag}'
        names={'tracking':'指令','response':'状态','elevator':'升降舵','aileron':'副翼','segments':'分段滚转','indi':'INDI 内部量','schedule':'舵效与增量'}
        links='　'.join(f'<a href="{p}/{k}.csv">{name}</a>' for k,name in names.items())
        title=CASES[sc][0]
        put(f'<article id="run{i}"><h3>#{i}　<a href="#{sc}">{title}</a>　{labels[tag]}</h3><p><a href="original/{i}.fig">FIG</a>　<a href="original/{i}.png">PNG</a>　{links}　<a href="{p}/sil.json">三机应答</a>　<a href="#gallery">回索引</a></p>'+img('original/'+i,title)+'</article>')
    put('</main></html>')
    (root/'Report.html').write_text('\n'.join(s),encoding='utf8')

if __name__=='__main__':build(Path(sys.argv[1]))
