"""Offline index for the paired SIL trials."""
from figures import *
from archive import sync, TRIALS
from html import escape
from html.parser import HTMLParser
def link(target,title):return f'<a href="{target}">{title}</a>'
def img(src,alt):
    return link('plots/'+src,f'<img src="plots/{src}" alt="{alt}" loading="lazy">')
def table(headers,rows):
    def row(v,t):
        return '<tr>'+''.join(f'<{t}>{a}</{t}>' for a in v)+'</tr>'
    return '<div class="scroll"><table><thead>'+row(headers,'th')+'</thead><tbody>'+''.join(row(r,'td') for r in rows)+'</tbody></table></div>'
def fmt(x):return '—' if not x else f'{float(x):.3f}'
def report():
    ms=list(csv.DictReader((O/'tables/metrics.csv').open(encoding='utf-8-sig')))
    dat={(row['case'],row['tag']):row for row in ms}
    title='三机柔性滚转对比'
    out=['''<!DOCTYPE html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>三机滚转闭环对比</title><style>
body{background:#f3f6f8;color:#17344b;font:16px/1.75 "Microsoft YaHei",sans-serif;margin:0}main{max-width:1210px;margin:auto;padding:22px}
header,section{background:#fff;padding:22px 3%;margin-bottom:22px;border:1px solid #dae4eb;border-radius:12px}
h1,h2,h3{line-height:1.4;margin:12px 0}h1{font-size:32px}h2{font-size:25px}h3{font-size:18px}
a{color:#0864a3;text-underline-offset:3px}small{color:#36617d}nav{display:flex;gap:18px;flex-wrap:wrap}
img{width:100%;height:auto;display:block;margin:8px auto}.scroll{overflow-x:auto}table{font-size:14px;white-space:nowrap;width:100%;border-collapse:collapse;font-variant-numeric:tabular-nums}
th,td{text-align:right;padding:7px 8px;border-bottom:1px solid #dee7ef}th:first-child,td:first-child{text-align:left}th{background:#e9f1f6}tbody tr:hover{background:#eef9f8}
summary{cursor:pointer;color:#075781;padding:9px 0}details{margin:12px 0;border-top:1px solid #ddd}
b{color:#006c62}code{overflow-wrap:anywhere}p{max-width:85ch}header strong{color:#087669}nav{margin:12px 0}.note{padding:9px 14px;background:#e8f5f4;border-left:4px solid #008579}
</style><main><header><small>CoFly &nbsp; / &nbsp; flexible · case3 &nbsp; / &nbsp; MATLAB R2025b &nbsp; / &nbsp; SIL</small><h1>三机滚转闭环对比</h1>''']
    tags=['pid','base','c24','q32s','shaped','two24']
    out.append('<nav>'+''.join(link('#'+s,titles[s]) for s in ['low','challenge','high','screen'])+link('#delta','两个 Δ')+link('#sweep','全部试调')+link('parameters.txt','参数修改 TXT')+'</nav>')
    out.append('<p class="note">'+escape((O/'conclusion.txt').read_text(encoding='utf-8-sig')).replace('\n','<br>')+'</p>')
    out.append(img('overview.png','三组验证全时程')+'</header>')
    out.append('''<section><h2>比较条件</h2>
<p>三机 A 居中，B 在左，C 在右。使用校正后的 flexible 三机模型，从 10 m/s 配平状态开始仿真，三块本机飞控节点逐拍运行。步长 2 ms，舵机纯延迟 10 ms，一阶时间常数 15 ms。关闭自动空速环，统一按表给油门，偏航指令为零。表内速度为每组实际三机空速的范围。</p>
<p>分段 PID 角度环 P/I/B 为 7.5/0/1，角速度环 P/I/D/FF 为 0.18/0.035/0.0002/0.1375。三机俯仰一律使用 PID，外环 5/0/1，内环 0.2/0.3/0，前馈 A、B 为 0.5729578，C 为 0.5。偏航和其他参数使用当前 flexible 主表。</p>
<p>原反步法 k1 = 0.5，k2 = 6，角度跟踪微分器加速度参数 6 rad/s²，滤波时间 0.14 s，角速度跟踪微分器参数 130 rad/s³。同相增益 0.20，反相增益 0.10，关闭本机副翼差动阻尼。k2 = 24 和 32 两组各只改 k2。新指令模型组在 k2 = 24 上再把加速度参数调为 4.5 rad/s²，时间调为 0.115 s。两外机组以原指令模型、k2 = 24 为对照，只有分配不同。</p>
<p>主机指令与等效滚转角按 50 Hz 记录。到达 90% 的时间从脚本阶跃时刻起算，以飞控实际指令前后平台的差值为基准，取三次平均，时间分辨率 20 ms。超调为三次阶跃中沿目标方向越过目标的最大角度。滚转、俯仰均方根误差仅统计标注的动作段，俯仰取三机合并结果。全程误差另见 CSV。</p>
<p>尾段 p、q 为最后 2 s 各机角速度标准差的最大值。副翼余量取全程 500 Hz 六路 PWM 距本通道两端的最小距离，碰限时间为任一通道触限的总时长。舵机实际偏转、飞控命令、端点余量分别绘制。反相量使用 (pB − pC)/4，反映两段平均滚转角速度之差的一半。</p>
<p>全部算例通过指令、三节点提交计数、参数和空速边界核对。对分段 PID 和原反步法，未插入试验参数的原始节点分别复跑筛选工况，各 6 份时程文件逐字节一致。结果只覆盖所列模型与动作，不推断实飞稳定裕度。</p></section>''')
    for sc in ['low','challenge','high','screen']:
        P=W/sc/'pid'; cmd=np.loadtxt(P/'command.csv',delimiter=',')
        steps=cmd[1:,0][np.diff(cmd[:,1])!=0]
        stop=steps[-1]+(2 if sc=='screen' else 3)
        out.append(f'<section id="{sc}"><h2>{titles[sc]}</h2><p>动作段 {steps[0]:g}～{stop:g} s，全程 {cmd[-1,0]:g} s。点表中方案名查看各机完整曲线。点图查看原尺寸。</p>')
        out.append('<details><summary>指令时序与原始记录</summary>'+table(['时刻 / s','滚转 / °','俯仰 / °','油门','偏航 / (°/s)'],[[f'{z:g}' for z in v] for v in cmd])+'</details>')
        rows=[];controls=[]
        for tag in tags:
            a=dat[sc,tag]
            pair=lambda u,v: f"{float(a[u]):.2f}～{float(a[v]):.2f}"
            rows.append([link(f'plots/{sc}/{tag}.png',label(tag)),pair('v_action_min','v_action_max'),str(round(float(a['t90']))),fmt(a['over']),fmt(a['rmse']),fmt(a['pitch_rmse']),fmt(a['p_tail']),fmt(a['q_tail']),str(int(float(a['minA']))),a['satA_ms']])
            l=link(f'plots/{sc}/{tag}_ibs.png','BA / AC 图') if tag!='pid' else link(f'records/{sc}/{tag}/segments.csv','两段数据')
            controls.append([label(tag),pair('vmin','vmax'),fmt(a['max_da']),fmt(a['max_de']),int(float(a['minE'])),a['satE_ms'],a['satR_ms'],l,link(f'records/{sc}/{tag}/tracking.csv','跟踪 CSV')])
        out.append(table(['方案及原图','动作空速 m/s','t90 ms','超调 °','滚转误差 °','俯仰误差 °','尾 p °/s','尾 q °/s','副翼 μs','碰限 ms'],rows))
        out.append(img(sc+'/compare.png',titles[sc])+'<details><summary>展开 k2 单独对比、舵面及反步法内部曲线</summary>'+table(['方案','全程空速 m/s','副翼峰值 °','升降舵峰值 °','升降舵余量 μs','升降舵触限 ms','方向舵触限 ms','内部状态','原始跟踪'],controls)+img(sc+'/gains.png','仅调整 k2')+'</details>')
        if sc=='high':out.append('<h3>高速回中后的剩余波动</h3><p>取最后 2 秒的 500 Hz 数据，去线性趋势、加 Hann 窗后进行频谱分析，频率间隔为 0.5 Hz。分段 PID 与 k2 = 24 三机零和方案的滚转角速度主峰分别约为 6 和 6.5 Hz。各方案俯仰角速度的主峰均约为 13 Hz。仅凭这次对比不能判定成因。</p>'+img('high/tail.png','末段放大'))
        out.append('</section>')
    out.append('''<section id="delta"><h2>两段指令与三机分配</h2>
<p>两个独立增量已经足够。设 BA 和 AC 经增益与段长换算后的目标法向加速度差为 D₁、D₂。令 a 表示各机需要增加的法向加速度，单位 m/s²。两个方程是 aA − aB = D₁，aC − aA = D₂。于是 (aA, aB, aC) = (c, c − D₁, c + D₂)。</p>
<p>当前分配取 c = (D₁ − D₂)/3，恰好让三机法向加速度增量之和为零。再分别除以各机带符号的舵效得到舵角增量，叠加在估计舵角上，随后限幅、限速。这条约束作用在分配前的加速度层，不能保证最终三机舵角相加为零，也不能保证总升力不变。</p>
<p>两外机分配取 c = 0，A 的 IBS 输出从零起始且保持为零，B、C 分别用 −D₁/G_B 与 D₂/G_C。其余混控仍可动 A 机副翼。D₁ = D₂ 时两种分配相同，D₁ ≠ D₂ 时两外机方案引入 D₂ − D₁ 的三机增量和。两路独立增量可以分别控制两段，若再强行令两舵等大反向，就只剩一个独立输入。</p>
<p>下列配对均固定 k2 = 24、原指令模型及相同舵效。仅覆盖统一滚转指令，尚未验证左右段独立给定、阵风和明显不对称载荷。</p>''')
    out.append(img('allocation.png','三机与仅两外机的完整曲线及滚转差值'))
    for sc in ['low','challenge','high','screen']:
        out.append('<details><summary>'+titles[sc]+' · 三机零和与仅两外机</summary>'+img(sc+'/allocation.png','两种分配')+'</details>')
    out.append('</section><section id="sweep"><h2>完整试调记录</h2><p>以下为 8 s 筛选工况。每行链接到该次仿真原图。所有时程、两段状态和三机飞控日志在 records 中，参数在 profiles 中。</p>')
    rows=[]
    for a in ms:
        tag=a['tag']
        if a['case']!='screen' or tag.endswith('_stock'):continue
        v=TRIALS[tag]
        rows.append([link('plots/screen/'+tag+'.png',tag),*([f'{x:g}' for x in v[:7]] if tag!='pid' else ['—']*7),('两外机' if v[-1] else ('PID' if tag=='pid' else '三机')),fmt(a['rmse_all']),fmt(a['over']),int(float(a['minA'])),a['satA_ms']])
    out.append(table(['原图','k1','k2','加速度','时间 s','jerk','同相','反相','分配','全程误差 °','超调 °','副翼 μs','碰限 ms'],rows))
    out.append('<nav>'+''.join(link('tables/'+s+'.csv',lab) for s,lab in [('steps','逐阶跃数据'),('metrics','全量指标'),('configurations','每组参数'),('stock_verification','原节点核对')])+'</nav></section></main></html>')
    content=''.join(out)
    class Check(HTMLParser):
        def handle_starttag(self,tag,attrs):
            for k,v in attrs:
                if k in ['href','src'] and not v.startswith('#'):assert (O/v).is_file(),v
    Check().feed(content)
    (O/'Report.html').write_text(content,encoding='utf-8')
if __name__=='__main__':report()
