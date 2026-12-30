"""Create the offline Chinese report from the archived full-resolution series."""
from pathlib import Path
from measure import rows,load,sl,write
from conditions import CASES
import diagnostic,numpy as np,sys,html
root=Path(sys.argv[1])
dwell=diagnostic.make(root)
cfg,summary,ch,steps,probe=[rows(root/'tables'/(n+'.csv')) for n in ('conditions','metrics','checks','steps','probe')]
C={r['id']:r for r in cfg}
M={(r['scenario'],r['profile']):r for r in summary}
N={'prev':'原 INDI','pid':'固定 PID','p28':'匹配 28','p36':'匹配 36 *','m0':'匹配 28 / 限 10','lp4':'4 Hz','lp12':'12 Hz','noLP':'直接关闭'}
family=['pid','prev','p28','p36']
def name(tag):return N.get(tag,tag)
def pic(stem):
    f='overview/'+stem+'.png'
    return f'<a href="{f}"><img src="{f}" loading="lazy" alt="{stem}"></a>'
def link(r):
    i=r['id'];return f'<a href="original/{i}.png">{i} 原图</a> · <a href="original/{i}.fig">FIG</a>'
def table(labels,series):
    return '<div class="scroll"><table><thead><tr>'+''.join('<th>'+s+'</th>' for s in labels.split('|'))+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+str(s)+'</td>' for s in line)+'</tr>' for line in series)+'</tbody></table></div>'
def values(records,k):return [float(r[k]) for r in records if r.get(k,'')!='']
def show(v,n=3):return ('%.*f'%(n,float(v))) if v!='' else '—'
def worst(items,key,n=3):return show(max(values(items,key)),n) if values(items,key) else '—'
def checks(r,field):return sum(int(x[field]) for x in ch if x['id']==r['id'])
def one(sc,tag):return M[sc,tag]
def scale(r):return show(r['vmin'],2)+'–'+show(r['vmax'],2)
def ablate(tag):
    r=M['band',tag];d=C[r['id']]
    return [name(tag), '—' if tag=='pid' else d['Hz'],d['paired'] if tag!='pid' else '—',d['slope'] if tag!='pid' else '—',show(r['du20'],2),r['bandT90'] or '—',show(r['bandOS']),show(r['tail_q']),show(r['tail_de']),checks(r,'slew') if tag!='pid' else '—',r['minE'],link(r)]
def mainstep(sc):
    series=[]
    for st in CASES[sc][2]:
        for tag in family:
            data=[r for r in steps if r['profile']==tag and r['scenario']==sc and float(r['start'])==st]
            if not data:continue
            r=data[0]
            series.append([name(tag),st,show(r['initial'],2)+' → '+show(r['goal'],2),show(min(values(data,'V0')),2)+'–'+worst(data,'V0',2),worst(data,'t90_ms',0) if len(values(data,'t90_ms'))==3 else '—',worst(data,'settle5_ms',0) if len(values(data,'settle5_ms'))==3 else '—',worst(data,'overshoot'),worst(data,'pct',1),worst(data,'peak_q',1)])
    return table('控制器|起始 s|解码目标 °|空速 m/s|t90 ms|±5% ms|超调 °|超调 %|峰值 |q|'.replace('|峰值 |q|','|q 绝对峰 °/s'),series) if series else ''
def rates():
    data=[]
    for a in (4,17):
        for tag in [*family,'m0']:
            items=[x for x in probe if x['scenario']=='rate' and x['tag']==tag and int(x['time'])==a]
            if not items:continue
            data.append([name(tag),a,worst(items,'V',2),worst(items,'q90',0),worst(items,'pos'),worst(items,'rev'),worst(items,'qrms'),worst(items,'tail'),link(items[0]) if 'id' in items[0] else link(M['rate',tag])])
    return table('控制器|起始 s|空速 m/s|q90 ms|正向超调|反向超调|误差 RMS|回零末段 RMS|时序',data)
def accel():
    items=[]
    for t0 in (2,15):
        for tag in family[1:]:
            q=[r for r in probe if r['scenario']=='probe' and r['tag']==tag and int(r['time'])==t0+2]
            if q:items.append([name(tag),t0,worst(q,'armse'),show(min(values(q,'dq'))),worst(q,'dq'),link(M['probe',tag])])
    return table('控制器|起始 s|角加速度 RMSE °/s²|首段 Δq 最小 °/s|首段 Δq 最大 °/s|时序',items)
def test(sc):
    title,T,_,cmd=CASES[sc]
    records=[r for r in summary if r['scenario']==sc and int(r['id'])<=62]
    y=f'<h3 id="{sc}">{title}　{T} s</h3><code>{cmd}</code>'
    if sc!='longSlow':y+=f'<p><a href="Viewer.html#{sc}">交互曲线和逐点读数</a></p>'
    if sc=='rate':y+='<p>4、17 s 给定 +5、−5、0 °/s，每段 0.5 s，跳过角度外环，保持原来的角速度反馈与舵机。正、反向超调按越过目标的幅度报告，单位 °/s。回零末段取最后 0.2 s。直接激励段的俯仰角偏差不用于评价姿态跟踪。</p>'+rates()
    if sc=='probe':y+='<p>2、15 s 直接注入 +45、−45、+45 °/s²，分别维持 0.16、0.32、0.16 s。4、17 s 另做同样的角速度反向。PID 没有这个角加速度目标接口。理想首段 Δq 为 7.2 °/s，实测远低于此值，角加速度跟踪仍受滞后与气动响应限制。</p>'+accel()
    if sc=='hold20':y+='<p>取 18–30 s 为高速驻留窗。另见分成 2 s 的 <a href="tables/dwell.csv">角速度频谱和舵偏幅度</a>。本工况不能说明实飞高速振荡已消失。</p>'
    if sc=='longSlow':y+='<p>匹配 28 在与 18 s 低速工况相同的指令下继续运行 30 s。下表及原图保留全程，12–48 s 的每两秒分窗数据在 dwell.csv 中。</p>'
    y+=table('控制器|实际空速 m/s|俯仰 RMSE °|窗内 σq °/s|窗内俯仰峰峰 °|舵偏峰峰 °|限速拍数|行程限幅|副翼 / 升降舵余量 μs|原图',[[name(r['profile']),scale(r),show(r['pitchRmse'],4) if sc not in ['probe','rate'] else '—',show(r['tail_q']),show(r['tail_angle'],4),show(r['tail_de']),checks(r,'slew') if r['profile']!='pid' else '—',checks(r,'travel') if r['profile']!='pid' else '—',r['minA']+' / '+r['minE'],link(r)] for r in records])
    if sc not in ('rate','probe'):y+=mainstep(sc)
    if sc=='longSlow':return y+f'<a href="original/{records[0]["id"]}.png"><img loading="lazy" src="original/{records[0]["id"]}.png"></a>'
    if sc in ('slow','highStep','rate','probe','hold20'):y+=pic(sc+'_detail')
    return y+pic(sc)
def torsion_section():
    mats=rows(root/'tables/torsion.csv')
    keyed={(r['scenario'],r['profile']):r for r in mats}
    body="""<h2 id="torsion">俯仰刚度与闭环振荡</h2>
    <p><b>主翼扭转刚度和控制环都会影响振荡。</b> 相同的主翼，在较高内环增益下更容易持续扭振。基准刚度 70 N·m² 在模型中标注为实测参数。现有证据不足以把它改小。这里的刚度是沿翼展方向的主翼截面抗扭刚度 GJ，与俯仰惯量和气动俯仰静稳定导数不同。</p>
    <p>独立试验 S 函数在原 case3 校验之后、有限元组装之前仅把 12 根主翼梁的扭转柔度 C(4,4) 改为 1/GJ。两向弯曲刚度、气动、质量、初始状态、积分方法和舵机均保持原值。70 N·m² 复跑与原 55 号算例的七份时序 CSV 逐字节相同。模型没有额外材料阻尼，仿真中的衰减还受气动和数值积分影响。</p>
    <h3>先看不接飞控的相对俯仰响应</h3>
    <p>每种刚度各跑一组脉冲和一组空白。油门 0.17，0.20–0.22 s 给三机升降舵目标 +1°、−0.5°、−0.5°，随后回配平。将两次响应相减，再计算 A − (B + C)/2。由脉冲后首个至第四个正峰的三周期估计频率。刚度增大时，主要频率从约 8.0 升至 11.9 和 16.5 Hz。三组均衰减。这是包含气动和惯性的脉冲响应，不能直接当作真机无阻尼固有频率。</p>"""
    body+=pic('pulse')+'<p><a href="tables/pulse.csv">频率和衰减比例</a>　'+ '　'.join(f'<a href="pulse/pulse{g}.csv">GJ {g} 原始时序</a>' for g in (35,70,140))+'</p>'
    body+="""<h3>再接入同一组三机飞控</h3>
    <p>18 s 低速阶跃，油门 0.17，6 s 由 3° 抬到 5°，10 s 回到 3°。在 16–18 s 先去均值，取中机与两侧平均之差的 Hann 窗频谱，频率间隔 0.5 Hz。低幅响应的主峰仅代表残余波动。相位以 A 机为基准。</p>
    <p>名义模型匹配 36 的峰值频率 13.5 Hz，B、C 机相对 A 均约为 −180°。按正交分量分解，三机角速度波动平方和的 99.98% 属于中机与两侧的相对运动。这是信号方差占比，不是结构能量。将前馈限幅固定为 85 °/s，只调整 Kq 28 → 36，A 机标准差从 0.168 增至 7.464 °/s。将 Kq 固定为 36，只调前馈 85 → 100 °/s，标准差由 7.464 变为 7.747 °/s。由此可分开看增益与前馈。</p>"""
    lines=[]
    for label,pairs in [('固定 PID',[('soft','pid'),('slow','pid'),('hard','pid')]),('原 INDI 6 Hz',[('soft','prev'),('slow','prev'),('hard','prev')]),('匹配 28 / 85',[('slow',t) for t in ['j28s','p28','j28h']]),('匹配 36 / 85',[('slow','j36c')]),('匹配 36 / 100',[('slow',t) for t in ['gj35','gj70','gj140']])]:
        for key in pairs:
            if key not in keyed:continue
            r=keyed[key]
            lines.append([label,r['GJ'],show(r['freq'],1),*[show(r[j]) for j in ['A','B','C','relative_angle_pp','max_de_pp']],show(r['min_us'],0),checks(r,'slew') if key[1]!='pid' else '—',link(r)])
    body+=table('控制器 / 前馈限|GJ|主峰 Hz|σqA|σqB|σqC|相对角峰峰 °|舵面峰峰 °|升降舵余量 μs|限速拍数|时序',lines)
    body+='<p>σq 单位均为 °/s。GJ = 140 时，固定 PID 与原 INDI 的 A 机 σq 分别约 0.025 和 0.065 °/s。两种匹配方案都出现明显振荡，限制舵令变化速率的次数显著增多。即使 PWM 始终没有打到端点，也不能视作控制良好。当前 28 组仅作名义模型的对照候选，建议先保留原 6 Hz，再凭实测相对俯仰响应校核频率与阻尼。</p>'
    body+=pic('stiffness')+pic('torsion_gj70')+pic('torsion_p28')
    body+='<h3>把刚度降低能否直接关掉 6 Hz</h3><p>在原 INDI 上仅旁路输出低通，仍用 10 °/s 前馈限幅。沿用 7 s 的油门 0.23 工况，以最后 2 s 比较刚度，三组均强烈振荡。原结构直接关低通的风险并不局限于高刚度。下节的 7 s 筛选表另取最后 1 s 统计。</p>'+pic('torsion_noLP')
    return body+'<p><a href="tables/torsion.csv">分量占比、相位、频率与舵偏幅度</a>。35、140 N·m² 工况共用名义初始状态，起始阶段的最低空速 9.999972 m/s。舵效按 10–20 m/s 限幅。未为试验重新配平，结果只用于敏感性对照。</p>'

def run():
    ms=[r for r in summary if r['scenario']=='band']
    keys=['pid','prev','lp4','lp12','noLP','m6','m12','m0','p28','p36raw','p36']
    paper="""<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>三机柔性 SIL · 俯仰滤波与 INDI 整定</title>
<style>body{font:16px/1.75 "Microsoft YaHei",sans-serif;margin:0 auto;color:#193445;max-width:1180px;padding:2% 4% 6%}b,h1,h2,h3{color:#123549}h1{line-height:1.35;margin:10px 0}h2{padding-top:26px;border-top:1px solid #c9dce2;margin-top:46px}h3{margin:36px 0 12px}a{color:#005f8b;text-decoration-thickness:1px;text-underline-offset:3px}nav{display:flex;flex-wrap:wrap;gap:18px;margin-bottom:24px}small{color:#096d62;letter-spacing:1.3px}.note,aside{background:#edf7f6;padding:12px 20px;border-left:4px solid #16897c}aside{background:#fff4e8;border-color:#c47023}img{width:100%;height:auto;display:block;margin:20px auto}table{border-collapse:collapse;width:100%;font:14px/1.7 "Microsoft YaHei",sans-serif;font-variant-numeric:tabular-nums;white-space:nowrap}td,th{text-align:right;border-bottom:1px solid #d5e2e8;padding:7px 10px}th{color:white;background:#1c4258}th:first-child,td:first-child{text-align:left}tr:nth-child(even){background:#f2f7f8}tr:hover{background:#fcf1dc}.scroll{overflow:auto}code{display:block;color:#23475b;white-space:pre-wrap;background:#f1f6f7;padding:12px}summary{cursor:pointer;color:#006487}li{margin:9px 0} @media print{table{font-size:10px}img,tr{break-inside:avoid}td,th{padding:3px}.scroll{overflow:visible}}</style>
<small>CoFly　/　三机柔性　/　500 Hz　/　10–20 m/s</small>
<h1>俯仰 INDI 末端低通与 PID 响应差异</h1>
<nav><a href="Viewer.html#highStep">打开交互曲线</a><a href="#torsion">扭转刚度</a><a href="#filters">6 Hz 对照</a><a href="#chain">代码与文献</a><a href="#cases">完整工况</a><a href="#original">全部原图</a><a href="README.txt">复核方法</a></nav>
<div class="note"><b>保留原飞控的 6 Hz，匹配 28 仅作名义模型候选。</b> 原算法直接放宽低通会放大振动。匹配 28 在刚度加倍时也会强烈振荡，不能直接移植。改用经过相同测量滤波的舵偏估计，再旁路输出低通，可明显减小反向超调。阶跃起动仍需单独调整目标斜率前馈。外环 P、角加速度修正系数、舵效和舵机模型均保持原值。</div>
<p>升速后抬头，固定 PID、原 INDI、匹配 28 的最慢 t90 分别为 138、304、248 ms。低速则为 210、268、218 ms。指标只对应抬头，回落与联合机动见各工况表。内环直接反向时，高速 −5 °/s 目标下三者最深分别达到 −16.25、−6.19、−5.55 °/s。快速到达和反向超调需要分开看。</p>
<aside><b>仅供模型研究。</b> 匹配 36 在低速出现增长振动，已排除。匹配 28 不是刷机参数。不得将末端低通为 0 的试验配置单独载入现有飞控。模型没有验证这次实飞中的噪声、舵效误差和延迟变化。</aside>
"""
    paper+=torsion_section()
    paper+="""<h2 id="filters">改变最后一级滤波会怎样</h2>
<p>7 s 对照，三机从 10 m/s 启动，油门 0.23。俯仰指令 3°，2.5 s 切到 5°，4.5 s 回到 3°。图取 A 机。表中每项均取三机最不利值，角速度和舵偏取 6–7 s。小幅阶跃时仍有轻微残振。出现大幅振荡时，第一次碰到 90% 没有调参意义。</p>"""
    paper+=pic('filters')
    paper+=table('控制器|输出 Hz|匹配|前馈限 °/s|20 ms 舵令变化 °|t90 ms|超调 °|σq °/s|舵偏峰峰 °|限速拍数|余量 μs|原图',[ablate(x) for x in keys])
    paper+="""<p>比较 01、04、05，只有舵令截止频率变化。比较 05、17，只给舵偏估计加匹配滤波，就能在同样旁路末端低通时将 σq 从 81.18 降至 0.108 °/s。比较 17、38，保持 Kq = 28、角加速度修正系数 0.7、舵效不变，只把前馈斜率限值由 10 提至 85 °/s，t90 由 312 降至 220 ms。前者主要解决振动，后者主要改变起动。15、16 也说明叠加滤波并不保证改善。</p>
<h2 id="chain">反馈、指令与舵机的时间关系</h2>
<ol><li><b>测量</b>　机体 q 经过 40 Hz 二阶低通后供角速度环使用。这个信号差分再经过 20 Hz 二阶低通，作为俯仰角加速度反馈。差分会放大高频误差。</li>
<li><b>指令</b>　原 INDI 仅对目标俯仰角的差分先限幅再做 5 Hz 一阶低通。角度误差乘 5 后直接与该项相加。匹配 28 把限幅放宽至 85 °/s，匹配 36 用 100 °/s，两者仍用 5 Hz。它不限制实际 q 到这个数值。</li>
<li><b>反演</b>　q̇* = Kq(q* − qf)，Δδ = 0.7(q̇* − q̇m) / G。每架飞机各用本机空速，G = −275.768 × [clip(V,10,20) / 15]² s⁻²。10、15、20 m/s 分别约为 −122.56、−275.77、−490.25。各主对比组均未改变舵效。筛选组例外，见总表。</li>
<li><b>估计</b>　原 INDI 用 δ̂ + Δδ，匹配组用 LP20(LP40(δ̂)) + Δδ，滤波器与测量支路的两个二阶滤波器相同。匹配的是低通造成的相移，不能完全消除差分、采样、混控、延迟和真实舵面误差。</li>
<li><b>输出</b>　先限速约 800 °/s，行程 ±20°。原算法对整个舵令再做 6 Hz 一阶低通，最后复核行程。2 ms 步长下每次仅纳入约 7.01% 的新变化，单级阶跃达到 90% 约需 64 ms。在 5 Hz 信号上幅值约 0.76、相位约 −39°，在 12 Hz 上约 0.44、−60°。这些相位不能当作固定延迟直接与 10 ms 相加。</li>
<li><b>物理舵机</b>　柔性模型的升降舵为 10 ms 纯延迟（5 拍），再接 15 ms 一阶惯性，每步更新系数 2/17。INDI 估计器使用同一组时间参数，以内部浮点 PWM 驱动。模型实际舵面还经历混控和 PWM 量化。估计器在算法的并行支路中，未串接两遍物理舵机。</li></ol>
<p>固定 PID 在角速度目标变化时直接输出前馈，升速后阶跃最初 20 ms 的舵令变化约 2.25–2.45°，原 INDI 仅 0.16–0.20°，匹配 28 约 0.87–0.89°。INDI 同时受目标斜率限幅、测量反馈与随空速增大的分母影响。直接删除 6 Hz 仍在用相对更新的舵偏估计和滞后的角加速度做增量运算。三机数据支持这类时间错位是重要因素，无法把所有振动都归因于它。</p>"""
    paper+=pic('start_highStep')+pic('start_slow')
    paper+="""<h3>其他飞控怎样处理</h3><ul>
<li><a href="https://github.com/iNavFlight/inav/blob/master/src/main/fc/settings.yaml#L1322-L1327">INAV 参数定义</a>将 servo_lpf_hz 默认设为 20 Hz，<a href="https://github.com/iNavFlight/inav/blob/master/src/main/flight/servos.c#L239-L263">舵机输出函数</a>可执行二阶低通。<a href="https://github.com/betaflight/betaflight/blob/master/src/main/flight/servos.c">Betaflight</a> 也有独立舵机滤波开关，默认频率为 0。</li>
<li><a href="https://docs.px4.io/main/en/flight_stack/controller_diagrams">PX4 测量链</a>中角速度和微分量分别滤波。<a href="https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/fw_rate_control/FixedwingRateControl.cpp#L364-L381">固定翼速率控制</a>使用角加速度与前馈。<a href="https://github.com/ArduPilot/ardupilot/blob/master/libraries/AC_PID/AC_PID.cpp#L39-L55">ArduPilot AC_PID</a>区分目标、误差和微分滤波，<a href="https://github.com/ArduPilot/ardupilot/blob/master/libraries/APM_Control/AP_FW_Controller.cpp#L149-L186">固定翼速率环</a>还使用前馈。</li>
<li><a href="https://github.com/paparazzi/paparazzi/blob/master/sw/airborne/firmwares/rotorcraft/stabilization/stabilization_indi.c#L488-L518">Paparazzi 旋翼 INDI</a>用相同时间常数滤波角速度与执行器状态。<a href="https://pure.tudelft.nl/ws/portalfiles/portal/47112416/Thesis_EJJ_Smeur.pdf#page=32">Smeur 博士论文</a>讨论 INDI 时间同步。这里借鉴同步方法，具体参数由本机仿真对照选取。</li></ul>"""
    paper+='<h2 id="cases">三机闭环完整工况</h2>'
    order=['slow','longSlow','highStep','hold20','lowPair','challenge','roll20','rate','probe']
    paper+='<nav>'+''.join(f'<a href="#{sc}">{CASES[sc][0]}</a>' for sc in order)+'</nav>'
    paper+="""<p>CoFly_flexible_3_RT，三机节点分别运行 C++ 飞控。关闭空速自动控制，脚本直接给油门。每行计划按「时间 s / 滚转 ° / 俯仰 ° / 油门」排列，最后状态保持至仿真终点。不同组的解码指令逐点一致，实际空速由各次闭环产生。每组从 10 m/s 起步，最高未超过 20 m/s。匹配 36 带星号表示已排除。</p>
<p>分段滚转固定为外环 7.5、B = 1，内环 P / I / D / FF = 0.18 / 0.035 / 0.0002 / 0.1375。俯仰外环 P = 5，无外环积分，固定 PID 的 B = 1，内环 P / I / D = 0.2 / 0.3 / 0，A、B 前馈 0.5729578，C 为 0.5。原 INDI 与匹配 28 均为 Kq = 28。匹配 36 同时改变 Kq 和前馈限幅。66 号单因素试验单独核对 Kq 的影响。</p>
<p>抬头与回落均按实际解码指令量程算，t90 为指令切换后首次越过 90% 的时间。超调取 3 s 内沿指令方向越过终值的最大幅度。调整时间须进入 ±5% 且保持到窗尾至少 0.3 s。三机分别计算后取最不利值。俯仰 RMSE 从 1 s 起按三机 50 Hz 样本合并。σq 为模型机体角速度的标准差。驻留试验取 18–30 s，其余表格取最后 2 s，筛选工况取最后 1 s。</p>
<p>副翼与升降舵余量按全程所有对应通道距 PWM 端点的最小值。限速拍数为三机合计的 INDI 内部舵令步长裁剪数，每拍 2 ms。行程限幅、内部限速和物理 PWM 触边分别计数。控制器反馈、舵偏与 PWM 的原始数据按 500 Hz 保存，解码目标、整机滚转角和分段内部量按 50 Hz 保存。原图不做二次平滑。</p>"""
    for sc in order:paper+=test(sc)
    paper+='<h2 id="original">全部算例 · 逐次原图与条件</h2>'
    paper+='<p>'+str(len(cfg))+' 次独立仿真记录。原 INDI 在名义刚度下的六个姿态对比工况和单独角加速度激励沿用上轮同配置记录，已核对指令、参数与原始时间轴。其余为此次运行。另有无注入复核，见 README。点击原图查看全程，FIG 可在 MATLAB 放大。0 Hz 表示旁路，匹配列 1 表示两级舵偏估计滤波。表中时间参数仅为 INDI 估计器，物理舵机固定 10 + 15 ms。</p>'
    paper+='<p>粗筛、细筛、前馈、匹配搜索分别为 26,400、2,113、14,112、14,976 个候选组合，使用简化轴模型，仅做筛选。三机柔性 SIL 决定保留或排除。低速 7 s 对照条件见上方，各组均从相同设定启动。</p>'
    allrows=[]
    for d,r in zip(cfg,summary):
        assert r['id']==d['id']
        data=[d[t] for t in ('Kq','Ka','G15','Hz','acc','ref','slope','paired','delay','tau')] if d['profile']!='pid' else ['—']*10
        p=d['file'].replace('response.csv','schedule.csv')
        allrows.append([link(d),CASES[d['scenario']][0],d['profile'],d['GJ'],scale(r),*data,show(r['tail_q']),r['satA']+' / '+r['satE'],f'<a href="{d["file"]}">响应</a> · <a href="{p}">内部</a>'])
    paper+=table('图号|工况|组别|GJ|空速|Kq|修正|G15|末端 Hz|角加速 Hz|前馈 Hz|限 °/s|匹配|延迟 ms|惯性 ms|σq|触端拍 A/E|CSV',allrows)
    paper+='<p>'+ '　'.join(f'<a href="tables/{key}.csv">{label}</a>' for key,label in zip(['conditions','metrics','checks','steps','dwell','probe'],['完整条件','全程指标','逐机检查','阶跃响应','驻留与频谱','内环激励']))+'</p></html>'
    (root/'Report.html').write_text(paper,encoding='utf8')
if __name__=='__main__':run()
