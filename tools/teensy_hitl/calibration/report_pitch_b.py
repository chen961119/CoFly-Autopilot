"""Produce the self-contained B_loop_pitch supplement from this measured run set."""
from pathlib import Path
import csv, base64, sys
from collect_pitch_b import getcsv,scenarios
from html import escape

def render(root):
    rows=getcsv(root/'tables/metrics.csv')
    speed=getcsv(root/'tables/speed.csv')
    terms=getcsv(root/'tables/integral.csv')
    conditions=getcsv(root/'tables/conditions.csv')
    assert len(rows)==len(conditions)==16 and len(terms)==48 and len(speed)==4
    assert [int(v['ele_ticks']) for v in rows]==[0,677]+[0]*14
    assert [int(v['ail_ticks']) for v in rows]==[498,469]+[0]*14
    assert all(float(rows[j]['pitch_rmse'])>float(rows[j+1]['pitch_rmse']) for j in range(4,16,2))
    css=(root/'report.css').read_text(encoding='utf8')+"""
    body{max-width:1110px;margin:auto;padding-top:1.4em;font-size:16px}h2{margin-top:1.9em}h1{margin-bottom:.5em}
    .intro{background:#e9f4f4;border-left:4px solid #00796d;padding:.75em 1.1em}
    nav,.links{display:flex;gap:.4em 1.3em;flex-wrap:wrap;align-items:center;margin:.6em 0}
    .links a{background:#e6f2f5;border-radius:.35em;text-decoration:none;padding:.15em .8em}figure img{width:100%;cursor:zoom-in}
    .pair{display:grid;grid-template-columns:1fr 1fr;gap:.8em}.pair figure{min-width:0}summary{cursor:pointer;color:#006477;font-weight:bold}details{margin:.7em 0}
    .spec{color:#365768;font-size:.95em}td,th{font-variant-numeric:tabular-nums;padding:.55em .44em}tbody tr.red{color:#922f18;background:#fff1ed}
    dialog{max-width:97vw;max-height:94vh;border:0;overflow:auto;padding:0}dialog img{cursor:zoom-out;max-width:none}dialog::backdrop{background:#17344cd0}
    @media(max-width:800px){.pair{grid-template-columns:1fr}.tab{overflow-x:auto}}
    @media print{dialog,nav,.links{display:none}.pair{display:block}figure{page-break-inside:avoid}figure img{object-fit:contain}}
    """
    def image(file,caption):
        d=base64.b64encode((root/file).read_bytes()).decode('ascii')
        return f'<figure><img loading="lazy" src="data:image/png;base64,{d}" alt="{caption}" tabindex="0"><figcaption>{caption}</figcaption></figure>'
    def table(cols,data):
        return '<div class="tab"><table><thead><tr>'+''.join('<th>'+v+'</th>' for v in cols)+'</tr></thead><tbody>'+''.join(
            ('<tr class="red">' if '469 / 677' in cell else '<tr>')+''.join(f'<td>{x}</td>' for x in cell)+'</tr>' for cell in data)+'</tbody></table></div>'
    def number(row,key,d=3):return f"{float(row[key]):.{d}f}"
    def filelinks(k):
        id=f'{k:02d}'
        return f'<a href="original/{id}.png">{id} PNG</a>　<a href="original/{id}.fig">MATLAB FIG</a>'
    def compare(k):return f'<a href="Compare.html#{k:02d}-{k+1:02d}">{rows[k-1]["variant"].upper()}　{k:02d} / {k+1:02d} 叠加与放大</a>'
    parts=[f"""<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
    <title>第 04 组补测 · PID7 与 PID9 的俯仰角速度目标滤波</title><style>{css}</style></head><body id="top">
    <a id="home" href="#top">回到目录</a><div class="spec">三机柔性 SIL　／　第 04 组补测　／　16 次独立闭环运行</div>
    <h1>俯仰角速度目标权重从 0.1 改回 1</h1>
    <div class="intro"><strong>PID9 在本轮四个工况下可以保留 B = 1 作为仿真基线。</strong> 三个机动工况俯仰误差均有下降，升速过程中未见大幅持续振荡或舵令触限。PID7 的常速跟踪也有改善，但高速时出现强烈的 13.4 Hz 俯仰振荡，升降舵触限 677 拍。这个结论限于本轮 10 ms、500 Hz 模型。</div>
    <nav><a href="#speed">42 s 升速</a><a href="#challenge">18 s 大指令</a><a href="#train">12 s 跟踪</a><a href="#extended">26 s 联合</a><a href="#terms">P 与 I</a><a href="#original">逐次原图</a><a href="Compare.html">交互对比</a><a href="tables/conditions.csv">条件表</a></nav>
    <p>校正后的 552 状态柔性三机从 10 m/s 配平开始。分段滚转 PID、俯仰 PID、直通油门、本地副翼差动阻尼开启，固定构型目标 0°。副翼与升降舵纯延迟均为 10 ms，升降舵惯性时间常数 15 ms。控制和舵面更新周期均为 2 ms。A 为中机，B、C 为两侧。下文 B 单独用作数值时指 B_loop_pitch。</p>
    <p>每架机核对了 141 个参数。各方案内只有 B_loop_pitch 改变。外环先用俯仰误差生成角速度目标并完成运动学变换，之后执行 q<sub>ref</sub>[k] = (1 − B) q<sub>ref</sub>[k−1] + B q<sub>cmd</sub>[k]，首拍直通。B = 0.1 对应约 19 ms 时间常数，B = 1 直通。它同时影响反馈误差和前馈。两套 PID 之间还有多项增益差异。</p>"""]
    parts.append(table(['方案','滚转权重','滚转外环 P','滚转 P / I / D / FF','俯仰外环 P','俯仰 P / I / D / FF'],[
        ['PID7','0.07','9','0.31 / 0.035 / 0.0005 / 0.095','5.6','0.25 / 0.36 / 0 / 0.31'],
        ['PID9','0.10','9','0.18 / 0.035 / 0.0002 / 0.1375','5.6','0.13 / 0.27 / 0 / 0.31']]))
    parts.append('<p class="spec">点图可看原尺寸，点击大图或按 Esc 返回。全程图每列采用独立纵轴，蓝色为 0.1，橙色为 1。所有全程曲线按源采样率逐点绘制。三机运动与舵面 500 Hz，整机滚转和姿态指令 50 Hz。触限按任一机该类 PWM 到达端点计，每类每拍最多一次。实角由模型的舵机输出取得。</p>')
    for j,(sc,title) in enumerate(zip(scenarios,['升速与收油','大指令','短程跟踪','联合机动'])):
        offset=j*4
        meta=conditions[offset]
        section=rows[offset:offset+4]
        parts.append(f'<h2 id="{sc}">{int(float(meta["时长_s"]))} s　{title}</h2>')
        parts.append('<div class="spec">指令依次为时刻 (s) / 滚转 (°) / 俯仰 (°) / 油门，保持到下一个时刻。偏航指令为零。</div><p>'+meta['指令_秒_滚转度_俯仰度_油门'].replace('  ','　·　')+'</p>')
        parts.append(image('overview/'+sc+'.png',title+'的整段响应与舵面余量。左右列按各自量程显示。'))
        parts.append('<div class="links">'+compare(offset+1)+compare(offset+3)+'</div>')
        parts.append(table(['编号','方案','B','最高空速 (m/s)','滚转 RMSE (°)','俯仰 RMSE (°)','副翼 / 升降舵触限拍','最小余量 (μs)'],[
            [f'<a href="original/{x["id"]}.png">{x["id"]}</a>',x['variant'].upper(),x['B'],number(x,'Vmax',2),number(x,'roll_rmse',4),number(x,'pitch_rmse',4),
             x['ail_ticks']+' / '+x['ele_ticks'],number(x,'ail_min_us',0)+' / '+number(x,'ele_min_us',0)] for x in section]))
        if sc=='speed':
            parts.append('<h3>高速段的三机振型</h3>')
            parts.append(image('overview/modes.png','29.0～29.8 s 的 PID7 局部波形。左右两列的时轴和纵轴范围一致。'))
            parts.append(table(['编号','28～30 s A 均速 (m/s)','单机最大俯仰峰峰值 (°)','最大 p 标准差 (°/s)','最大 q 标准差 (°/s)'],[
                [x['id'],number(x,'air',2),number(x,'theta_pp_max',4),number(x,'p_worst_std'),number(x,'q_worst_std')] for x in speed]))
            parts.append("""<p>峰峰值取 28～30 s 各机各自峰峰值的最大值。p、q 的最大标准差在 12～38 s 内按不重叠 1 s 窗口、分机取总体标准差，再取最大值。收油后振荡衰减，单看最后两秒会漏判。</p>
            <p><strong>PID7 在两种设置下都有约 6.2 Hz 的两侧反相滚转。</strong> 28～30 s 两组的 B、C 机 p 主频相位相差约 180°，整机滚转误差却都很小。B = 1 时主导的 q 频率约 13.4 Hz，B、C 机相差约 0.02°，中机和 B 机相差约 176°。此振型有别于此前两侧反相的约 7.5 Hz 俯仰。</p>
            <p>02 号在 26～28 s 已出现 13.4 Hz 俯仰分量。28.452 s、A 机 25.83 m/s 时升降舵首次触限，28.640 s 副翼首次触限。01 号副翼在 28.654 s 首次触限，升降舵全程有余量。首次触限速度随油门轨迹和振幅积累而变。</p>
            <p class="spec">按 2 s 滑窗去线性趋势，加周期 Hann 窗。2～40 Hz 内取两侧 p 或三机 q 幅值平方和最大频点，再在该频点计算相位差。频率网格 0.05 Hz，2 s 窗本身的频率间距为 0.5 Hz。PID9 只出现小幅波动，不凭小信号的频谱最大值判定振荡。</p>""")
        else:
            diffs=[100*(1-float(section[i+1]['pitch_rmse'])/float(section[i]['pitch_rmse'])) for i in (0,2)]
            parts.append(f'<p>改回 B = 1 后，PID7、PID9 的俯仰 RMSE 分别下降 {diffs[0]:.1f}%、{diffs[1]:.1f}%。四次均未触及副翼或升降舵端点。</p>')

    parts.append("""<h2 id="terms">积分增益要小于比例增益吗？</h2>
    <p><strong>两者量纲不同，通用的 PID 公式没有规定 Ki ≤ Kp。</strong> 对本机俯仰角速度环，P = Kp e，I = Ki × clip(Σ e Δt, −0.8, 0.8)，其中 e 为目标 q 与滤波后的实测 q 之差。Ki / Kp 的单位是每秒。采用秒作时间单位时，要求 Ki 数值不超过 Kp，相当于额外要求积分时间 Ti = Kp / Ki 至少 1 s。此限制需要由闭环性能支持。</p>
    <p>误差恒定、初始积分为零且未触及限幅时，Ti 近似等于积分输出累积到与比例输出相等的时间。积分累计的是过去的偏差。当前误差接近零时，比例输出会减小，积分输出仍可维持补偿。</p>""")
    parts.append(table(['俯仰角速度内环','Kp','Ki','Ti (s)','每 2 ms 的 ΔI / P','积分输出限幅'],[
        ['12 月 23 日柔性','0.20','0.15','1.333','0.150%','±0.120'],
        ['PID7','0.25','0.36','0.694','0.288%','±0.288'],
        ['PID9','0.13','0.27','0.481','0.415%','±0.216']]))
    parts.append(image('overview/terms.png','A 机 42 s 全程。上、下行的纵轴量程不同，同一行采用相同量程。'))
    parts.append(table(['编号','内环','B','全程 |P| 最大','全程 |I| 最大','|I| 最大占限幅','28～30 s P 标准差','28～30 s I 标准差'],[
        [v['id'],v['variant'].upper(),v['B'],number(v,'P_absmax',4),number(v,'I_absmax',4),number(v,'I_percent',1)+'%',number(v,'P_std_28to30',5),number(v,'I_std_28to30',5)] for v in terms if v['board']=='A' and v['scenario']=='speed']))
    parts.append("""<p>本次两方案 Kd 都是 0。按 50 Hz 飞控日志逐点计算 P = Kp (qref − qf)，FF = Kff qref，估计 I = PID 总输出 − P − FF。这里是控制器输出单位，实际舵角和 PWM 另看时程。日志小数精度会引入微小残差。该统计只覆盖记录时刻。</p>
    <p>02 号 28～30 s，A 机 I 和 P 的标准差之比约 1.9%。高频段 P 波动明显大于 I。04 号大部分时段 I 的绝对值却比 P 大，舵面仍有余量。这两种现象可以同时成立。PID9 的积分时间更短，仅凭 Ki 与 Kp 数字的大小无法确定是否引起振荡。这轮没有单独扫 Ki。</p>
    <p>参数形式见 <a href="https://www.mathworks.com/help/control/ug/discrete-time-proportional-integral-derivative-pid-controller.html">MathWorks 离散 PID 的并联式与标准式</a>。<a href="https://ardupilot.org/plane/docs/new-roll-and-pitch-tuning.html#i-term">ArduPilot Plane 固定翼调参指南</a>按自身前馈参数选取 I 的起点，<a href="https://github.com/ArduPilot/ardupilot/blob/master/libraries/APM_Control/AP_PitchController.cpp">其俯仰控制器的默认值</a>也有 P = 0.04、I = 0.15 的例子。不同飞控的信号单位、归一化和限幅条件不同，不能直接套用这些数字。</p>
    <h2 id="original">16 次独立仿真原图</h2>
    <p>每张 PNG 与同号 FIG 配套，展开可直接看图。全部模拟从零时刻开始。滚转 RMSE 按整机角度全程计算。俯仰 RMSE 沿用第 04 组，从 1 s 起按 50 Hz 主机指令与三机各自俯仰角的误差合算。侧机本地俯仰目标有 0.001 rad 通信量化，各配对的同一架飞机收到的指令一致。</p>""")
    for i in range(0,16,2):
        a,b=rows[i:i+2]
        parts.append(f'<details><summary>{a["id"]} / {b["id"]}　{a["scenario"]}　{a["variant"].upper()}　左 B = 0.1，右 B = 1</summary><div class="links">{filelinks(i+1)}　{filelinks(i+2)}　{compare(i+1)}</div><div class="pair">')
        for x in [a,b]:
            parts.append(image('original/'+x['id']+'.png',x['id']+' 号　B = '+x['B']))
        parts.append('</div></details>')
    parts.append("""<h2>复核与适用范围</h2>
    <p>八次 B = 0.1 的 tracking.csv、response.csv 与第 04 组原始记录逐字节相同。每次独立运行均核对三节点加载、控制器选择、完整步数和时间轴。旧时序的 30 ms 延迟或 50 Hz 保持不在本轮范围内。12 月 23 日缺少可用的实飞 Logger，这些结果只用于 SIL 对比。</p>
    <nav><a href="tables/runs.csv">原编号与新会话</a><a href="tables/metrics.csv">全程指标</a><a href="tables/windows.csv">升速逐窗</a><a href="tables/integral.csv">三机 P 和 I</a><a href="README.md">复算说明</a></nav>
    <dialog><img alt="放大图"></dialog>
    <script>
    const dlg=document.querySelector('dialog');
    for(const i of document.querySelectorAll('figure img')){
      i.title='单击放大';
      i.onclick=()=>{const big=dlg.querySelector('img');big.src=i.src;big.alt=i.alt;dlg.showModal();dlg.scrollTo(0,0)};
      i.onkeydown=e=>{if(e.key==='Enter')i.click()};
    }
    dlg.onclick=()=>dlg.close();
    </script></body></html>""")
    (root/'Report.html').write_text('\n'.join(parts),encoding='utf8')
if __name__=='__main__':render(Path(sys.argv[1]) if len(sys.argv)>1 else Path('.'))
