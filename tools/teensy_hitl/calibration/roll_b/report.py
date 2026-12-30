"""Render the fixed-pitch comparison from checked SIL traces and figures."""
from pathlib import Path
from analyse import records,SCENARIOS
import sys,base64

def render(base):
    rows,conditions,steps,windows,events=[records(base/'tables'/(k+'.csv')) for k in ('metrics','conditions','steps','windows','aileron_events')]
    assert len(rows)==len(conditions)==20 and len(steps)==52
    assert sum(int(r['satA']) for r in rows)==19 and int(rows[1]['satA'])==19
    assert all(int(r['satE'])==0 and float(r['maxV'])<=20 for r in rows)
    css=(base/'report.css').read_text(encoding='utf8')+"""
    body{max-width:1140px;padding-top:1.3em}h1{margin-top:.35em}h2{margin-top:1.6em}.intro{background:#eaf5f6;border-left:4px solid #25897f;padding:.75em 1em}nav{display:flex;gap:.4em 1.2em;flex-wrap:wrap;margin:1em 0}.sub{font-size:.92em;color:#415d6d}.tab{overflow:auto}td,th{padding:.48em .56em}tr{font-variant-numeric:tabular-nums}
    figure img{width:100%;cursor:zoom-in}dialog{border:0;padding:0;max-width:96vw;max-height:95vh;overflow:auto}dialog img{max-width:none;cursor:zoom-out}dialog::backdrop{background:#153349cc}summary{cursor:pointer;font-weight:600;color:#076b78;padding:.5em 0}.pair{display:grid;grid-template-columns:1fr 1fr;gap:1em}.pair figure{min-width:0}
    @media(max-width:740px){.pair{grid-template-columns:1fr}}@media print{dialog,nav{display:none}img{object-fit:contain}}
    """
    def image(file,caption):
        d=base64.b64encode((base/file).read_bytes()).decode('ascii')
        return f'<figure><img loading="lazy" src="data:image/png;base64,{d}" alt="{caption}" tabindex="0"><figcaption>{caption}</figcaption></figure>'
    def table(cols,data):
        return '<div class="tab"><table><thead><tr>'+''.join('<th>'+v+'</th>' for v in cols)+'</tr></thead><tbody>'+''.join(
            '<tr>'+''.join(f'<td>{x}</td>' for x in cell)+'</tr>' for cell in data)+'</tbody></table></div>'
    def f(row,key,d=3):return f"{float(row[key]):.{d}f}"
    def link(r):return f'<a href="original/{r["id"]}.png">{r["id"]}</a>'
    def compare(a,b,text):return f'<a href="Compare.html#{a:02d}-{b:02d}">{text}</a>'
    def win(i):return [x for x in windows if int(x['id'])==i and int(x['start']) in range(18,30,2)]
    peak=max(float(x['maxV']) for x in rows)
    h=[f"""<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
    <title>三机分段滚转 · 实飞俯仰基准与 20 m/s 限制</title><style>{css}</style></head><body id="top">
    <a id="home" href="#top">回到目录</a><div class="sub">校正柔性三机　／　分段滚转 PID　／　20 次独立闭环 SIL</div>
    <h1>固定俯仰参数，比较滚转角速度目标权重</h1>
    <div class="intro"><strong>两轴权重均为 1 时，建议优先把 PID9 用作下一轮仿真基准。</strong> PID7 在机动中跟踪误差较小，±8° 反向时却出现 19 拍副翼触限，接近空速上限时还出现两侧反向滚转波动增大的现象。PID9 在五个工况均无舵面指令触限。实飞反馈的较高速度俯仰振荡仍需独立验证。</div>
    <nav><a href="#challenge">大指令反向</a><a href="#speed20">升速驻留</a><a href="#roll20">接近上限的滚转</a><a href="#train">常规阶跃</a><a href="#extended">联合机动</a><a href="#original">20 组原图</a><a href="Compare.html">交互对照</a></nav>
    <p>俯仰沿用 12 月 23 日柔性 1 记录的参数，只有角速度内环 Ki 从 0.15 微调至 0.16。此值为本次仿真假设，未据此更改实机。俯仰外环 Kp 按 A/B/C 分别为 3.1、3.6、3.6。内环 Kp = 0.20、Kd = 0，前馈分别为 0.5729578、0.5729578、0.50。三机 B_loop_pitch = 1。</p>
    <p>PID7、PID9 在下文只代表滚转参数。原权重沿用各自的候选值。每对只改 B_loop_roll，其他 140 个参数逐机相同。滚转外环 Kp 都是 9，Ki 都是 0，分段控制器在 A 机计算。B、C 为两侧飞机。</p>"""]
    h.append(table(['滚转方案','B_loop_roll','内环 Kp','Ki','Kd','Kff'],[['PID7','0.07 → 1','0.31','0.035','0.0005','0.095'],['PID9','0.10 → 1','0.18','0.035','0.0002','0.1375']]))
    h.append(f"""<p class="sub">校正后的三机柔性对象，10 m/s 配平起步，固定构型目标 0°，直通油门，增稳模式，本地副翼差动阻尼开启。控制与舵面更新 500 Hz，副翼和升降舵纯延迟均为 10 ms，升降舵惯性时间常数 15 ms。三机中最高实得空速 {peak:.3f} m/s。所有滚转和俯仰指令以机上解码记录为准。点图可按原尺寸查看，表中编号对应本报告原图。</p>""")
    h.append('<h2>两轴 B 均为 1 的直接对比</h2>')
    h.append(table(['指标','PID7','PID9'],[
        ['±8° 大指令工况全程滚转 RMSE (°)',f(rows[1],'roll_rmse'),f(rows[3],'roll_rmse')],
        ['±8° 工况副翼触限累计时间 (ms)',2*int(rows[1]['satA']),2*int(rows[3]['satA'])],
        ['±5° 常规阶跃全程滚转 RMSE (°)',f(rows[5],'roll_rmse'),f(rows[7],'roll_rmse')],
        ['接近上限时 ±5° 机动与回零滚转 RMSE (°)',f(rows[17],'active_rmse'),f(rows[19],'active_rmse')],
        ['接近上限机动后末 2 s 最大单机滚转角速度标准差 (°/s)',f(rows[17],'tail_p_std'),f(rows[19],'tail_p_std')]]))
    h.append('<p class="sub">原始文件记录的 roll_controller 和 flight_mode 均为 0。为比较分段滚转，本次在仿真中都设为 1。仅依据参数文件无法确认当天飞行中途选择的模式。按现有固件格式转换和本轮调参的逐项差异见 <a href="tables/param_diff.csv">参数差异表</a>。</p>')
    titles=['大指令反向','常规阶跃','联合机动','升速驻留','接近空速上限时的滚转']
    for j in (0,3,4,1,2):
        i=j*4
        sc=list(SCENARIOS)[j]
        meta=conditions[i]
        group=rows[i:i+4]
        h.append(f'<h2 id="{sc}">{titles[j]}　{meta["时长_s"]} s</h2>')
        h.append('<div class="sub">依次为时刻 (s) / 滚转 (°) / 俯仰 (°) / 油门，偏航指令为零，给定保持到下一时刻。</div><p>'+meta['指令_秒_滚转度_俯仰度_油门'].replace('  ','　·　')+'</p>')
        h.append(image('overview/'+sc+'.png',titles[j]+'。左列 PID7，右列 PID9，橙色为 B_loop_roll = 1。'))
        h.append('<nav>'+compare(i+1,i+2,'PID7 原权重与 1')+compare(i+3,i+4,'PID9 原权重与 1')+compare(i+2,i+4,'两轴权重都为 1 时对照')+'</nav>')
        h.append(table(['编号','滚转','权重','三机最高空速 (m/s)','滚转 RMSE (°)','俯仰 RMSE (°)','最小 PWM 余量 (μs)','触限拍数'],[
            [link(x),x['pid'].upper(),x['B'],f(x,'maxV'),f(x,'roll_rmse',4),f(x,'pitch_rmse',4),f(x,'minA',0)+' / '+f(x,'minE',0),x['satA']+' / '+x['satE']] for x in group]))
        h.append('<p class="sub">余量与触限依次为副翼 / 升降舵。各类每拍只计一次。滚转 RMSE 取全程整机滚转角，俯仰 RMSE 按主机目标与三机各自的俯仰角在 1 s 后合算，二者均按 50 Hz 指令采样时刻统计。</p>')
        if sc=='challenge':
            h.append(image('overview/reverse.png','第 5 秒反向。上两行用 50 Hz 记录，下两行用 500 Hz 记录，时间范围见横轴。'))
            h.append("""<h3>副翼在中等空速触限的过程</h3>
            <p>02 号第 5 秒 A 机空速约 14.33 m/s。在 5.000 s、5.010 s 各有一拍触限，5.020～5.052 s 另有连续 17 拍。B 机左副翼和 C 机右副翼的触限时刻部分重合，合并后累计 38 ms，最长连续 34 ms。C 机右副翼相对初始配平的最大实际偏角从 20.80° 增至 23.24°，出现在 5.068 s。触限指 PWM 到达标定端点，不能从偏角曲线单独推断机械饱和。</p>
            <p>滚转外环输出经限幅后，角速度目标按 p_ref[k] = (1 − B) p_ref[k−1] + B p_cmd[k] 递推。B = 1 取消此处的平滑。内环前馈用 p_ref，微分项对角速度误差差分，因而换向瞬间会一起响应。分段混控使用每段的 PID 输出。在 5.000 s 的记录中，PID7 的 BA 目标角速度从原方案 −8.98°/s 变为 −91.58°/s，BA 控制量由 −0.079 变为 −1.023。该现象符合突变指令引起输出增大的机制，单独的 D 项贡献未在 500 Hz 记录。</p>""")
        if sc in ('challenge','train','roll20'):
            start={'challenge':5,'train':4,'roll20':21}[sc]
            rev=[x for x in steps if x['scenario']==sc and int(x['start'])==start]
            h.append(f'<h3>{start} s 反向阶跃</h3>')
            h.append(table(['编号','到 10% (ms)','到 90% (ms)','10%～90% (ms)','超调 (°)','两侧反相分量峰值 (°/s)','最大副翼偏角变化 (°)'],[
                [link(x),x['t10_ms'],x['t90_ms'],x['rise10_90_ms'],f(x,'overshoot_deg'),f(x,'peak_opp',2),f(x,'max_da',2)] for x in rev]))
            h.append(f'<p class="sub">解码指令平台为 {f(rev[0],"initial")}° → {f(rev[0],"goal")}°。从指令开始变化算到整机首次跨过相应比例，时间分辨率 20 ms。超调为随后的 3 s 内沿阶跃方向超过最终平台的最大值。两侧反相分量采用原项目定义 (pB − pC) / 4。</p>')
            h.append('<p>相对各自原权重，B = 1 使两组首次跨过 10% 的时间提前 20 ms，但首次达到 90% 晚了 20～40 ms。整段均方根误差略有下降，不能据此说整个阶跃都变快了。</p>')
        if sc=='speed20':
            h.append(image('overview/sides.png','B、C 两侧机的滚转角速度。前两行完整时程，末行放大 28～29 s，六幅图纵轴量程一致。'))
            tab=[]
            for x in group:
                z=win(int(x['id']))
                tab.append([link(x),f"{min(float(u['Vmin']) for u in z):.3f}～{max(float(u['Vmax']) for u in z):.3f}",f(z[0],'p_std'),f(z[-1],'p_std'),f(z[-1],'opp_std'),f(z[-1],'phi_ptp')])
            h.append(table(['编号','18～30 s 三机空速 (m/s)','18～20 s σp','28～30 s σp','28～30 s σ反相','28～30 s 整机滚转峰峰值 (°)'],tab))
            h.append("""<p>σp 为三机各自滚转角速度总体标准差中的最大值，σ反相为 (pB − pC) / 4 的总体标准差，单位 °/s。14 号在驻留段两侧滚转波动有增长，28～30 s 两侧约 6.15 Hz 的主频分量接近反相，整机滚转角变化仍很小。单看整机滚转 RMSE 会漏掉这种运动。收油后波动减小，仅据此不能判定稳定边界。</p>
            <p class="sub">驻留初次试跑用 16.96 s 减油，实测最高 20.013 m/s，已整次排除。四次正式结果统一在 16.40 s 减油，空速按三机 500 Hz 记录核验。没有删去任一正式运行的超限采样。</p>""")
        if sc=='roll20':
            h.append('<h3>单独统计滚转机动与回零的 18～30 s</h3>')
            h.append(table(['编号','三机最低空速 (m/s)','滚转 RMSE (°)','末 2 s 反相分量标准差 (°/s)','末 2 s 最大单机滚转角速度标准差 (°/s)'],[[link(x),f(x,'Vlo_active'),f(x,'active_rmse'),f(x,'tail_opp_std'),f(x,'tail_p_std')] for x in group]))
            h.append('<p>前 18 s 用于升速，24 s 的滚转指令已回到零。末 2 s 可检查机间波动是否仍然存在。该组接近速度上限的指令为 ±5°，没有覆盖接近 20 m/s 时的 ±8° 反向。</p>')
    h.append('<h2>两侧飞机的滚转角速度是否同相</h2>')
    h.append(table(['编号','28～30 s 工况','B 机标准差 (°/s)','C 机标准差 (°/s)','联合主峰 (Hz)','相位差绝对值 (°)'],
        [[link(x),'升速驻留' if x['scenario']=='speed20' else '滚转回零后',f(x,'std_pB'),f(x,'std_pC'),f(x,'peak_hz',2),f(x,'abs_phase_deg',1)] for x in records(base/'tables/spectra.csv')]))
    h.append('<p>两侧的主要波动接近反相，差别主要在幅度。标准差使用原始角速度。频谱分析单独去线性趋势，加周期 Hann 窗，以两侧功率之和最大处估算主频和相位差。2 s 短窗的固有频率分辨率约 0.5 Hz，补零后的 0.05 Hz 网格只用于定位峰值。<a href="tables/spectra.csv">频谱数据</a></p>')
    h.append("""<h2 id="original">20 组全程仿真原图</h2>
    <p>展开任一组可查看逐次原图，点击图像放大。每次运行各有一张 PNG 原图和一份可在 MATLAB 中打开的 FIG。交互页可在同一时间轴上对比两次运行，拖选局部查看每片副翼和每段控制量。</p>""")
    for i in range(0,20,2):
        pair=rows[i:i+2]
        h.append(f'<details><summary>{i+1:02d}、{i+2:02d}　{titles[i//4]}　{pair[0]["pid"].upper()}　B = {pair[0]["B"]} 与 1</summary>')
        h.append(compare(i+1,i+2,'交互叠加与局部放大')+'<div class="pair">')
        for x in pair:
            k=x['id']
            h.append('<div>'+image(f'original/{k}.png',f'{k}　{x["pid"].upper()}　B_loop_roll = {x["B"]}')+
                     f'<a href="original/{k}.png">打开 PNG</a>　<a href="original/{k}.fig">MATLAB FIG</a></div>')
        h.append('</div></details>')
    h.append("""<h2>证据范围与复核</h2>
    <p>组内改变滚转权重能比较平滑作用。PID7 与 PID9 之间的比例、微分及前馈均有变化，无法归因给某一项。本轮没有改变俯仰积分做对照，因此无法判断 0.16 相比 0.15 的优劣。未验证旧式 50 Hz PWM、额外时延、阵风及模型参数偏差，实飞机身振荡原因仍未确定。本报告仅用于选择后续仿真基准。</p>
    <nav><a href="tables/conditions.csv">完整条件</a><a href="tables/metrics.csv">全程指标</a><a href="tables/steps.csv">52 个阶跃</a><a href="tables/windows.csv">2 秒滑窗</a><a href="tables/channels.csv">逐片副翼</a><a href="tables/aileron_events.csv">触限时刻</a><a href="tables/runs.csv">运行编号</a><a href="README.md">复核说明</a></nav>
    <dialog id="zoom" aria-label="原尺寸图像，点击关闭"><img alt="放大图"></dialog>
    <script>
    const dlg=document.querySelector('dialog'),full=dlg.querySelector('img');
    for(const img of document.querySelectorAll('figure img')){
        img.onclick=()=>{full.src=img.src;full.alt=img.alt;dlg.showModal();dlg.scrollTo(0,0)};
        img.onkeydown=e=>{if(e.key==='Enter')img.click()};
    }
    dlg.onclick=()=>dlg.close();
    window.addEventListener('beforeprint',()=>document.querySelectorAll('details').forEach(d=>d.open=true));
    </script></body></html>""")
    (base/'Report.html').write_text('\n'.join(h),encoding='utf8')

if __name__=='__main__':render(Path(sys.argv[1]) if len(sys.argv)>1 else Path('.'))
