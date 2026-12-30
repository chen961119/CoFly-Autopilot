"""Offline report of the three parameter sets with a fixed roll loop."""
import sys,base64
from pathlib import Path
from analyse import rows,CASES,LABELS
NAMES=['定油门抬头与回落','升速后抬头与回落','滚转与俯仰联合机动','俯仰保持 3° 升速驻留']
def render(out):
    m,c,steps,w=[rows(out/'tables'/(a+'.csv')) for a in ('metrics','conditions','steps','windows')]
    assert len(m)==len(c)==12 and len(steps)==36 and len(w)==318
    assert all(float(x['peak_V'])<=20 and int(x['sat_ele'])==0 and int(x['sat_ail'])==0 for x in m)
    def f(x,k,d=3):return f'{float(x[k]):.{d}f}'
    def pic(src,cap):
        raw=base64.b64encode((out/(src+'.png')).read_bytes()).decode('ascii')
        return f'<figure><img src="data:image/png;base64,{raw}" alt="{cap}" tabindex="0" loading="lazy"><figcaption>{cap}　<a href="{src}.png">原尺寸</a></figcaption></figure>'
    def table(cols,rr):
        return '<div class="tab"><table><thead><tr>'+''.join('<th>'+s+'</th>' for s in cols)+'</tr></thead><tbody>'+''.join('<tr>'+''.join(f'<td>{v}</td>' for v in row)+'</tr>' for row in rr)+'</tbody></table></div>'
    def win(i,t):return next(x for x in w if int(x['id'])==i and int(x['start'])==t)
    def item(i,st):return [x for x in steps if int(x['id'])==i and int(x['start'])==st]
    def time(g):
        vals=[int(x['t90_ms']) for x in g if x['t90_ms']]
        if len(vals)<3:return '4 s 内未全部达到'
        return str(max(vals)) if min(vals)==max(vals) else f'{min(vals)}～{max(vals)}'
    h=['''<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>三机俯仰对比与积分核查</title>
    <style>body{max-width:1120px;padding:24px 4% 75px;margin:auto;color:#19354b;font:16px/1.72 "Microsoft YaHei","Segoe UI",sans-serif}h1{font-size:2em;line-height:1.3;margin:.3em 0}h2{border-top:2px solid #176a79;padding-top:.55em;margin-top:1.6em}strong,h2,a{color:#075c6e}nav{display:flex;gap:.6em 1.2em;flex-wrap:wrap;margin:12px 0}a{text-underline-offset:3px}.lead{border-left:4px solid #078679;background:#ebf7f6;padding:12px 20px}.tab{overflow:auto}table{font-variant-numeric:tabular-nums;font-size:.96em;width:100%;border-collapse:collapse}td,th{padding:.5em .6em;text-align:left;white-space:nowrap;border-bottom:1px solid #dae4ec}th{background:#143b52;color:white}tr:nth-child(even){background:#f1f6f9}figure{margin:1em 0}figure img{width:100%;cursor:zoom-in}figcaption,.note{color:#446579;font-size:.91em}summary{cursor:pointer;color:#075c6e;font-weight:bold;padding:7px}dialog{max-width:96vw;max-height:95vh;overflow:auto;border:none;padding:0}dialog img{cursor:zoom-out}dialog::backdrop{background:#081625d0}#nav{position:fixed;bottom:12px;right:15px;padding:6px;background:#174355;color:#fff;text-decoration:none;border-radius:5px}@media print{#nav,dialog{display:none}figure{break-inside:avoid}img{max-height:88vh;object-fit:contain}}</style></head>
    <body id="top"><a id="nav" href="#top">回到目录</a><div class="note">校正后三机柔性模型　／　四种工况　／　12 次独立 SIL 闭环</div>
    <h1>固定滚转 PID9，比较三套俯仰参数</h1>
    <p class="lead"><strong>三套都是角度外环 P、角速度内环 PI 加前馈。</strong> 两轴外环积分均关闭。当前方案在约 15 m/s 抬头时已有较明显的起始偏差。原 PID7 的整段跟踪误差较小，原 PID9 在两种速度下抬头更早达到指令变化量的 90%。这个比较同时改变四项俯仰参数，不能把差异单独归因于积分。</p>
    <nav><a href="#gains">参数与积分</a><a href="#step">阶跃细节</a><a href="#pitchOnly">定油门</a><a href="#pitchHigh">升速后阶跃</a><a href="#challenge">联合机动</a><a href="#speed20">升速驻留</a><a href="#raw">12 张原图</a><a href="Compare.html">交互叠图</a></nav>''']
    h.append(table(['三机俯仰 RMSE (°)','当前','原 PID7','原 PID9'],[[name,*[f(y,'pitch_rmse') for y in m[j*3:j*3+3]]] for j,name in enumerate(NAMES)]))
    h.append(f'''<p>全部正式运行从 10 m/s 配平起步，实得最高空速 {max(float(x['peak_V']) for x in m):.3f} m/s。姿态和舵面 500 Hz，副翼及升降舵纯延迟均 10 ms，升降舵惯性时间常数 15 ms。油门直通，固定构型目标 0°，本地副翼差动阻尼开启。本批未出现副翼或升降舵 PWM 触限。</p>
    <p class="note">报告的 RMSE 从第 1 秒起计算，取 A 机解码目标和 A、B、C 各机俯仰角在 50 Hz 指令时刻的所有误差合算。实际空速随闭环状态变化，给定相同油门没有强制各方案空速完全相同。</p>
    <h2 id="gains">内外环的积分是否都开启</h2>''')
    h.append(table(['方案','角度 P（A/B/C）','角度 I','角速度 P','角速度 I','角速度 D','角速度前馈（A/B/C）'],[
        ['当前俯仰','3.1 / 3.6 / 3.6','0','0.20','0.16','0','0.57296 / 0.57296 / 0.50'],
        ['原 PID7 俯仰','5.6','0','0.25','0.36','0','0.31'],['原 PID9 俯仰','5.6','0','0.13','0.27','0','0.31']]))
    h.append('''<p>当前方案沿用 12 月 23 日柔性 1 的俯仰增益，仅内环积分由 0.15 试增至 0.16。原 PID7 和 PID9 取上一轮 B_loop_pitch = 1 的俯仰参数，只作为历史对照。三组滚转均为分段 PID9，外环 P = 9、I = 0，内环 P / I / D / FF 为 0.18 / 0.035 / 0.0002 / 0.1375。两轴 B_loop 均为 1。A、B、C 分别核对，每机 141 个参数中只有 4 项俯仰增益变化。</p>
    <p>飞控的 <a href="reference/src/control/cascade_pid.h">CascadePid</a> 分别保存角度和角速度的积分状态。<a href="reference/src/control/error_integral.h">ErrorIntegral</a> 遇到 Ki = 0 或首拍会清空累计误差并返回零。i_limit_pitch_angle 只限制积分状态，数值为 0.8 并不启用积分。B_loop_pitch 是角速度目标的一阶平滑权重，取 1 时当前目标直接通过。</p>
    <p>接近平飞且滚转角很小时，俯仰角的变化率近似为 q，角速度对角度本身已有积分关系。内环能快速跟随时，外环仅用 P 就能使角度向恒定目标收敛。外环再积分会增加动态滞后，需重新检查内外环带宽、饱和和抗积分饱和。<a href="https://www.mathworks.com/help/control/ug/designing-cascade-control-system-with-pi-controllers.html">MathWorks 串级双 PI 示例</a>展示两层积分可同时设计。<a href="https://docs.px4.io/main/en/flight_stack/controller_diagrams">PX4 固定翼控制框图</a>展示姿态 P 与角速度 PI 加前馈的做法。</p>
    <h2 id="step">抬头前的误差与抬头速度</h2>
    <p>两次名义指令都是 3° → 5° → 3°。三套实际解码的上平台均约 4.787°。用解码后的角度变化量计算 90% 门槛，约 4.608°，起点采用指令平台。约 15 m/s 时当前方案 A 机抬头前只有 2.62°，需要先补上已有的 0.38° 偏差。前后两次阶跃的起始偏差不同，不能把首次跨过门槛的时间直接当成内环带宽。</p>''')
    h.append(pic('overview/detail','A 机两次阶跃的放大图。第一排含回落，第二、三排看抬头的前 0.2 s 至后 1.2 s。'))
    data=[]
    for i in range(1,7):
        up=6 if i<=3 else 20
        a,b=item(i,up),item(i,up+4)
        data.append([f'{i:02d} '+LABELS[(i-1)%3],f(a[0],'V0',2),f(a[0],'actual_before'),time(a),time(b),
            f"{max(abs(float(x['end_mean_error'])) for x in a):.3f}",f"{max(float(x['overshoot']) for x in a):.3f}"])
    h.append(table(['编号与方案','A 机起始空速 (m/s)','A 机起始角 (°)','抬头到 90% (ms)','回落到 90% (ms)','平台末误差 (°)','抬头超调 (°)'],data))
    h.append('<p class="note">起始值取抬头时的空速和前一拍实测角。时间取三机各自从阶跃开始到首次跨越门槛的范围，分辨率 2 ms，观察 4 s。平台末误差为抬头后第 3.5～4 s 平均误差绝对值在三机中的最大值。超调取三机最大值。以上均为瞬态值。</p>')
    for j,(sc,(T,at,plan)) in enumerate(CASES.items()):
        group=m[j*3:j*3+3]
        h.append(f'<h2 id="{sc}">{j+1}　{NAMES[j]}　/　{T} s</h2><p class="note">时刻 (s) / 滚转 (°) / 俯仰 (°) / 油门，偏航为零，保持至下次给定。</p><p>'+plan.replace('  ','　·　')+'</p>')
        h.append(pic('overview/'+sc,'完整时程。蓝色为当前俯仰，橙色为原 PID7，绿色为原 PID9。'))
        h.append(f'<nav><a href="Compare.html#{sc}">本工况交互对比</a>'+''.join(f'<a href="original/{x["id"]}.png">{x["id"]} {LABELS[k]}原图</a>' for k,x in enumerate(group))+'</nav>')
        h.append(table(['方案','最高空速 (m/s)','俯仰 RMSE (°)','|q| 峰值 (°/s)','升降舵最大变化 (°)','升降舵余量 (μs)','副翼余量 (μs)'],[[LABELS[k],f(x,'peak_V'),f(x,'pitch_rmse'),f(x,'peak_q',2),f(x,'peak_de'),f(x,'min_ele',0),f(x,'min_ail',0)] for k,x in enumerate(group)]))
        h.append('<p class="note">q 峰值从第 1 秒起统计。升降舵变化相对起始配平，舵面余量取全程全部对应通道到 PWM 端点的最小距离。</p>')
        if sc=='speed20':
            h.append(pic('overview/dwell','18～30 s 驻留放大图。每列为一种方案，蓝、橙、绿分别表示 A、B、C 机。'))
            h.append('<p>相同油门轨迹下，三套都可见小幅角速度波动。当前方案与原 PID7 在驻留末段的波动比驻留初段小。原 PID9 末段比初段大，末段最大单机俯仰角峰峰值约 0.025°。这组数据不足以据此判定发散或解释实机振荡。</p>')
            tab=[]
            for k in range(3):
                a,b=win(10+k,18),win(10+k,28)
                tab.append([LABELS[k],f(a,'sigma_q'),f(b,'sigma_q'),f(b,'ptp_theta',4),f(b,'ptp_de',4),f(b,'pitch_rmse',4)])
            h.append(table(['方案','18～20 s σq','28～30 s σq','俯仰峰峰值 (°)','升降舵峰峰值 (°)','驻留末段 RMSE (°)'],tab))
            h.append('<p>σq 指三机俯仰角速度各自总体标准差的最大值，单位 °/s。末三列统计 28～30 s，峰峰值取三机最大。单看全程 RMSE 会混入升速和收油过程，单看角速度峰值也会混入正常阶跃。应结合驻留窗和完整曲线判断。</p>')
    h.append('''<h2 id="raw">12 次闭环的全程原图</h2>
    <p>本次没有改变实机参数。以上结果只反映这套柔性模型及 500 Hz 执行机构假设。没有覆盖旧 50 Hz PWM、额外 20 ms 时延、真实扰动或其他模型偏差，不能排除实飞的高速俯仰振荡。当前和历史方案有四项参数同时变化，没有单独改变积分的对照。</p>''')
    for i,x in enumerate(m):
        k=x['id'];s=k+'　'+NAMES[i//3]+'　·　'+LABELS[i%3]
        h.append(f'<details><summary>{s}</summary><a href="original/{k}.fig">MATLAB FIG</a>　<a href="{c[i]["file"]}">原始响应 CSV</a>'+pic('original/'+k,s)+'</details>')
    h.append('''<nav><a href="tables/conditions.csv">运行条件</a><a href="tables/parameters.csv">逐机参数</a><a href="tables/metrics.csv">指标</a><a href="tables/steps.csv">逐机阶跃</a><a href="tables/windows.csv">2 秒滑窗</a><a href="README.md">复核说明</a></nav>
    <dialog><img alt="放大原图"></dialog><script>
    const d=document.querySelector("dialog"),v=d.querySelector("img");
    for (const i of document.querySelectorAll("figure img")){
      i.onclick=()=>{v.src=i.src;d.showModal();d.scrollTo(0,0)};
      i.onkeydown=e=>{if(e.key==="Enter")i.click()};
    }
    d.onclick=()=>d.close();window.addEventListener("beforeprint",()=>document.querySelectorAll("details").forEach(t=>t.open=true));
    </script></body></html>''')
    (out/'Report.html').write_text('\n'.join(h),encoding='utf8')
if __name__=='__main__':render(Path(sys.argv[1]))
