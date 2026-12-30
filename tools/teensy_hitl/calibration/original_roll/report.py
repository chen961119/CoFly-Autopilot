"""One complete, offline report for the original segmented roll controller."""
from pathlib import Path
import sys,base64
from analyse import records

def render(root):
    m,c,s,w,p=[records(root/'tables'/(stem+'.csv')) for stem in ('metrics','conditions','steps','windows','spectra')]
    assert len(m)==len(c)==5 and len(s)==13 and len(w)==123 and len(p)==2
    assert all(float(x['maxV'])<=20 and int(x['satA'])==int(x['satE'])==0 for x in m)
    def pic(path,cap):
        enc=base64.b64encode((root/(path+'.png')).read_bytes()).decode('ascii')
        return f'<figure><img src="data:image/png;base64,{enc}" tabindex="0" loading="lazy" alt="{cap}"><figcaption>{cap}　<a href="{path}.png">打开原图</a></figcaption></figure>'
    def tbl(columns,values):
        return '<div class="box"><table><thead><tr>'+''.join('<th>'+v+'</th>' for v in columns)+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+str(x)+'</td>' for x in row)+'</tr>' for row in values)+'</tbody></table></div>'
    def f(v,k,d=3):return f'{float(v[k]):.{d}f}'
    def pair(v):return f(v,'minA',0)+' / '+f(v,'minE',0)
    def grab(i,k):return next(z for z in w if z['id']==i and int(z['start'])==k)
    h=['''<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
    <title>三机柔性 SIL · 原分段滚转</title><style>
    body{max-width:1100px;margin:auto;padding:26px 4% 60px;font:16px/1.72 "Microsoft YaHei","Segoe UI",sans-serif;color:#183247}
    h1,h2{line-height:1.35}h1{margin:.3em 0}h2{font-size:1.45em;border-top:2px solid #17677c;padding-top:.7em;margin-top:1.8em}h3{margin-bottom:.4em}
    a,strong{color:#036777}a{text-underline-offset:3px}.note,figcaption{font-size:.92em;color:#4a6679}
    .lead{padding:.8em 1em;background:#ebf6f6;border-left:4px solid #11877d}.box{overflow:auto}
    table{width:100%;border-collapse:collapse;font-variant-numeric:tabular-nums}th,td{white-space:nowrap;text-align:left;padding:.48em .6em;border-bottom:1px solid #d2e1e8}
    th{background:#143b52;color:#fff}tr:nth-child(even){background:#f1f6f9}nav{display:flex;flex-wrap:wrap;gap:.4em 1.3em;margin:14px 0}
    figure{margin:1.1em 0}figure img{width:100%;cursor:zoom-in}dialog{max-width:96vw;max-height:96vh;padding:0;border:0;overflow:auto}dialog img{cursor:zoom-out}
    dialog::backdrop{background:#051725da}#back{position:fixed;background:#153d51;color:white;right:15px;bottom:14px;text-decoration:none;padding:6px 10px;border-radius:6px}
    @media print{nav,dialog,#back{display:none}figure{break-inside:avoid}img{max-height:90vh;object-fit:contain}body{font-size:12px}}
    </style></head><body id="top"><a id="back" href="#top">目录</a>
    <div class="note">三机柔性 SIL　／　原分段滚转　／　五次独立闭环</div><h1>固定俯仰后的原分段滚转响应</h1>
    <nav><a href="#setup">控制器</a><a href="#step">反向阶跃</a><a href="#dwell">高速波动</a><a href="#full">全程原图</a><a href="Viewer.html">同步查看 36 个通道</a></nav>''']
    h.append(f'''<p class="lead"><strong>本批五次仿真均未出现副翼或升降舵 PWM 触限。</strong> ±8° 反向时整机滚转角达到 −{f(m[2],'roll_abs_deg',2)}°，最小副翼余量为 {f(m[2],'minA',0)} μs。升速驻留时两侧飞机有小幅反向滚转。三机最高实得空速为 {max(float(x['maxV']) for x in m):.3f} m/s。</p>''')
    h.append(tbl(['场景与原图','时长 (s)','最高空速 (m/s)','滚转 RMSE (°)','俯仰 RMSE (°)','最小 PWM 余量 (μs)'],[
        [f'<a href="#{x["scenario"]}">{y["id"]}　{y["title"]}</a>',x['run_s'],f(x,'maxV'),f(x,'roll_rmse'),f(x,'pitch_rmse'),pair(x)] for x,y in zip(m,c)]))
    h.append('''<p class="note">余量依次为副翼 / 升降舵。滚转 RMSE 用全程整机滚转角与 A 机解码目标计算，俯仰 RMSE 从 1 s 起对三机俯仰角与 A 机目标的误差合算，均按 50 Hz 目标采样时刻统计。各工况时长与指令不同，误差不能直接用来排名。</p>
    <h2 id="setup">固定俯仰和原分段滚转</h2>
    <p>采用 12 月 23 日白鹿原柔性 1 的三份参数文件。实飞文件中保存的模式选择为 0。本次在 SIL 指定增稳和分段滚转，保留原滚转增益、原舵面标定和本地副翼差动阻尼。未据此推断当天的实际模式。</p>''')
    h.append(tbl(['通道','外环 P','外环 I','内环 P','内环 I','内环 D','内环前馈','B_loop'],[
        ['俯仰 A / B / C','5','0','0.2','0.3','0','0.5729578 / 0.5729578 / 0.5','1'],
        ['分段滚转','7.5','0','0.17188734','0.11459156','0.0002','0.13750987','1']]))
    h.append('''<p>俯仰外环按角度误差给出目标俯仰角变化率，当前为 θ̇ᶜ = 5 (θᶜ − θ)，无独立前馈。飞控再按滚转角和偏航角速度换算机体角速度目标 qᶜ。角速度目标直接通过，内环前馈为 Kff_pitch_rate × qᶜ。详见 <a href="reference/src/control/pitch_pid/pitch_pid_controller.cpp">俯仰控制器</a>、<a href="reference/src/control/pitch_common/pitch_kinematics.h">运动学换算</a>及 <a href="reference/src/control/cascade_pid.h">串级控制计算</a>。</p>
    <p>初始空速 10 m/s，直通油门，构型目标 0°，姿态与舵面更新 500 Hz，副翼和升降舵纯延迟均为 10 ms，升降舵惯性时间常数 15 ms。本批未模拟旧 50 Hz PWM 与额外延迟。结论仅限当前模型和工况，不能排除实飞高速俯仰振荡。</p>
    <h2 id="step">正向转负向时的响应</h2>''')
    rev=[z for z in s if (z['id'],z['start']) in [('01','4'),('02','21'),('03','5')]]
    assert len(rev)==3
    h.append(tbl(['工况','反向时 A 机空速','解码目标 (°)','到 90% (s)','滚转峰值 (°)','超调 (°)','副翼最大变化 (°)'],[
        [c[int(x['id'])-1]['title'],f(x,'V0',2)+' m/s',f(x,'initial',2)+' → '+f(x,'goal',2),f"{float(x['t90_ms'])/1000:.2f}",f(x,'peak',2),f(x,'overshoot_deg',2),f(x,'max_da',2)] for x in rev]))
    h.append(f'''<p>达到 90% 的时间从反向指令开始计，目标变化量按两端解码平台相减，时间分辨率 20 ms。超调取随后 3 s 内超过新平台的最大角度。副翼角是相对初始配平的变化。两次 ±5° 的油门和俯仰时序不同，不能单独归因于空速。高速机动在 18～30 s 的三机空速为 {f(m[1],"Vlo_active",2)}～{f(m[1],"Vhi_active",2)} m/s，该段滚转 RMSE 为 {f(m[1],"active_rmse")}°。±8° 反向仅在中等空速测试。</p>''')
    h.append(pic('overview/roll','两次 ±5° 机动的全程对照。'))
    h.append(pic('overview/challenge','±8° 机动的完整时程和第 5 秒附近的局部响应。'))
    h.append('<h2 id="dwell">整机滚转和两侧飞机的反向波动</h2>')
    h.append(pic('overview/high','高速滚转回零与零滚转驻留的对比。下两行放大同一时段。'))
    h.append(tbl(['28～30 s','整机滚转峰峰值 (°)','最大 σp (°/s)','最大 σq (°/s)','侧机主峰 (Hz)','相位差 (°)'],[
        [c[int(x['id'])-1]['title'],f(grab(x['id'],28),'phi_ptp',4),f(grab(x['id'],28),'p_std'),f(grab(x['id'],28),'q_std'),f(x,'peak_hz',2),f(x,'abs_phase_deg',1)] for x in p]))
    h.append(f'''<p>零滚转驻留时，两侧滚转角速度接近反相。18～20 s 与 28～30 s 的最大单机 σp 分别为 {f(grab("05",18),"p_std")} 和 {f(grab("05",28),"p_std")} °/s。小幅波动仍存在，整机滚转角看起来较平稳。仅靠这两个短窗无法确定稳定边界。</p>
    <p class="note">σp、σq 取三机各自总体标准差中的最大值。对 B、C 机滚转角速度去线性趋势，加周期 Hann 窗，取功率和最大处的频率和相位差。2 s 数据固有分辨率约 0.5 Hz，补零后网格 0.05 Hz 仅用于定位峰值。</p>
    <h2 id="full">五组全程仿真原图</h2>
    <p>时序按时刻 (s) / 滚转 (°) / 俯仰 (°) / 油门排列。偏航给定为零，指令保持至下一时刻。打开交互页可框选放大。</p>''')
    for x in c:
        sc=x['scenario'];k=x['id']
        h.append(f'<h3 id="{sc}">{k}　{x["title"]}　/　{x["duration_s"]} s</h3><p>'+x['schedule'].replace('  ','　·　')+'</p>')
        h.append(f'<nav><a href="Viewer.html#{sc}">交互查看</a><a href="original/{k}.fig">MATLAB FIG</a><a href="{x["file"]}">响应 CSV</a></nav>')
        h.append(pic('original/'+k,x['title']+'，原始时间轴与全部采样点。'))
    h.append('''<nav><a href="tables/conditions.csv">条件</a><a href="tables/metrics.csv">全程指标</a><a href="tables/steps.csv">13 次阶跃</a><a href="tables/windows.csv">2 s 滑窗</a><a href="tables/channels.csv">六片副翼</a><a href="tables/spectra.csv">频谱</a><a href="README.md">复核说明</a></nav>
    <dialog><img alt="放大曲线"></dialog><script>
    const d=document.querySelector("dialog"),v=d.querySelector("img");
    for(const i of document.querySelectorAll("figure img")){
      i.onclick=()=>{v.src=i.src;d.showModal();d.scrollTo(0,0)};
      i.onkeydown=e=>{if(e.key==="Enter")i.click()};
    }d.onclick=()=>d.close()
    </script></body></html>''')
    (root/'Report.html').write_text('\n'.join(h),encoding='utf8')
if __name__=='__main__':render(Path(sys.argv[1]))
