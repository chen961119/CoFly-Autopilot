"""One-page offline comparison based on verified three-aircraft SIL traces."""
from pathlib import Path
from analyse import records
import base64,sys

def build(d):
    m,meta,steps,periods,spectra,ch=[records(d/'tables'/(k+'.csv')) for k in ('metrics','conditions','steps','periods','spectra','channels')]
    assert len(m)==len(meta)==10 and len(steps)==26 and len(spectra)==4 and len(ch)==90
    assert max(float(x['maxV']) for x in m)<=20 and all(int(x[k])==0 for x in m for k in ('satA','satE','satR'))
    def f(r,k,n=3):return f"{float(r[k]):.{n}f}"
    def pair(a,b,k,n=3):return f(a,k,n)+' → '+f(b,k,n)
    def sec(x,k):return f"{float(x[k])/1000:.2f}" if x[k] else '未保持'
    def pic(path,cap):
        dat=base64.b64encode((d/(path+'.png')).read_bytes()).decode('ascii')
        return f'<figure><img loading="lazy" src="data:image/png;base64,{dat}" alt="{cap}" tabindex="0"><figcaption>{cap}　<a href="{path}.png">原尺寸 PNG</a></figcaption></figure>'
    def tbl(col,data):
        return '<div class="box"><table><thead><tr>'+''.join(f'<th>{x}</th>' for x in col)+'</tr></thead><tbody>'+''.join('<tr>'+''.join(f'<td>{x}</td>' for x in row)+'</tr>' for row in data)+'</tbody></table></div>'
    def viewer(sc):return f'<a href="Viewer.html#{sc}">同步放大</a>'
    def ident(z):return f'<a href="#run{z["id"]}">{z["id"]} '+('原分段' if z['profile']=='original' else '调整内环')+'</a>'
    def per(i,st,stop):return next(x for x in periods if int(x['id'])==i and int(x['start'])==st and int(x['stop'])==stop)
    pairs=[]
    for a in steps:
        if a['profile']=='original':
            b=next(x for x in steps if x['profile']=='rate' and x['scenario']==a['scenario'] and x['start']==a['start'])
            assert (a['initial'],a['goal'])==(b['initial'],b['goal'])
            pairs.append((a,b))
    rev=[(x,y) for x,y in pairs if float(x['initial'])>1 and float(x['goal'])<-1]
    assert len(rev)==3 and all(float(x['overshoot_deg'])>float(y['overshoot_deg']) and float(x['t90_ms'])<float(y['t90_ms']) for x,y in pairs)
    h=['''<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
    <title>三机分段滚转内环对比 · 外环 P = 7.5</title><style>
    body{max-width:1130px;padding:24px 4% 68px;margin:auto;font:16px/1.72 "Microsoft YaHei","Segoe UI",sans-serif;color:#18374b}
    h1,h2{line-height:1.4;margin:.4em 0}h1{font-size:2em}h2{font-size:1.45em;border-top:2px solid #2b6878;padding-top:.7em;margin-top:1.7em}
    nav{display:flex;flex-wrap:wrap;gap:.5em 1.25em;margin:15px 0}a,strong{color:#076879}a{text-underline-offset:3px}
    .note,figcaption{color:#456376;font-size:.91em}.lead{background:#eaf6f5;border-left:4px solid #0b897d;padding:14px 20px}.box{overflow:auto}
    table{width:100%;border-collapse:collapse;font-variant-numeric:tabular-nums;margin:.7em 0}td,th{white-space:nowrap;text-align:left;padding:.5em .65em;border-bottom:1px solid #d1e0e8}th{background:#163e55;color:white}tr:nth-child(even){background:#f1f6fa}
    figure{margin:1.2em 0}figure img{width:100%;cursor:zoom-in}dialog{max-width:96vw;max-height:96vh;padding:0;overflow:auto;border:0}dialog img{cursor:zoom-out}dialog::backdrop{background:#061825d0}
    .pair{display:grid;grid-template-columns:1fr 1fr;gap:0 1.2em}.pair>div{min-width:0}.pair h3{margin-bottom:.1em}
    #back{position:fixed;bottom:14px;right:12px;background:#153f56;color:white;text-decoration:none;padding:6px 12px;border-radius:6px}
    @media(max-width:760px){body{font-size:14px}.pair{grid-template-columns:1fr}}@media print{#back,dialog,nav{display:none}img{max-height:92vh;object-fit:contain}figure{break-inside:avoid}body{font-size:11px}}
    </style></head>
    <body id="top"><a id="back" href="#top">目录</a><div class="note">校正柔性三机　／　分段滚转外环 P = 7.5　／　五组配对，共十次独立闭环</div>
    <h1>滚转内环调整后，反向超调减少约六成</h1>
    <p class="lead">13 个阶跃的超调都减小，首次达到指令变化量 90% 的时间均延长 40～160 ms。高速 ±5° 反向后，新内环更早保持在 ±0.5° 误差带内。高速时两侧飞机仍有小幅反向滚转，舵面指令均未触及标定端点。</p>
    <nav><a href="#response">超调与时间</a><a href="#osc">高速波动</a><a href="#servo">舵面余量</a><a href="#config">仿真条件</a><a href="#plots">五组完整对比图</a><a href="#raw">十张仿真原图</a><a href="Viewer.html">交互查看</a></nav>
    <div class="note">对照图蓝色为原分段，橙色为调整内环，灰色虚线为解码指令。表中箭头按原分段 → 调整内环排列。点图可查看原尺寸。</div>''']
    h.append(pic('overview/roll_full','上至下分别是常规 ±5°、升速后 ±5°、大指令 ±8°。左列全程，右列放大超调区域。'))
    h.append('<h2 id="response">反向阶跃与到达时间</h2>')
    h.append(tbl(['工况','反向时 A 机空速','超调 (°)','降幅','首次到 90% (s)','保持在 ±0.5° 内 (s)'],[
        [meta[int(x['id'])-1]['title'],f(x,'V0',2)+' m/s',pair(x,y,'overshoot_deg'),f"{100*(1-float(y['overshoot_deg'])/float(x['overshoot_deg'])):.1f}%",
         sec(x,'t90_ms')+' → '+sec(y,'t90_ms'),sec(x,'settle_05deg_ms')+' → '+sec(y,'settle_05deg_ms')] for x,y in rev]))
    h.append('''<p>普通与高速两次 ±5° 反向的解码平台均为 +4.717° → −5.013°，±8° 工况为 +7.862° → −8.020°。新内环在高速反向时首次到达 90% 晚了 0.08 s，但之后的反向超调变小，进入并保持在 ±0.5° 内提前了 1.72 s。±8° 工况中两组在 3 s 窗内均未保持在该误差带。</p>
    <p class="note">从指令开始变化计时，取前 0.4 s 和后第 1～2 s 的解码目标中位数作为平台。在之后 3 s 内沿阶跃方向超过终点的最大角度为超调。首次达到 90% 相对指令平台差计算。保持时间按最后一次离开误差带后的下一拍计算，观察到下一阶跃或 3 s 窗末为止，时间分辨率 20 ms。</p>''')
    h.append(pic('overview/reversal','±5° 反向后的 3 s，左右采用相同纵轴范围。'))
    h.append('<h2 id="osc">高速时的小幅反向滚转仍在</h2>')
    rows=[]
    for i,a,b,title in [(3,28,30,'高速滚转回零后'),(9,18,30,'无滚转指令，全驻留段'),(9,28,30,'无滚转指令，驻留末段')]:
        x=per(i,a,b);y=per(i+1,a,b)
        rows.append([title,f'{a}～{b} s',pair(x,y,'max_p_std'),pair(x,y,'opp_std'),pair(x,y,'max_q_std'),pair(x,y,'roll_ptp')])
    h.append(tbl(['工况','窗口','最大单机 σp','反相分量 σ','最大单机 σq','整机滚转峰峰值 (°)'],rows))
    h.append('''<p>高速滚转回零后，整机角度波动下降，但单机滚转角速度波动略升。零滚转升速驻留的 12 s 内，最大单机 σp 下降约 3%，σq 基本相同。两组都没有出现持续放大的大幅振荡。未见一致的抑振改善。</p>
    <p class="note">σ 的单位是 °/s，取 500 Hz 记录的总体标准差。最大单机值为 A、B、C 三机单独计算后的最大值，反相分量沿用项目定义 (pB − pC) / 4。整机滚转角取 50 Hz 日志。反相运动可能在整机角度中相互抵消。</p>''')
    h.append(pic('overview/tail','高速滚转回零和零指令驻留的 28～30 s 窗口。B、C 分行显示。'))
    h.append(tbl(['编号','28～30 s 工况','B 机 σp (°/s)','C 机 σp (°/s)','联合主峰 (Hz)','相位差绝对值 (°)'],[
        [ident(x),meta[int(x['id'])-1]['title'],f(x,'std_pB'),f(x,'std_pC'),f(x,'peak_hz',2),f(x,'abs_phase_deg',1)] for x in spectra]))
    h.append('<p class="note">对两侧机 p 去线性趋势，加周期 Hann 窗，在两侧功率和最大处报告主频与相位差。2 s 记录固有分辨率约 0.5 Hz，补零后的 0.05 Hz 间隔仅用于估计峰位。短窗主峰不足以判定结构模态或稳定边界。</p>')
    h.append('<h2 id="servo">舵面饱和与指令余量</h2>')
    h.append(tbl(['工况','最小副翼余量 (μs)','最小升降舵余量 (μs)','最大副翼变化 (°)','最大升降舵变化 (°)'],[
        [meta[i]['title'],pair(m[i],m[i+1],'minA',0),pair(m[i],m[i+1],'minE',0),pair(m[i],m[i+1],'peak_da',2),pair(m[i],m[i+1],'peak_de',2)] for i in range(0,10,2)]))
    h.append('''<p>±8° 反向时最接近端点的是 B 机左副翼，两组都在 5.030 s 首次达到最小余量。升降舵的最小余量见于 B 机第 11.030 s。各组的方向舵也没有 PWM 触限。余量是 PWM 指令到各自标定端点的最小距离，零表示该拍触限。实际舵角均以初始配平为零，未验证机械挡块、负载或速率饱和。</p>''')
    h.append(pic('overview/challenge','±8° 从正向到负向的完整机动与 5～8 s 放大。'))
    h.append('<h2 id="config">同工况下只改变滚转角速度内环</h2>')
    h.append(tbl(['分段滚转','外环 P','外环 I','内环 P','内环 I','内环 D','内环前馈','B_loop_roll'],[
        ['原分段','7.5','0','0.17188734','0.11459156','0.0002','0.13750987','1'],['调整内环','7.5','0','0.18','0.035','0.0002','0.1375','1']]))
    h.append(f'''<p>每机 141 项参数中，只有上述滚转角速度的 P、I、前馈三个数值变化。前馈沿用建议值的舍入精度。三机俯仰外环 P = 5、I = 0，内环 P = 0.2、I = 0.3、D = 0，前馈 A / B / C = 0.5729578 / 0.5729578 / 0.5，B_loop_pitch = 1。结果体现本组参数合并变化，不能把差异全部归因于积分。</p>
    <p>校正后的柔性对象，10 m/s 配平起步，三机最高实得空速 {max(float(x['maxV']) for x in m):.3f} m/s。增稳模式，构型目标 0°，本地副翼差动阻尼开启，直通油门。姿态和舵面 500 Hz，副翼与升降舵纯延迟均 10 ms，升降舵惯性时间常数 15 ms。配对两次采用相同指令，空速随闭环响应略有不同。</p>
    <p>每组均为重新运行的独立 SIL。以下每个时序按时刻 (s) / 滚转 (°) / 俯仰 (°) / 油门列出，偏航给定为零，各值保持至下一次变化。±8° 反向只覆盖约 14.24 m/s。未测试接近 20 m/s 的 ±8° 反向、旧 50 Hz PWM、额外延迟和实飞扰动。本结果不能排除实飞高速振荡。</p>''')
    for x in meta[::2]:
        h.append(f'<p><strong>{x["title"]} · {x["duration_s"]} s</strong>　'+viewer(x['scenario'])+'<br>'+x['schedule'].replace('  ','　·　')+'</p>')
    h.append(tbl(['编号与原图','工况','最高空速 (m/s)','全程滚转 RMSE (°)','俯仰 RMSE (°)','触限拍数（副翼 / 升降舵 / 方向舵）'],[
        [ident(x),y['title'],f(x,'maxV'),f(x,'roll_rmse',4),f(x,'pitch_rmse',4),' / '.join(x[k] for k in ('satA','satE','satR'))] for x,y in zip(m,meta)]))
    h.append(f'''<p class="note">滚转 RMSE 取全程整机角度与 A 机解码目标。俯仰 RMSE 忽略第一秒，将三机相对 A 机俯仰目标的误差合算。均在 50 Hz 指令时刻取样。升速后机动单取 18～30 s，滚转 RMSE 为 {pair(m[2],m[3],"active_rmse")}°。分离阶跃虽然超调小了，但到达较慢，全程跟踪误差略增。</p>
    <h2 id="plots">五组全程对比曲线</h2>''')
    for path,description in [('roll','常规 ±5° 与升速后 ±5°。两列油门、俯仰指令和时序不同，应在每列内部比较。'),('other','±8° 反向和分离阶跃。'),('hold','零滚转升速驻留，左侧给出完整时程，右侧放大收油前 2 s。')]:
        h.append(pic('overview/'+path,description))
    h.append('<h2>全部 13 次阶跃</h2>')
    h.append(tbl(['工况','起点 (s)','解码目标 (°)','超调 (°)','首次到 90% (s)','保持 ±0.5° (s)'],[
        [meta[int(a['id'])-1]['title'],a['start'],f(a,'initial',2)+' → '+f(a,'goal',2),pair(a,b,'overshoot_deg'),sec(a,'t90_ms')+' → '+sec(b,'t90_ms'),sec(a,'settle_05deg_ms')+' → '+sec(b,'settle_05deg_ms')] for a,b in pairs]))
    h.append('<h2 id="raw">10 张 MATLAB 全程仿真原图</h2><p>每次运行含 10 个子图、30 条原始曲线。此处颜色代表飞机，蓝、橙、绿为 A、B、C 机，分段与余量图例按各图标题。点击图片查看原尺寸。</p>')
    for i in range(0,10,2):
        h.append(f'<h3>{meta[i]["title"]}　{meta[i]["duration_s"]} s　'+viewer(meta[i]['scenario'])+'</h3><div class="pair">')
        for x in meta[i:i+2]:
            k=x['id'];desc=k+'　'+('原分段' if x['profile']=='original' else '调整内环')
            h.append(f'<div id="run{k}"><h3>{desc}</h3><a href="original/{k}.fig">MATLAB FIG</a>　<a href="{x["file"]}">响应 CSV</a>'+pic('original/'+k,x['title']+' · '+desc)+'</div>')
        h.append('</div>')
    h.append('''<nav><a href="tables/gains.csv">逐机增益</a><a href="tables/conditions.csv">仿真条件</a><a href="tables/metrics.csv">全程指标</a><a href="tables/steps.csv">阶跃统计</a><a href="tables/periods.csv">高速时段</a><a href="tables/spectra.csv">频谱</a><a href="tables/channels.csv">逐片舵面</a><a href="README.md">复核说明</a></nav>
    <dialog><img alt="放大原图，点击关闭"></dialog><script>
    const dialog=document.querySelector('dialog'),full=dialog.querySelector('img');
    for(const img of document.querySelectorAll('figure img')){
      img.onclick=()=>{full.src=img.src;dialog.showModal();dialog.scrollTo(0,0)};
      img.onkeydown=e=>{if(e.key==='Enter')img.click()};
    }
    dialog.onclick=()=>dialog.close();
    </script></body></html>''')
    (d/'Report.html').write_text('\n'.join(h),encoding='utf8')

if __name__=='__main__':build(Path(sys.argv[1]))
