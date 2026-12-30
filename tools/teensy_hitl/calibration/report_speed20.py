"""Build a self-contained report for the three-board SIL runs limited to 20 m/s."""
from pathlib import Path
import sys,base64
from collect_pitch_b import getcsv

def report(root):
    rows,metrics,caps,blocks=[getcsv(root/'tables'/(x+'.csv')) for x in ('conditions','metrics','limits','dwell')]
    assert len(rows)==len(metrics)==len(caps)==16 and len(blocks)==24
    assert all(float(c['all_m_s'])<=20 and int(c['sat_ail'])==int(c['sat_ele'])==0 for c in caps)
    peak=max(float(c['all_m_s']) for c in caps)
    v0=min(float(x['Vmin']) for x in blocks)
    v1=max(float(x['Vmax']) for x in blocks)
    mx=max(float(x['max_pp_deg']) for x in blocks)
    css=(root/'report.css').read_text(encoding='utf8')+"""
    body{max-width:1140px;padding-top:1.3em}h1{margin-top:.35em}h2{margin-top:1.6em}.intro{background:#eaf5f6;border-left:4px solid #25897f;padding:.75em 1em}nav{display:flex;gap:.4em 1.2em;flex-wrap:wrap;margin:1em 0}.sub{font-size:.92em;color:#415d6d}.tab{overflow:auto}td,th{padding:.48em .56em}tr{font-variant-numeric:tabular-nums}
    figure img{width:100%;cursor:zoom-in}dialog{border:0;padding:0;max-width:96vw;max-height:95vh;overflow:auto}dialog img{max-width:none;cursor:zoom-out}dialog::backdrop{background:#153349cc}summary{cursor:pointer;font-weight:600;color:#076b78;padding:.5em 0}.pair{display:grid;grid-template-columns:1fr 1fr;gap:1em}.pair figure{min-width:0}
    @media(max-width:740px){.pair{grid-template-columns:1fr}}@media print{dialog,nav{display:none}img{object-fit:contain}}
    """
    def figure(path,caption):
        encoded=base64.b64encode((root/path).read_bytes()).decode('ascii')
        return f'<figure><img src="data:image/png;base64,{encoded}" loading="lazy" alt="{caption}" tabindex="0"><figcaption>{caption}</figcaption></figure>'
    def table(head,values):
        return '<div class="tab"><table><thead><tr>'+''.join('<th>'+h+'</th>' for h in head)+'</tr></thead><tbody>'+''.join('<tr>'+''.join(f'<td>{x}</td>' for x in row)+'</tr>' for row in values)+'</tbody></table></div>'
    def f(r,key,places=3):return f'{float(r[key]):.{places}f}'
    def pair(k):
        return f'<a href="Compare.html#{k:02d}-{k+1:02d}">{rows[k-1]["方案"][:4].upper()} 双栏与叠加</a>'
    def num(i):return f'<a href="original/{i:02d}.png">{i:02d}</a>'
    names=['升速与驻留','大指令机动','常规阶跃','联合机动']
    h=[f"""<!DOCTYPE html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>三机 SIL · 20 m/s 内的 PID7 与 PID9</title><style>{css}</style></head><body id="top"><a id="home" href="#top">回到目录</a>
    <div class="sub">三机柔性 SIL　／　分段滚转 PID　／　俯仰角速度指令滤波</div>
    <h1>20 m/s 以内，PID7 与 PID9 的表现</h1>
    <div class="intro"><strong>测试范围内，两套参数恢复 B = 1 后均未出现持续放大的振荡或舵面触限。</strong> 四次新仿真中三机峰值空速为 {peak:.3f} m/s，18～30 s 的三机空速均在 {v0:.3f}～{v1:.3f} m/s 范围。按每 2 s 统计，最大单机俯仰峰峰值为 {mx:.4f}°。三项机动中 PID7 跟踪误差较小，PID9 的最小副翼余量较大。</div>
    <nav><a href="#speed20">升速驻留</a><a href="#challenge">大指令</a><a href="#train">常规阶跃</a><a href="#extended">联合机动</a><a href="#original">逐次原图</a><a href="Compare.html">任意两次对照</a><a href="tables/conditions.csv">条件表</a></nav>
    <p>本轮新跑 01～04 共四次。05～16 沿用上一轮未超过 20 m/s 的十二次仿真，重新核对每架机全程 500 Hz 空速记录。对比范围内无删点、裁切或拼接。A 为中机，B、C 为两侧。图表中的权重 B 指 B_loop_pitch，1 代表直通，0.1 对应约 19 ms 时间常数。</p>
    <p class="sub">同一份校正后的三机柔性模型，10 m/s 配平起步。分段滚转 PID、俯仰 PID，本地副翼差动阻尼开启，固定构型目标 0°。直通油门、副翼与升降舵纯延迟 10 ms、升降舵惯性时间常数 15 ms，控制及舵令更新均为 500 Hz。每对只改 B_loop_pitch，保留 PID7 / PID9 各自滚转权重 0.07 / 0.10 和俯仰内环 Kp、Ki 的 0.25、0.36 / 0.13、0.27。</p>"""]
    for group,title in enumerate(names):
        n=4*group;row=rows[n];sc=row['场景']
        h.append(f'<h2 id="{sc}">{int(float(row["时长_s"]))} s　{title}</h2>')
        h.append('<div class="sub">指令按时刻 (s) / 滚转 (°) / 俯仰 (°) / 油门排列。偏航指令为零，各段保持至下一时刻。</div><p>'+row['指令_秒_滚转度_俯仰度_油门'].replace('  ','　·　')+'</p>')
        if group==0:
            h.append('<p>16.96 s 由 0.42 减到 0.36，30 s 收油到 0.24。速度由对象响应产生，未启用速度钳位。点击图片放大，表中编号可直接看整次仿真图。</p>')
        h.append(figure('overview/'+sc+'.png',title+'的全程曲线。蓝色为 0.1，橙色为 1，紫色为图上重叠处。左右列量程可能不同。'))
        h.append(f'<nav>{pair(n+1)}{pair(n+3)}<a href="Compare.html#{n+2:02d}-{n+4:02d}">两套 B = 1 对比</a></nav>')
        h.append(table(['编号','方案','B','三机最高空速 (m/s)','滚转 RMSE (°)','俯仰 RMSE (°)','最小余量 (μs)','触限拍数'],[
            [num(j+1),v['variant'].upper(),v['B'],f(caps[j],'all_m_s'),f(v,'roll_rmse',4),f(v,'pitch_rmse',4),
             f(v,'ail_min_us',0)+' / '+f(v,'ele_min_us',0),v['ail_ticks']+' / '+v['ele_ticks']] for j in range(n,n+4) for v in [metrics[j]]]))
        h.append('<div class="sub">余量及触限依次为副翼 / 升降舵。每拍每类只要任一机的 PWM 指令到达端点就计一次。角度 RMSE 以 50 Hz 记录计算，整机滚转统计全程，俯仰按主机指令和三机姿态从 1 s 起合算。</div>')
        if group==0:
            h.append('<h3>18～30 s 驻留段</h3><p>把 12 s 分成六个连续、不重叠的 2 s 窗，分别对各机计算俯仰峰峰值及角速度总体标准差。表中各项独立取三机六窗的最大值，末列为最后一个窗口的最大俯仰峰峰值。</p>')
            data=[]
            for j in range(4):
                sub=blocks[j*6:j*6+6]
                mn=min(float(x['Vmin']) for x in sub);mxv=max(float(x['Vmax']) for x in sub)
                data.append([num(j+1),f'{mn:.3f}～{mxv:.3f}']+[f'{max(float(x[key]) for x in sub):.4f}' for key in ('max_pp_deg','p_std','q_std')]+[f(sub[-1],'max_pp_deg',4)])
            h.append(table(['编号','三机空速 (m/s)','峰峰值 (°)','p 标准差 (°/s)','q 标准差 (°/s)','28～30 s 峰峰值 (°)'],data))
            h.append('<p><strong>小幅滚转波动仍然存在。</strong> 以 PID7、B = 1 为例，18～20 s 和 28～30 s 两侧滚转角速度在约 6 Hz 处接近反相。B 机该频率的幅值分别为 0.74 和 0.75°/s。六个窗口中，任一机滚转角速度标准差均低于 0.54°/s，未见振幅持续增大。频域结果用 2 s 去趋势、周期 Hann 窗的单边幅值，取两侧幅值平方和最大处。此处只描述当前仿真信号。</p>')
            h.append('<nav><a href="tables/dwell.csv">每 2 s 窗口</a><a href="tables/limits.csv">逐架最高空速和舵面余量</a></nav>')
    h.append("""<h2 id="original">16 次全程原图</h2>
    <p>每对左图为 0.1，右图为 1。点击图可看原尺寸，FIG 可在 MATLAB 中打开。交互页可单独查看三架机的空速、姿态、角速度、升降舵角及舵令余量。</p>""")
    for i in range(0,16,2):
        h.append(f'<details><summary>{i+1:02d} / {i+2:02d}　{names[i//4]}　{metrics[i]["variant"].upper()}</summary><div class="pair">')
        for j in (i+1,i+2):
            h.append(f'<div>{num(j)}　<a href="original/{j:02d}.fig">MATLAB FIG</a>'+figure(f'original/{j:02d}.png',f'{j:02d} 号　B = '+metrics[j-1]['B'])+'</div>')
        h.append('</div></details>')
    h.append("""<h2>适用范围</h2><p>这里只比较本组指令和执行机构时序下的 SIL 表现。升速驻留时保持滚转 0° 和俯仰 3°。三项机动的最高空速约为 17.43 m/s，未覆盖 20 m/s 下的大幅机动、旧 50 Hz 舵机时序或实飞扰动。各组没有改变积分增益。</p>
    <nav><a href="tables/runs.csv">会话与来源</a><a href="tables/metrics.csv">指标</a><a href="README.md">复核说明</a></nav>
    <dialog><img alt="放大图"></dialog><script>
    const dialog=document.querySelector('dialog');
    for(const i of document.querySelectorAll('figure img')){
        i.onclick=()=>{dialog.querySelector('img').src=i.src;dialog.showModal();dialog.scrollTo(0,0)};
        i.onkeydown=e=>{if(e.key==='Enter')i.click()};
    }
    dialog.onclick=()=>dialog.close();
    </script></body></html>""")
    (root/'Report.html').write_text('\n'.join(h),encoding='utf8')

if __name__=='__main__':report(Path(sys.argv[1]) if len(sys.argv)>1 else Path('.'))
