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
    M=rows(root/'tables/metrics.csv')
    S=rows(root/'tables/steps.csv')
    D=make(root)
    I=rows(root/'tables/indi_checks.csv')
    assert len(M)==18 and len(S)==108 and len(I)==36
    by={(r['scenario'],r['profile']):r for r in M}
    labels={'pid':'固定 PID','p3':'INDI P=3','p5':'<b>INDI P=5</b>'}
    def img(stem,caption):
        path=stem+'.png'
        assert (root/path).is_file(),path
        return f'<a href="{path}"><img loading="lazy" src="{path}" alt="{caption}"></a>'
    def fig(k,title):
        return img('overview/'+k,title)
    def number(x):
        i=x['id']
        return f'<a href="#run{i}">#{i}</a>'
    def step_rows(cases):
        out=[]
        for sc in cases:
            for st in CASES[sc][2]:
                for tag in TRIALS:
                    r=by[sc,tag]
                    batch=[x for x in S if x['id']==r['id'] and int(x['start'])==st]
                    assert len(batch)==3
                    v=batch[0]
                    worst=max(float(x['overshoot']) for x in batch)
                    out.append([CASES[sc][0]+' '+str(st)+' s',labels[tag],fmt(v,'V0',2),fmt(v,'goal'),span(batch,'t90_ms'),span(batch,'hold90_ms'),span(batch,'settle5_ms'),f'{worst:.3f}'])
        return table('工况与时刻|俯仰控制|A 机 m/s|解码目标 °|首次 90% ms|保持 90% ms|稳定 ±5% ms|最大超调 °',out)
    s=[Path(__file__).with_name('header.html').read_text(encoding='utf8')]
    put=s.append
    put("""<header id="summary"><div class="tag">三机柔性模型　/　分段滚转固定　/　6 组工况 × 3 套控制器</div>
<h1>INDI 外环 P 从 3 提到 5 后，抬头与回落加快，高速角速度波动略有增加</h1>
<p class="lead">高速抬头时，三机持续达到 90% 的时间从 <strong>654–676 ms</strong> 缩短至 <strong>378–406 ms</strong>，固定 PID 为 136–138 ms。P=5 的高速阶跃最大超调为 0.039°，与 P=3 的 0.040° 接近。高速驻留时，俯仰角速度标准差从 0.291 增至 0.320°/s。</p>
<p>三机最大空速 19.740 m/s。18 次 SIL 均未触及副翼、升降舵或方向舵 PWM 端点。P=5 的高速抬头响应仍慢于 PID。最明显的代价出现在约 12.8 m/s，抬头最大超调达到 0.260°，占解码指令变化量的 14.6%。</p>
<p><a href="Viewer.html#pitchHigh">交互曲线 · 切换三机与时间窗</a>　<a href="tables/conditions.csv">每次条件</a>　<a href="tables/metrics.csv">总指标</a>　<a href="tables/steps.csv">阶跃明细</a>　<a href="tables/board_metrics.csv">各机指标</a>　<a href="README.md">复现说明</a></p></header>
<section id="config"><h2>01　单变量设置</h2>
<p>本次在同一源码下编译两套三机 SIL。两组 INDI 使用逐字节一致的 A、B、C 虚拟参数。唯一控制律差异为角度误差系数 <b>P = 3 或 5 /s</b>。角速度目标在机体系转换前为 <code>P × (θ目标 − θ) + 滤波后的目标斜率</code>。首次采样前馈为零，三机首拍 q 目标之比均通过 5/3 校验。对比固定 PID 时，内环结构和前馈也有所区别。</p>
<p>INDI 舵效 G = −275.768 /s²，Kq = 35 /s，反演增量系数 0.7，舵偏指令低通 4 Hz。目标斜率前馈限幅 ±10°/s、低通 5 Hz。升降舵估计延迟 10 ms、时间常数 15 ms，估计行程 ±20°。本次未调整上述参数。</p>
<p>固定俯仰 PID 外环 P 5、I 0，内环 P 0.2、I 0.3、D 0，A/B/C 前馈分别为 0.5729578、0.5729578、0.5。分段滚转外环 P 7.5、I 0，内环 P / I / D / FF 为 0.18 / 0.035 / 0.0002 / 0.1375，两轴 B_loop 均为 1。</p>
<p>沿用上轮校正的三机柔性 case3 模型与 12 月 23 日柔性 1 派生控制参数。初始空速约 10 m/s，直通油门、关闭空速闭环，初始状态和油门脚本相同，实际空速会随控制响应略有不同。模型步长 2 ms，舵面纯延迟 10 ms，升降舵时间常数 15 ms。未模拟旧 50 Hz PWM 引入的额外延迟。三套控制器均在本轮重新运行。<a href="tables/baseline_check.csv">上轮基线一致性</a>　<a href="reference/manifest.json">两套编译记录</a>。</p></section>
<section id="response"><h2>02　阶跃响应与超调</h2>
<p>三机指令从 3° 抬至名义 5°，实际解码约 4.787°，随后回到 3°。以下时间均从脚本阶跃开始，取三机最小至最大值。角度和角速度曲线以仿真输出原始采样为准。</p>""")
    put(fig('step_pitchHigh','高速抬头与回落，三机逐一对比'))
    put(step_rows(['pitchHigh','pitchOnly']))
    put("""<p>高速抬头时，A 机 P=5 的响应在 302 ms 首次超过 90%，316 ms 短暂跌回阈值以下，378 ms 起持续满足。B、C 机分别从 406、402 ms 起满足。高速回落时，P=5 的三机稳定时间为 482–490 ms，P=3 为 832–856 ms，PID 为 140–142 ms。</p>
<p class="note">按每次阶跃后 3 s 内的响应计算。进度 = (实际角度 − 变化前指令) / 解码指令变化量，抬头和回落均从 0% 到 100%。保持 90% 指此后一直不低于 90%。稳定 ±5% 指此后保持在变化量的 95% 至 105% 内，两项均要求在该窗口至少保持末尾 0.3 s。超调为跨越解码目标的最大同向角度。— 表示无该阶跃或没有满足条件，* 表示部分飞机未满足。<a href="tables/steps.csv">逐机表</a>同时列出 10%–90% 时间和每次跨越 90% 的时刻。</p>""")
    put(fig('tracking','A 机全程与高速抬头'))
    put(fig('return','A 机全程与高速回落'))
    put(fig('step_pitchOnly','定油门抬头和回落'))
    put('<p>在定油门工况下，P=5 抬头最大超调为 0.099°，高于 P=3 的 0.029°。PID 抬头虽在 184 ms 首次到达 90%，随后回落，约 2.10–2.38 s 才稳定在 ±5% 内。P=5 的对应稳定时间为 608–616 ms。</p>')
    put('<h3>低速抬头时，P=5 较早达到目标，但稳定更晚</h3><p>两次抬头与回落工况的首次抬头发生在 4 s，实际空速约 12.8 m/s。P=5 首次达到 90% 仅需 282–284 ms，随后回摆，持续达到 90% 需要 660–670 ms，P=3 为 708–718 ms。P=5 在 916–930 ms 进入并保持在 ±5% 误差带内，晚于 P=3 的 814–826 ms。最大抬头超调从 0.024° 增至 0.260°。同次仿真中 18 s 的高速抬头超调仅 0.039°。两段油门和初始状态不同，不能单独归因为空速。</p>')
    put(fig('low','低速抬头与两次阶跃完整曲线'))
    put('<details><summary>展开两次抬头与回落、联合机动的逐阶跃指标</summary>'+step_rows(['indiTune','challenge'])+'</details></section>')
    put('<section id="hold"><h2>03　高速驻留与振荡</h2><p>定俯仰 3°，滚转 0°。重点观察 18–30 s，三组实际空速均处于 19.60–19.75 m/s。以下逐机数值只统计这 12 s，收油在 30 s 开始。</p>')
    put(fig('dwell','升速全程与 A 机局部放大'))
    group=[x for x in D if x['scenario']=='speed20' and x['start']==18 and x['end']==30]
    put(table('控制器|飞机|俯仰峰峰 °|q 标准差 °/s|q 峰峰 °/s|升降舵峰峰 °|q 主峰 Hz|谱幅值 °/s',[[labels[x['profile']],x['board'],*[fmt(x,k,2 if k=='dominant_hz' else 3) for k in ('theta_pp','q_std','q_pp','de_pp','dominant_hz','spectral_amp')]] for x in group]))
    put(fig('spectrum','各机俯仰角速度末段和频谱'))
    put('<p>P=5 的三机 q 主峰均在 11.92 Hz。A 机最明显，谱幅值 0.229°/s。升降舵最大峰峰值从 P=3 的 0.090° 增至 P=5 的 0.091°。分成 6 个连续的 2 s 窗口后，P=5 的 q 标准差在 20–22 s 最大，其后减小，未见连续增长。</p>')
    put(table('最大 q 标准差 °/s|18–20 s|20–22 s|22–24 s|24–26 s|26–28 s|28–30 s',[[labels[k],*[f"{max(x['q_std'] for x in D if x['scenario']=='speed20' and x['profile']==k and x['start']==a and x['end']==a+2):.3f}" for a in range(18,30,2)]] for k in TRIALS]))
    put('<p class="note">频谱使用去均值的 500 Hz 实际角速度和 Hann 窗，取单边幅值。仅凭该频率不能确定振动来源。<a href="tables/dwell.csv">逐机驻留统计</a>　<a href="tables/spectrum.csv">完整频谱</a>　<a href="tables/windows.csv">全程 2 s 滑窗</a></p></section>')
    put('<section id="limits"><h2>04　全部工况的误差与舵面余量</h2>')
    summary=[]
    for m in M:
        summary.append([CASES[m['scenario']][0]+' '+number(m),labels[m['profile']],fmt(m,'peak_V',2),fmt(m,'pitch_rmse'),fmt(m,'max_overshoot'),fmt(m,'peak_q',2),fmt(m,'peak_de',2),fmt(m,'roll_rmse'),fmt(m,'minA',0)+' / '+fmt(m,'minE',0)])
    put(table('工况|控制器|最高 m/s|俯仰误差 °|超调 °|峰值 q °/s|峰值舵偏 °|滚转误差 °|副翼 / 升降舵 μs',summary))
    put('<p class="note">俯仰误差为从 1 s 起按 50 Hz 统计的三机合并均方根误差，滚转误差按全程等效滚转角计算。角速度峰值从 1 s 起算，升降舵峰值为全程相对初始配平的最大绝对偏角，右列为各类舵面距 PWM 端点的最小余量。指令保持不变时不计算超调。</p>')
    put('<p>联合机动中，P=5 的俯仰跟踪误差为 0.400°，低于 P=3 的 0.467°，但最大超调从 0.036° 增到 0.193°，发生在 2 s 滚转与抬头同时开始时。固定 PID 在该工况最大超调为 0.365°，发生在 8 s 回落时，三组最大值对应的时刻不同。</p>')
    sat=[]
    for tag in TRIALS:
        group=[r for r in M if r['profile']==tag]
        assert sum(int(r[k]) for r in group for k in ['satA','satE','satR'])==0
        ctrl=[r for r in I if r['profile']==tag]
        if ctrl:assert sum(int(v['command_hits']) for v in ctrl)==0
        sat.append([labels[tag],*[int(min(float(v[k]) for v in group)) for k in ('minA','minE','minR')],*[sum(int(v[k]) for v in group) for k in ('satA','satE','satR')],f"{max(float(v['max_delta_cmd']) for v in ctrl):.3f}" if ctrl else '—'])
    put(table('全工况|副翼 μs|升降舵 μs|方向舵 μs|副翼触限|升降舵触限|方向舵触限|INDI 指令峰值 °',sat))
    put('<p>按 500 Hz 逐拍比较实际输出 PWM 与各舵机上下限，同一时刻任一飞机触限即计一次。另核对 50 Hz 导出的 INDI 最终舵偏命令，在采样时刻未达到 ±20°。不据此排除控制器内部短时限速。<a href="tables/indi_checks.csv">控制器内部量核对</a>。</p>')
    put('<p class="lead">若优先缩短高速阶跃响应时间，P=5 是这两组 INDI 中较快的一组。若优先降低高速 q 波动、减小低速和定油门抬头超调，P=3 表现更好。结论限于本批三机 SIL，未验证硬件、旧舵机延迟、实飞扰动及模型误差。</p></section>')
    put('<section id="full"><h2>05　六个工况的三机全程对比</h2><p>各工况三套控制器使用相同脚本。每一项按“起始秒 / 滚转角 ° / 俯仰角 ° / 油门”列出，保持到下一项或仿真结束。点击图片可打开原尺寸，交互页可隐藏任一组、切换 A/B/C、拖选放大。</p></section>')
    for sc,(title,T,starts,plan) in CASES.items():
        schedule='　｜　'.join(plan.split())
        links='　'.join(number(by[sc,k])+' '+labels[k] for k in TRIALS)
        put(f'<section id="{sc}"><h2>{title}　·　{T} s　<a href="Viewer.html#{sc}">交互放大</a></h2><p class="note">{schedule}</p><p>分组原图　{links}</p>')
        put(fig(sc,title))
        if sc in ('pitchOnly','roll20','challenge'):
            put(fig({'pitchOnly':'constant','roll20':'coupled','challenge':'combined'}[sc],title+'· A 机局部放大'))
        put('</section>')
    put('<section id="gallery"><h2>06　18 次独立三机 SIL 原图</h2><p>每张图有 10 个坐标区、30 条原始曲线。每组均提供 MATLAB FIG、PNG、原始 CSV 和三机应答记录。图中颜色按飞机区分。以下编号与指标表一致。</p>')
    put('　'.join(number(r) for r in M)+'</section>')
    for m in M:
        i,sc,tag=m['id'],m['scenario'],m['profile']
        p=f'records/{sc}/{tag}'
        names={'tracking':'指令','response':'状态','elevator':'升降舵','aileron':'副翼','segments':'分段滚转'}
        if tag!='pid':names['indi']='INDI 内部量'
        links='　'.join(f'<a href="{p}/{k}.csv">{name}</a>' for k,name in names.items())
        title=CASES[sc][0]
        put(f'<article id="run{i}"><h3>#{i}　<a href="#{sc}">{title}</a>　{labels[tag]}</h3><p><a href="original/{i}.fig">FIG</a>　<a href="original/{i}.png">PNG</a>　{links}　<a href="{p}/sil.json">三机应答</a>　<a href="#gallery">回索引</a></p>'+img('original/'+i,title)+'</article>')
    put('</main></html>')
    (root/'Report.html').write_text('\n'.join(s),encoding='utf8')

if __name__=='__main__':build(Path(sys.argv[1]))
