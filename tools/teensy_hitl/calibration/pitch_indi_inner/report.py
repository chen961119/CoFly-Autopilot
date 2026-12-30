from pathlib import Path
from measure import *
from diagnostic import make

def table(head,b):
    return '<div class="scroll"><table><thead><tr>'+''.join(f'<th>{k}</th>' for k in head.split('|'))+'</tr></thead><tbody>'+''.join('<tr>'+''.join(f'<td>{v}</td>' for v in row)+'</tr>' for row in b)+'</tbody></table></div>'
def link(url,title):return f'<a href="{url}">{title}</a>'
def img(path):
    return link(path+'.png',f'<img loading="lazy" src="{path}.png" alt="{path}">')
def peak(b,k):return max(float(r[k]) for r in b)
def group(data,**kw):
    return [x for x in data if all(str(x[k])==str(v) for k,v in kw.items())]
def box(value,fmt=3):return f'{value:.{fmt}f}'
def spread(rows,key):
    z=[int(x[key]) for x in rows if x[key]]
    if not z:return '—'
    return (f'{min(z)}–{max(z)}' if min(z)!=max(z) else str(min(z)))+(' *' if len(z)<len(rows) else '')
def build(root):
    cfg=json.loads((root/'study.json').read_text(encoding='utf8'))
    tags=cfg['trials'];chosen=cfg['choice'];pair=['base',chosen];names=['调整前','调整后']
    K,A,F=TRIALS[chosen]
    conf,met,chk,probe,st=[rows(root/f'tables/{key}.csv') for key in ['conditions','metrics','checks','probe','steps']]
    assert len(conf)==len(tags)+18 and len(probe)==6*len(tags)
    assert len(st)==108
    dwell=make(root)
    page=[Path(__file__).with_name('header.html').read_text(encoding='utf8')]
    put=page.append
    def num(m):return link('#run'+m['id'],'#'+m['id'])
    def item(sc,k):return group(met,scenario=sc,profile=k)[0]
    def score(tag,k):return peak(group(probe,tag=tag),k)
    def caption(tag):
        v=TRIALS[tag]
        return f'{v[0]} / {v[1]:g} / {v[2]}'
    put(f"""<header id="summary"><div class="tag">三机柔性 SIL　/　俯仰 INDI　/　10–20 m/s</div><h1>俯仰角速度与角加速度反馈整定</h1>
    <p class="lead">这轮选用 <b>Kq = {K} s⁻¹，角加速度修正系数 Kα = {A:g}，升降舵命令低通 {F} Hz</b>。基准为 35 s⁻¹、0.7 和 4 Hz。共同保留俯仰外环 P = 5、指令斜率前馈、分段滚转控制和随空速变化的舵效。</p>
    <p>{cfg['conclusion']}</p><p><a href="Viewer.html#probe">打开原始交互曲线</a>　<a href="#full">完整对比</a>　<a href="#gallery">全部 MATLAB 原图</a>　<a href="README.md">复算说明</a>　<a href="tables/conditions.csv">全部工况</a></p>""")
    body=[]
    for title,k,prec in [('角速度反向超调 °/s','q_reverse_overshoot',2),('角速度首次到 90% ms','q90_ms',0),('角速度跟踪 RMSE °/s','q_rmse',3),('角加速度跟踪 RMSE °/s²','a_rmse',2),('回零末段角速度 RMS °/s','q_end_rms',3)]:
        body.append([title]+[box(score(tag,k),prec) for tag in pair])
    for title,k in [('高速驻留 q 标准差 °/s','tail_q'),('高速驻留角加速度标准差 °/s²','tail_a'),('高速驻留俯仰角峰峰值 °','tail_angle')]:
        body.append([title]+[box(float(item('hold20',tag)[k]),4) for tag in pair])
    put(table('单项最差值|调整前|调整后',body))
    put("""<p class="note">内环指标逐机逐速度段计算，再取六个结果中各项最大值。高速驻留为另一独立工况，取 18–30 s 各机最大值。各项最大值可能来自不同飞机。</p></header>
    <section id="probe"><h2>01　用相同指令单独测两个环节</h2>
    <p>完整飞控的角速度环使用 q̇<sub>ref</sub> = Kq × (q<sub>ref</sub> − q<sub>f</sub>)。角加速度反馈计算 Δδe = Kα × (q̇<sub>ref</sub> − q̇<sub>meas</sub>) / G，再与当前估计舵偏相加，经限速、行程限制、命令低通输出。Kα 是增量修正系数。这里的低通作用于舵面命令，与角加速度传感器滤波分开。</p>
    <p>每次 23 s。2 s、15 s 时暂时绕开角速度环，直接注入 +45、−45、+45 °/s²，依次保持 0.16、0.32、0.16 s。4 s、17 s 时绕开角度外环，给 +5、−5、0 °/s，各保持 0.5 s，此时角加速度反馈仍在闭环。其余时间恢复正常姿态闭环。三机同步，均使用本机反馈。这些注入仅存在于桌面测试节点。</p>""")
    put(img('overview/rate')+img('overview/acceleration'))
    put('<h3>首个正向角加速度脉冲</h3><p>45 °/s² 持续 160 ms，若完全跟随，模型 q 应增加 7.20 °/s。下表列出脉冲期内各机的实际角加速度均值和模型 q 的增量。反馈峰值受波动影响，结合角速度增量更容易判断是否跟上。</p>')
    body=[]
    for u in (2,15):
        for i,tag in enumerate(pair):
            b=group(probe,tag=tag,start=u)
            body.append([names[i],box(float(b[0]['Va']),2)]+[box(float(x[k]),2) for k in ('pulse_mean','model_dq') for x in b])
    put(table('对比|初速 m/s|A 平均 °/s²|B 平均 °/s²|C 平均 °/s²|A 增量 °/s|B 增量 °/s|C 增量 °/s',body))
    put('<h3>两段内环测试的跟踪指标</h3>')
    body=[]
    for u in (2,15):
        for i,tag in enumerate(pair):
            b=group(probe,tag=tag,start=u)
            body.append([names[i],box(float(b[0]['Va']),2),box(peak(b,'a_rmse'),2),box(float(b[0]['Vq']),2),spread(b,'q90_ms')]+
                [box(peak(b,key)) for key in ['q_pos_overshoot','q_reverse_overshoot','q_rmse','q_true_rmse','q_end_rms']])
    put(table('对比|加速度段初速|加速度 RMSE|角速度段初速|到 90% ms|正向超调|反向超调|q 反馈 RMSE|模型 q RMSE|回零 RMS',body))
    put("""<p class="note">初速取 A 机，单位 m/s。角速度及相关误差单位 °/s，角加速度及其误差单位 °/s²。角速度到 90% 为第一次达到 4.5 °/s 的时间，回零 RMS 取指令回零后最后 0.2 s。RMSE 覆盖整段，含反向瞬间，未做延时对齐。基准和调整组的实测响应均有滞后，短脉冲仍有明显跟踪误差。<a href="tables/probe.csv">逐机指标</a></p></section>""")
    put("""<section id="screen"><h2>02　候选筛选与振荡排查</h2><p>先在相同外环、相同模型下分别改变一个量，再联合调整。先排除出现持续大幅波动或触发控制器限速的组合，再比较角速度反向、回零残余、两段跟踪误差及响应时间。表中 Kq、Kα、低通分别以 s⁻¹、无量纲、Hz 表示。原图编号可以直接点击。</p>""")
    body=[]
    for tag in tags:
        m=item('probe',tag)
        limits=group(chk,id=m['id'])
        mark='基准' if tag=='base' else ('<b>选用</b>' if tag==chosen else '')
        body.append([num(m),caption(tag),mark]+[box(score(tag,k),2 if k!='q90_ms' else 0) for k in ['a_rmse','a_peak','q_rmse','q90_ms','q_reverse_overshoot','q_end_rms']]+
                [sum(int(x['slew']) for x in limits),sum(int(x['travel']) for x in limits),int(float(m['minE']))])
    put(table('原图|Kq / Kα / 低通|选择|加速度 RMSE|加速度峰值|q RMSE|到 90% ms|反向超调|回零 RMS|限速次数|限幅次数|升降舵余量 μs',body))
    put('<h3>把角速度增益从 25 提到 28 能否补回高速响应</h3><p>第一次完整闭环验证中，25 / 0.7 / 6 的高速抬头超调大于基准，故再把 Kq 调到 28，保持其余参数不动。下表比较三组的独立闭环测试。点击各单元中的编号打开对应全程原图。</p>')
    body=[]
    for tag in ['base','r6','q28f6']:
        b=[caption(tag)]
        for sc,st0 in [('slow',6),('highStep',20)]:
            v=group(st,scenario=sc,profile=tag,start=st0)
            b.extend([num(v[0])+' '+box(peak(v,'overshoot')),spread(v,'settle5_ms')])
        m=item('hold20',tag)
        b.extend([num(m)+' '+box(float(m['tail_q'])),box(float(m['tail_a'])),box(float(m['tail_angle']),4)])
        body.append(b)
    put(table('Kq / Kα / 低通|低速抬头超调 °|调节 ms|高速抬头超调 °|调节 ms|高速 q 标准差 °/s|角加速度标准差 °/s²|俯仰角峰峰值 °',body))
    put(img('overview/compare_A')+'<details><summary>展开 B、C 两机的三组叠图</summary>'+img('overview/compare_B')+img('overview/compare_C')+'</details>')
    put(f"""<p>{cfg['reason']}</p>
    <p>例如 {num(item('probe','m8'))} 使用 20 / 0.9 / 8 时，低速角速度反向超调达到 10.02 °/s。三机内部的升降舵命令变化率限制共触发 1615 次，实际 PWM 并未触及机械行程对应的端点。限速与舵面饱和分别统计。<a href="tables/checks.csv">逐机命令与限制</a></p></section>""")
    put("""<section id="attitude"><h2>03　恢复完整姿态闭环后的独立验证</h2>
    <p>关闭测试注入，回到三机柔性模型，俯仰外环 P = 5，分段滚转外环 P = 7.5、角速度内环 P / I / D / FF = 0.18 / 0.035 / 0.0002 / 0.1375。B_loop 均为 1。G = −275.768 × (clamp(V, 10, 20) / 15)² s⁻²。本机空速按 200 Hz 更新，500 Hz 控制，升降舵估计延迟 10 ms、时间常数 15 ms，行程 ±20°。使用直通油门，未模拟旧 50 Hz PWM 和额外时延。</p>
    <p>完整闭环采用相同的脚本和解码指令。各阶跃按实际解码值计，脚本 5° 解码约为 4.787°。调节时间取进入目标 ±5% 阶跃幅值带后持续到 3 s 窗口结束且至少保持 0.3 s 的首次时刻。* 表示仅部分飞机达到，横线表示全部未达到。<a href="tables/steps.csv">逐机全部阶跃</a></p>""")
    body=[]
    for sc in ('slow','highStep','lowPair','challenge'):
        for u in CASES[sc][2]:
            for i,tag in enumerate(pair):
                b=group(st,scenario=sc,start=u,profile=tag)
                body.append([num(b[0])+' '+CASES[sc][0],names[i],u,box(float(b[0]['V0']),2),box(float(b[0]['goal']),2),spread(b,'t90_ms'),spread(b,'settle5_ms')]+[box(peak(b,k)) for k in ('overshoot','q_error_rms','a_error_rms')])
    put(table('工况|对比|起始 s|A 初速 m/s|目标 °|到 90% ms|调节 ms|超调 °|q 误差 °/s|角加速度误差 °/s²',body))
    put(img('overview/slow_zoom')+img('overview/highStep_zoom')+img('overview/hold20_zoom'))
    put("""<p>上表中的 q 和角加速度误差为内部目标与飞控反馈的均方根误差。改变 Kq 会改变目标角加速度大小，因此相同指令的单独内环测试是评判跟踪性能的主要依据。下面的姿态误差按 50 Hz 实际解码指令计算，俯仰跳过首秒，滚转使用全程。PWM 余量和限速次数使用全部 500 Hz 采样。</p>""")
    body=[]
    for sc in CASES:
        if sc=='probe':continue
        for i,tag in enumerate(pair):
            m=item(sc,tag)
            limits=group(chk,id=m['id'])
            body.append([num(m)+' '+CASES[sc][0],names[i],box(float(m['vmax']),2),box(float(m['pitchRmse']),4),box(float(m['rollRmse']),4)]+[int(float(m[key])) for key in ('minA','minE','minR')]+[sum(int(x[t]) for x in limits) for t in ['slew','travel']]+[sum(int(m[t]) for t in ['satA','satE','satR'])])
    put(table('工况|对比|最高 m/s|俯仰 RMSE °|滚转 RMSE °|副翼 μs|升降舵 μs|方向舵 μs|限速|限幅|PWM 触限',body))
    put('<h3>高速驻留　18–30 s</h3>')
    body=[]
    for a in group(dwell,scenario='hold20',start=18,end=30):
        if a['profile'] not in pair:continue
        body.append([names[pair.index(a['profile'])],a['board']]+[box(a[k],4) for k in ['v_min','v_max','q_std','theta_pp','de_pp','dominant_hz','spectral_amp']])
    put(table('对比|飞机|最低 m/s|最高 m/s|q 标准差 °/s|角度峰峰值 °|舵面峰峰值 °|q 主峰 Hz|幅值 °/s',body))
    put('<p>q 取模型的真实角速度，去均值后使用 Hann 窗，统计非零频率中的最大幅值。<a href="tables/dwell.csv">驻留明细</a>　<a href="tables/metrics.csv">工况指标</a></p>')
    put('<p class="lead">'+cfg['limits']+' 本次仅有三机有效空速条件下的 SIL 证据，未做硬件测试。2026 年 11 月 20 日的柔性实飞记录中 B、C 机空速列全零，尚无法验证三机真实空速反馈。</p></section>')
    put('<section id="full"><h2>04　调整前后全程对比</h2><p>每项按“起始秒 / 滚转角 ° / 俯仰角 ° / 油门”排列，保持到下一项。内环激励工况在脚本上叠加前述测试。其余工况关闭注入。点击图片可查看原尺寸。</p></section>')
    for sc,(title,T,_,plan) in CASES.items():
        anchor=sc if sc!='probe' else 'probe_full'
        put(f'<section id="{anchor}"><h2>{title}　·　{T} s　<a href="Viewer.html#{sc}">交互曲线</a></h2><p class="note">'+'　｜　'.join(plan.split())+'</p><p>原图　'+'　'.join(num(item(sc,t))+' '+names[i] for i,t in enumerate(pair))+'</p>'+img('overview/'+sc)+'</section>')
    put('<section id="gallery"><h2>05　全部 MATLAB 原图</h2><p>每次试验均保留 16 个坐标区、48 条原始曲线及其 CSV。激励段仅对应内部指令，外环目标在这些时段未参与闭环。</p>'+'　'.join(num(r) for r in conf)+'</section>')
    for m in conf:
        i=m['id'];sc=m['scenario'];tag=m['profile'];p=f'records/{sc}/{tag}/'
        files={f'original/{i}.fig':'FIG',f'original/{i}.png':'PNG',p+'schedule.csv':'500 Hz 内环',p+'indi.csv':'50 Hz 日志',p+'tracking.csv':'指令',p+'response.csv':'姿态与角速度',p+'elevator.csv':'升降舵',p+'aileron.csv':'副翼',p+'segments.csv':'分段滚转',p+'sil.json':'三机应答','#gallery':'返回索引'}
        put(f'<article id="run{i}"><h3>#{i}　{CASES[sc][0]}　·　{caption(tag)}</h3><p>'+'　'.join(link(k,v) for k,v in files.items())+'</p>'+img('original/'+i)+'</article>')
    put('</main></html>')
    (root/'Report.html').write_text('\n'.join(page),encoding='utf8')

if __name__=='__main__':build(Path(sys.argv[1]))
