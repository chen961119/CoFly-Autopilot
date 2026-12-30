"""Self-contained index with full records, step metrics, and aligned measurement windows."""
from measure import *
from details import assess
def label(tag):return format(int(tag[1:])/100,'.2f')
def fmt(x,n=3):
    if x=='' or x is None:return '—'
    return format(float(x),'.'+str(n)+'f')
def table(head,items):
    return ('<section><table><tr>'+''.join('<th>'+s+'</th>' for s in head.split('|'))+'</tr>'+''.join('<tr>'+''.join('<td>'+str(v)+'</td>' for v in item)+'</tr>' for item in items)+'</table></section>')
def link(i):
    return f'<a href="original/{i}.png">{i} 原图</a>　<a href="original/{i}.fig">FIG</a>'
def img(stem):
    url='overview/'+stem+'.png'
    return f'<a href="{url}"><img loading="lazy" src="{url}" alt="{stem}"></a>'
def build(root):
    D=assess(root)
    M,C,P,S,H=[rows(root/'tables'/(f+'.csv')) for f in ('metrics','conditions','probe','steps','level')]
    dd={r['id']:r for r in D}
    def pair(sc):
        return sorted([r for r in M if r['scenario']==sc],key=lambda x:float(x['Kacc']))
    def idata(sc):
        return [[label(r['profile']),fmt(r['pitchRmse'],4) if sc not in ('probe','rate') else '—',fmt(r['max_overshoot']),fmt(r['tail_q']),fmt(r['tail_de']),fmt(dd[r['id']]['max_relative_std']),fmt(r['de_rate_rms'],2),r['slew'],r['minE'],link(r['id'])] for r in pair(sc)]
    def steps(sc):
        res=[]
        for t0 in CASES[sc][2]:
            for r in pair(sc):
                events=[p for p in S if p['id']==r['id'] and float(p['start'])==t0]
                if len(events)!=3:continue
                def maximum(key,n=3):return fmt(max(float(e[key]) for e in events),n) if all(e[key] for e in events) else '—'
                res.append([t0,label(r['profile']),maximum('V0',2),fmt(events[0]['initial'],2)+' → '+fmt(events[0]['goal'],2),maximum('t90_ms',0),maximum('settle5_ms',0),maximum('overshoot',4),maximum('pct',2),maximum('peak_q',2)])
        return table('起点 s|系数|空速 m/s|解码目标 °|t90 ms|调整时间 ms|超调 °|超调 %|最大绝对 q °/s',res)
    def response(sc):
        res=[]
        for sec in [4,17]:
            for r in pair(sc):
                events=[x for x in P if x['scenario']==sc and x['tag']==r['profile'] and int(x['time'])==sec]
                assert len(events)==3
                def maximum(key,n=3):return fmt(max(float(e[key]) for e in events),n) if all(e[key] for e in events) else '—'
                res.append([label(r['profile']),sec,maximum('V',2),maximum('q90',0),maximum('pos'),maximum('rev'),maximum('qrms'),maximum('armse')])
        return table('系数|q 起点 s|空速 m/s|q90 ms|正向超调 °/s|反向超调 °/s|q RMSE °/s|脉冲 RMSE °/s²',res)
    html="""<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>三机俯仰 INDI · 角加速度修正系数</title>
<style>body{max-width:1190px;font:16px/1.76 "Microsoft YaHei",sans-serif;margin:auto;padding:2% 4% 5%;color:#12354b}h1{font-size:1.85rem;line-height:1.4}h2{border-top:1px solid #a6c2d0;margin-top:40px;padding-top:20px}section{overflow:auto;margin:14px 0}table{border-collapse:collapse;white-space:nowrap;font:14px/1.6 "Microsoft YaHei",sans-serif;width:100%;font-variant-numeric:tabular-nums}th,td{padding:8px 10px;text-align:right;border-bottom:1px solid #dfe6eb}th{background:#15394e;color:white}tr:nth-child(even){background:#f3f7f9}tr:hover{background:#fff4d7}td:first-child{font-weight:bold}nav{display:flex;gap:20px;flex-wrap:wrap}a{color:#06628a;text-decoration-thickness:1px;text-underline-offset:3px}small{letter-spacing:.08em;color:#006d61}img{width:100%;display:block;margin:20px 0}aside{border-left:4px solid #138776;background:#e8f6f3;padding:14px 20px;margin:20px 0}code{display:block;white-space:pre-wrap;background:#f2f6f8;padding:12px;font-size:15px}summary{cursor:pointer;font-weight:600;color:#06628a;padding:.6em 0}</style>
<small>三机柔性 SIL　/　仅改变角加速度修正系数　/　500 Hz</small>
<h1>俯仰 INDI 的 0.70 还能不能调好</h1>
<nav><a href="Viewer.html#slow">交互时序</a><a href="#sweep">10 组筛选</a><a href="#slow">持续低速</a><a href="#confirm">独立复核</a><a href="#logs">全部原图</a><a href="README.txt">离线复核</a></nav>
<aside>__DECISION__</aside>
<p>本次只改变反演式前的 Kα。三机使用相同的数值，未修改飞控源码、参数表和模型。临时 SIL 节点按运行条件读取系数，逐机记录并校验每个控制周期实际使用的数值。</p>
<code>q̇* = 28 (q* − qf)
G(V) = −275.768 × [clip(V,10,20) / 15]² s⁻²
Δδe = Kα (q̇* − q̇m) / G(V)</code>
<p>控制量直接取决于 Kα / G。相同误差下，0.72 比 0.70 多给 2.86% 舵偏增量。改变修正系数同时改变了目标项和反馈项的作用，不能把前几拍舵量增加直接等同于整体响应改善。</p>
<p>分段滚转外环 7.5，俯仰外环 5，目标斜率先限 10 °/s 再经过 5 Hz 低通。角速度反馈 40 Hz，角加速度反馈 20 Hz。每架飞机各自按本机空速调度舵效。命令低通保持 6 Hz，未额外滤波舵面估计。物理升降舵与估计均为 10 ms 延迟加 15 ms 一阶惯性，行程 ±20°，命令限速约 800 °/s。主翼 GJ = 70 N·m²，采用当前校正模型。未覆盖实机噪声、所有结构误差和硬件时延组合。</p>
<p>计划按「时间 s / 滚转 ° / 俯仰 ° / 油门」排列。目标由飞控实际解码，3° 抬到 5° 的最终解码值为 4.7866°。各次脚本指令一致，空速为闭环结果。按三架飞机分别计算再取不利值，俯仰跟踪 RMSE 从 1 s 起按三机 50 Hz 记录合并。t90 为从指令切换到首次跨过目标变化量 90% 的时间。调整时间要求进入目标 ±5% 阶跃幅度并保持至 3 s 窗口结束至少 0.3 s。未满足时显示横线。</p>
<p>相对角速度为 qA − (qB + qC)/2。每 0.25 s 移动一次 1 s 窗，报告全程标准差最大值和该窗频谱主峰。该指标对中机和两侧的反向振动敏感，转弯等机动也会影响数值。舵速 RMS 取 1 s 后实际升降舵角度的一阶差分。限速拍数为三个节点内部裁剪计数的合计，另在原图中给出物理 PWM 端点余量。所有曲线按原时间轴绘制，未额外平滑。</p>
<h2 id="sweep">两次抬头与回落 · 26 s</h2>
<p>4 s 和 18 s 分别抬头，7 s 和 21 s 回落。只在这个工况看最大超调，0.80 表现很好。0.90 和 1.00 的振荡集中在飞行前段，若只看末段或整体跟踪误差就会漏掉。</p>"""
    html+='<code>'+CASES['lowPair'][3]+'</code>'
    html+=table('系数|低速 / 高速 t90 ms|低速 / 高速超调 °|最大超调 °|俯仰 RMSE °|最强相对波动 °/s|限速拍数|升降舵余量 μs|时序',[
       [label(r['profile']),fmt(d['low90'],0)+' / '+fmt(d['hi90'],0),fmt(d['lowOS'])+' / '+fmt(d['hiOS']),fmt(r['max_overshoot']),fmt(r['pitchRmse'],4),fmt(d['max_relative_std']),r['slew'],r['minE'],link(r['id'])] for r in pair('lowPair') for d in [dd[r['id']]]])
    html+='<p>0.70 与 0.72 的两次抬头 t90 均为 276 和 302 ms。0.72 的高空速超调更小，低空速抬头超调略大。0.65 的升降舵动作减小，但最大超调变大，要求响应速度与超调兼顾时没有明显优势。</p>'
    html+=img('lowPair_detail')+img('lowPair_modes')+img('lowPair')+'<details><summary>查看每次阶跃的超调和调整时间</summary>'+steps('lowPair')+'</details>'
    html+='<h2 id="slow">持续低速和边界复核</h2><p>6 s 从 3° 抬到 5°，10 s 回到 3°，油门一直为 0.17。18 s 工况主要观察振动是否随时间累积。48 s 工况延续相同输入，观察两个相邻增益长期的表现。若低速下持续振荡，即使短时筛选更快也不选用。</p>'
    def block(sc):
        title,T,_,plan=CASES[sc]
        text=f'<h3>{title}　{T} s　<a href="Viewer.html#{sc}">交互曲线</a></h3><code>{plan}</code>'
        if sc=='hold20':text+='<p>取 18–30 s 驻留窗。实际空速由模型自主演化，全程不超过 20 m/s。</p>'
        if sc=='rate':text+='<p>4、17 s 绕过角度环，直接给定 +5、−5、0 °/s，各持续 0.5 s。角速度误差取 1.5 s。正、反向超调为超过 ±5 °/s 的数值。</p>'
        if sc=='probe':text+='<p>补充筛查。2、15 s 直接施加 +45、−45、+45 °/s²，持续 0.16、0.32、0.16 s，然后在 4、17 s 给角速度反向指令。脉冲 RMSE 取完整的 0.64 s。仅此项使用放大增益的脉冲对照，不替代低速稳定性试验。</p>'
        if sc in ('probe','rate'):text+=response(sc)
        text+=table('系数|俯仰 RMSE °|最大超调 °|窗内 σq °/s|舵偏峰峰 °|最强相对波动 °/s|舵速 RMS °/s|限速拍数|余量 μs|原图',idata(sc))
        if sc in ('slow','highStep','challenge'):text+='<details><summary>按阶跃查看到达时间、超调与调整时间</summary>'+steps(sc)+'</details>'
        if sc=='slow':text+=img('slow_modes')
        if sc=='longSlow':text+=img('longSlow_zoom')
        if sc in ('slow','highStep','hold20','probe','rate'):text+=img(sc+'_detail')
        text+=img(sc)
        return text
    html+='<p>下表的 σq 和舵偏峰峰值取末 2 s 三机最大值，高速定姿使用 18–30 s。限速和余量均取全程。强振动的相对俯仰主峰在约 12 Hz。0.75 仅触发少量限速，说明不能单靠限速次数或 PWM 端点判断稳定性。</p>'
    html+=block('slow')+block('longSlow')
    html+='<h2 id="confirm">高速驻留、角速度反向及独立机动</h2>'
    for sc in ('hold20','rate','highStep','challenge','probe'):html+=block(sc)
    html+='<h2 id="logs">每组仿真原图和数据</h2><p>报告共 '+str(len(C))+' 组，包含预先保存的相同基准。姿态和舵面响应 500 Hz，解码目标与分段内部量 50 Hz。每个 FIG 保留各原始采样点。点击编号可直接看全程。条件表给出全部指令时刻与会话编号。</p>'
    html+=table('控制器|工况|系数|时长 s|实际空速 m/s|副翼 / 升降舵触端拍数|来源|记录',[
     [link(r['id']),CASES[r['scenario']][0],label(r['profile']),c['duration_s'],fmt(r['vmin'],2)+'–'+fmt(r['vmax'],2),r['satA']+' / '+r['satE'],'沿用同配置' if r['profile']=='a70' and r['scenario'] not in ['lowPair','longSlow'] else '新运行',f'<a href="{c["file"]}">响应</a>　<a href="{c["file"].replace("response.csv","schedule.csv")}">内部量</a>'] for r,c in zip(M,C)])
    html+='<p>'+'　'.join(f'<a href="tables/{id}.csv">{name}</a>' for id,name in [('conditions','运行条件'),('metrics','汇总'),('diagnosis','全程相对振动'),('sliding','滑动窗口'),('steps','逐机阶跃'),('level','稳态窗'),('checks','逐机校验'),('probe','内环激励')])+'</p></html>'
    html=html.replace('__DECISION__',(root/'conclusion.txt').read_text('utf8'))
    (root/'Report.html').write_text(html,encoding='utf8')
if __name__=='__main__':build(Path(sys.argv[1]))
