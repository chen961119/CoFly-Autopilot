"""Rebuild the self-contained folder's Chinese index after plotting all results."""
from pathlib import Path
from html import escape
import sys
from profiles import TRIALS
from analyse import CASES,rows
from diagnostic import make
import numpy as np

def build(root):
    metrics=rows(root/'tables/metrics.csv')
    steps=rows(root/'tables/steps.csv')
    dwell=make(root)
    chosen=(root/'selected.txt').read_text().strip()
    assert chosen=='filter4' and len(metrics)==19
    assert not any(int(x[k]) for x in metrics for k in ['satA','satE','satR'])
    by={(x['scenario'],x['profile']):x for x in metrics}
    def fmt(x,k,n=3):return f'{float(x[k]):.{n}f}' if x[k]!='' else '—'
    def interval(sc,tag,t):
        ys=[int(x['t90_ms']) for x in steps if x['scenario']==sc and x['profile']==tag and int(x['start'])==t]
        assert len(ys)==3
        return f'{min(ys)}–{max(ys)}' if min(ys)!=max(ys) else str(min(ys))
    def table(head,body):
        return '<div class="scroll"><table><thead><tr>'+''.join(f'<th>{x}</th>' for x in head.split('|'))+'</tr></thead><tbody>'+''.join('<tr>'+''.join(f'<td>{v}</td>' for v in row)+'</tr>' for row in body)+'</tbody></table></div>'
    def image(path,title):
        assert (root/(path+'.png')).is_file(),path
        return f'<a href="{path}.png"><img src="{path}.png" loading="lazy" alt="{title}"></a>'
    def link(m):
        i=m['id']
        return f'<a href="#run{i}">#{i}</a>'
    def tagname(t):
        return {'pid':'固定 PID','filter4':'<b>选定 INDI</b>','g17':'17 m/s · 基准','g15':'15 m/s · 舵效','q45':'提高 Kq','q55':'提高 Kq','start':'原始 INDI','checkG':'仅换舵效','checkK':'再改 Kq'}[t]
    def trial(t):
        m=by['indiTune',t]
        G,K,f=TRIALS[t] or ('—','—','—')
        return [link(m),tagname(t),G,K,f,fmt(m,'pitch_rmse'),interval('indiTune',t,18),fmt(m,'max_overshoot'),fmt(m,'tail_qstd'),fmt(m,'tail_de_ptp')]
    s=['''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>三机柔性 SIL · 俯仰 INDI</title>
<style>*{box-sizing:border-box}body{background:#f1f5f7;color:#173446;font:16px/1.72 "Microsoft YaHei",sans-serif;margin:0}main,nav div{max-width:1230px;margin:auto}main{padding:0 18px 60px}nav{background:#17394d;position:sticky;top:0;z-index:2}nav div{padding:10px 22px;display:flex;gap:8px 21px;flex-wrap:wrap}nav a{color:#eefaff;font-size:14px}article,header,section{background:white;border-radius:10px;padding:22px 28px;margin:20px 0;scroll-margin-top:80px}h1,h2,h3{margin:0 0 .5em;line-height:1.35}h1{font-size:29px}h2{font-size:23px}h3{font-size:19px;margin-top:1em}a{color:#00688a;text-underline-offset:3px}p{margin:9px 0 15px}img{width:100%;height:auto;display:block}b,strong{color:#006c60}.note,small{font-size:14px;color:#485f70}.tag{letter-spacing:.08em;color:#197168;font-size:14px;margin-bottom:8px}.scroll{overflow-x:auto}table{width:100%;border-collapse:collapse;font-size:14px;font-variant-numeric:tabular-nums;white-space:nowrap}td,th{padding:9px 10px;text-align:right;border-bottom:1px solid #dfe8ec}th{background:#e6eff3}td:first-child,th:first-child{text-align:left}tr:hover td{background:#f3f7fa}.lead{background:#e9f5f2;padding:12px 16px;border-left:4px solid #258373}code{word-break:break-all}.events{white-space:normal;font-size:14px;color:#506679}article h3{margin:0}article{content-visibility:auto;contain-intrinsic-size:auto 1760px} @media(max-width:695px){main{padding:0 5px}nav{position:static}article,header,section{padding:16px 10px}h1{font-size:23px}h2{font-size:20px}body{font-size:15px}}</style>
<nav><div><a href="#summary">结论</a><a href="#config">参数与口径</a><a href="#screen">单变量对照</a><a href="#test">五项复核</a><a href="#full">全程对比图</a><a href="#gallery">19 张原图</a><a href="Viewer.html#pitchHigh">交互曲线 ↗</a></div></nav>
<main><header id="summary"><div class="tag">三机柔性模型　/　分段滚转固定　/　19 次独立 SIL</div><h1>俯仰 INDI 抑制了原始振荡，阶跃跟踪仍慢于 PID</h1>
<p class="lead">分段滚转按定稿参数固定，常用俯仰 PID 保持不变。单独保存的 INDI 候选采用 <strong>G = −275.768 /s²，Kq = 35 /s，舵偏指令低通 4 Hz</strong>。在相同的双阶跃下，末段三机中最大的 q 标准差从 9.656 降至 0.288 °/s。</p>
<p>升速后抬头，PID 首次达到指令变化量 90% 用时 136–138 ms，INDI 用时 654–676 ms。用 INDI 时升降舵峰值较低，跟踪误差较大。固定俯仰升速时，INDI 的角度误差较小。两者在高速段均有小幅周期波动。</p>
<p><a href="Viewer.html#pitchHigh">进入可缩放曲线</a>　<a href="tables/conditions.csv">全部仿真条件</a>　<a href="tables/metrics.csv">指标</a>　<a href="tables/steps.csv">逐机阶跃</a>　<a href="tables/dwell.csv">驻留及频谱</a>　<a href="README.md">复现说明</a></p></header>
<section id="config"><h2>01　固定配置与比较范围</h2>
<p>三机柔性模型，沿用校正后的 case3.bin。控制端使用相同 12 月 23 日柔性 1 派生的虚拟参数。脚本直通油门，关闭空速控制。三机初始空速约 10 m/s，每次由同一初始条件启动。按实际空速检查 20 m/s 上限。舵机步长 2 ms，纯延迟 10 ms，升降舵时间常数 15 ms。</p>
<p><b>分段滚转</b>　A/B/C 外环 P 7.5、I 0，内环 P / I / D / FF = 0.18 / 0.035 / 0.0002 / 0.1375，B_loop_roll = 1。全部算例保持一致。</p>
<p><b>俯仰 PID</b>　外环 P 5、I 0，内环 P 0.2、I 0.3、D 0，FF 按 A/B/C 为 0.5729578、0.5729578、0.5，B_loop_pitch = 1。全程保留这套参数。</p>
<p><b>俯仰 INDI</b>　pitch_controller = 1 时切换到代码内独立外环，使用 3 /s 和目标斜率前馈，前馈限幅 ±10°/s、低通 5 Hz。PID 增益停止参与俯仰控制。因此两套完整控制器的响应差异包含外环、前馈和内环的差异。</p>
<p>目标角加速度为 Kq × (q_ref − q_f)。升降舵增量为 0.7 × (目标角加速度 − 实测角加速度) / G，在估计舵偏上叠加后限速、限幅和低通。下偏为正。G 取校正模型 17 m/s 处绕翼梁的静态导数，三机统一取整至 −275.768 /s²，全程固定。<a href="reference/effectiveness.csv">查看舵效表</a>。估计器使用 10 ms 延迟、15 ms 时间常数，行程 ±20°。</p>
<p class="note">舵偏以初始配平为零点。俯仰均方根误差从 1 s 起按 50 Hz 三机合并计算，滚转误差按全程等效滚转角计算。超调按阶跃方向统计随后 3 s 内超出解码目标的最大值。t90 从脚本阶跃时刻计至首次跨过解码指令变化量的 90%，时间分辨率 2 ms。名义 5° 解码后约 4.787°。所有峰峰值和标准差分别取三机最差值。</p></section>
<section id="screen"><h2>02　原始振荡与逐项改参</h2>''']
    s.append(image('overview/oscillation','原始与调整后 INDI 的全段和末段'))
    head='原图|方案|G (/s²)|Kq (/s)|低通 Hz|误差 °|抬头 t90 ms|超调 °|q 标准差 °/s|舵偏峰峰值 °'
    s.append('<p>同一双阶跃。每行相对上一行只改变一个量。末段取 24–26 s，抬头时刻为 18 s。全程误差与超调分别按上文口径计算。</p>')
    s.append(table(head,[trial(t) for t in ['start','checkG','checkK',chosen]]))
    qs=[fmt(by['indiTune',k],'tail_qstd') for k in ('start','checkG','checkK',chosen)]
    s.append(f'<p>仅把舵效从 −113.65 改成 −275.768 /s²，末段 q 标准差从 {qs[0]} 变为 {qs[1]} °/s。保持该舵效，将 Kq 从 25 调至 35 后为 {qs[2]} °/s，再将低通从 6 调至 4 Hz 后为 {qs[3]} °/s。这组对照中，最大降幅来自修正舵效。G 的绝对值增大后，相同角加速度误差对应的反演增量缩至原来的 41.2%。以上为这条调参路径下的对照。</p>')
    s.append('<p class="note">原始 INDI 在 2–4 s 已有周期波动，8–10 s 加重，到 24–26 s 时 A 机主峰约 12 Hz。频谱用 500 Hz 角速度去均值后加 Hann 窗计算，2 s 窗频率间隔 0.5 Hz。未据此推断此前实飞的振荡原因。</p>')
    s.append('<h3>其余候选与固定 PID</h3>')
    s.append(table(head,[trial(t) for t in ['pid','g17','q45','q55','g15',chosen]]))
    s.append('<p>在 G = −275.768 /s²、低通 2.5 Hz 下提高 Kq 能略减全程误差，但抬头时间未同步缩短。采用 4 Hz、Kq 35 后，末段升降舵波动小于 2.5 Hz 的三组，保留这组做独立复核。下面的五项工况均沿用同一组参数。</p></section>')
    s.append('<section id="test"><h2>03　五项独立复核</h2>')
    comp=[]
    for sc,(title,T,st,plan) in list(CASES.items())[1:]:
        for tag in ('pid',chosen):
            m=by[sc,tag]
            comp.append([title+' '+link(m),tagname(tag),fmt(m,'peak_V',2),fmt(m,'pitch_rmse'),fmt(m,'max_overshoot'),fmt(m,'peak_q',2),fmt(m,'peak_de',2),fmt(m,'roll_rmse'),fmt(m,'minA',0)+' / '+fmt(m,'minE',0)])
    s.append(table('工况|俯仰|最高 m/s|俯仰误差 °|超调 °|峰值 q °/s|峰值舵偏 °|滚转误差 °|副翼 / 升降舵余量 μs',comp))
    s.append('<p class="note">误差为均方根值。q 峰值从 1 s 起统计，舵偏峰值按全程升降舵最大绝对值统计。未改变俯仰指令的工况不计算超调。余量为逐机逐舵相对 PWM 端点的全程最小值。19 次仿真副翼、升降舵、方向舵 PWM 触限计数均为 0。该检查不排除指令限速或内部限幅。</p>')
    s.append(image('overview/tracking','高速阶跃与局部放大'))
    s.append('<h3>分开看抬头和回落</h3>')
    tmp=[]
    for sc in ('pitchOnly','pitchHigh'):
        for tag in ('pid',chosen):
            for tm in CASES[sc][2]:
                sample=[x for x in steps if x['scenario']==sc and x['profile']==tag and int(x['start'])==tm]
                x=sample[0]
                tmp.append([CASES[sc][0],tagname(tag),tm,fmt(x,'V0',2),fmt(x,'initial')+' → '+fmt(x,'goal'),interval(sc,tag,tm),f"{max(float(r['overshoot']) for r in sample):.3f}"])
    s.append(table('工况|控制器|时刻 s|A 机空速 m/s|解码目标 °|三机 t90 ms|最大超调 °',tmp))
    s.append('<p>定油门回落时，INDI 最大超调约 0.044°，低于 PID 的 0.160°。升速后，两个阶跃的最坏超调为 INDI 0.040°、PID 0.031°。联合机动中 INDI 超调更小，但三机角度跟踪均方根误差升到 0.467°。</p><h3>升速驻留　18–30 s</h3>')
    tmp=[]
    for tag in ('pid',chosen):
        data=[x for x in dwell if x['scenario']=='speed20' and x['profile']==tag and x['start']==18]
        assert len(data)==3
        for x in data:tmp.append([tagname(tag),x['board'],f"{x['v_min']:.2f}–{x['v_max']:.2f}",*[fmt(x,k) for k in ['theta_rmse','theta_pp','q_std','de_pp']],fmt(x,'dominant_hz',2)])
    s.append(table('控制器|飞机|空速 m/s|角度误差 °|角度峰峰 °|q 标准差 °/s|舵偏峰峰 °|q 主峰 Hz',tmp))
    s.append('<p>该 12 s 窗内，俯仰角误差按 500 Hz 对 3° 统计。INDI 有小幅残余波动，A 机 q 仍有约 12 Hz 的谱峰，未见原始 INDI 那样的大幅持续振荡。驻留段 q 波动略高于 PID，角度波动和升降舵峰峰值略小。</p><p class="note">结论限于本次模型和 10 ms 纯延迟。未模拟旧 50 Hz PWM 的额外延迟，未验证实飞噪声及模型不确定性。无实飞放行结论。未改实体飞控或覆盖原俯仰 PID。</p></section>')
    s.append('<section id="full"><h2>04　六组完整时域对比</h2><p>点击图片可打开原尺寸。每条计划按“起始秒 / 滚转角 ° / 俯仰角 ° / 油门”列出，持续到下一条，末条保持至结束。图内跟踪目标为实际解码值。图上“绝对峰值”包含 0–1 s 初始化瞬态，上一节表中 q 峰值排除了这段瞬态。</p></section>')
    for sc,(title,T,st,plan) in CASES.items():
        hint='<p>这里的绿色原候选为 #02，G = −275.768 /s²、Kq 35 /s、低通 2.5 Hz。原始 INDI 振荡曲线见 #07。</p>' if sc=='indiTune' else ''
        events='　｜　'.join(plan.split())
        s.append(f'<section id="{sc}"><h2>{title}　·　{T} s　<a href="Viewer.html#{sc}">交互放大</a></h2><p class="events">{events}</p>'+hint+image('overview/'+sc,title)+'</section>')
    s.append('<section id="gallery"><h2>05　逐次仿真原图</h2><p>每张图均包含 10 个坐标区，30 条曲线。可下载可编辑的 MATLAB FIG 和原始 CSV。第 01–07 次为初筛，08–09 为追加的单变量检查，10–19 为五组独立复核。编号按报告分组，实际执行顺序见日志。</p>')
    s.append('　'.join(f'<a href="#run{x["id"]}">#{x["id"]}</a>' for x in metrics)+'</section>')
    for x in metrics:
        i,sc,tag=x['id'],x['scenario'],x['profile']
        p=f'records/{sc}/{tag}'
        names={'tracking':'指令','response':'状态','elevator':'升降舵','aileron':'副翼','segments':'分段滚转'}
        if tag!='pid':names['indi']='INDI 内部量'
        links='　'.join(f'<a href="{p}/{k}.csv">{title}</a>' for k,title in names.items())
        title=CASES[sc][0]
        s.append(f'<article id="run{i}"><h3>#{i}　<a href="#{sc}">{title}</a>　{tagname(tag)}　<small>{tag}</small></h3><p><a href="original/{i}.fig">FIG</a>　<a href="original/{i}.png">PNG</a>　{links}　<a href="#gallery">回索引</a></p>'+image('original/'+i,title)+'</article>')
    s.append('</main></html>')
    (root/'Report.html').write_text('\n'.join(s),encoding='utf8')
if __name__=='__main__':build(Path(sys.argv[1]))
