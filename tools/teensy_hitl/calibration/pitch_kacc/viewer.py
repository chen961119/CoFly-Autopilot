"""python -B viewer.py RESULT. Build an offline viewer with lossless native samples."""
from pathlib import Path
import base64,json
from profiles import TRIALS
import sys
import numpy as np
from data import load,DURATION

def channels(path,secs):
    d=load(path,secs)
    keys=['ref','phi','thetaRef']
    keys += [f'{k}_{b}' for k in ['p','q','theta','speeds','de'] for b in (1,2,3)]
    keys += [f'da_{k}' for k in (1,3,5,2,4,6)] + ['opp','ail','ele']
    keys += [f'us_{b}' for b in (1,2,3)]+[f'pwmA_{k}' for k in (1,3,5,2,4,6)]
    keys += [f'{k}_{b}' for k in ['segRef','segRate','segOut'] for b in (1,2)]
    assert len(keys)==42 and max(d[k].max() for k in keys[12:15])<=20
    series=[d[k] for k in keys]
    if path.name!='pid':
        a=np.loadtxt(path/'indi.csv',skiprows=1,delimiter=',')
        assert a.shape==(50*secs,22)
        np.testing.assert_allclose(a[:,0],d['t'],atol=1e-7,rtol=0)
        series.extend(a[:,1:19].T)
    else:series.extend(np.zeros((18,50*secs)))
    table=np.loadtxt(path/'schedule.csv',skiprows=1,delimiter=',')
    np.testing.assert_allclose(table[:,0],d['ti'],atol=1e-7,rtol=0)
    series.extend(table[:,[1,2,3,4,5,6,13,14,15,16,17,18,25,26,27]].T)
    series.extend(table[:,[28,29,30,31,32,33,7,8,9,10,11,12,37,38,39]].T)
    return np.concatenate(series).astype('<f8')

def build(root):
    head,tail=Path(__file__).with_name('viewer.html').read_text(encoding='utf8').split('<!--RAW-->')
    from conditions import CASES
    order=['a70','a72','a75','a80','a85','a90','a65','a60','a50','a100']
    study=json.loads((root/'study.json').read_text('utf8'))['cases']
    groups={sc:[tag for tag in order if [sc,tag] in study] for sc,tag0 in study}
    focus={'rate':[3.95,5.65],'probe':[1.9,5.6],'lowPair':[3.85,8.5],'slow':[5.8,13],'highStep':[19.8,28],'hold20':[28,30],'challenge':[10.8,17]}
    cases={sc:[DURATION[sc]]+focus.get(sc,[5.8,13]) for sc in groups}
    info={sc:'时间 / 滚转角 / 俯仰角 / 油门　'+CASES[sc][3] for sc in groups}
    if 'rate' in info:info['rate']='4、17 s 注入 +5、−5、0 °/s，各持续 0.5 s。'
    if 'probe' in info:info['probe']='2、15 s 注入 ±45°/s²，4、17 s 注入 +5、−5、0 °/s。'
    head=head.replace('__PARAM__','Kq = 28，修正系数 Kα 只乘在角加速度反演增量上').replace('__OPTIONS__',''.join(f'<option value="{s}">{CASES[s][0]}</option>' for s in groups))
    tail=tail.replace('__GROUPS__',json.dumps(groups)).replace('__CASES__',json.dumps(cases)).replace('__INFO__',json.dumps(info))
    draft=root/'Viewer.partial'
    with draft.open('w',encoding='utf8') as f:
        f.write(head)
        for name,tags in groups.items():
            seconds=DURATION[name]
            for tag in tags:
                raw=channels(root/'records'/name/tag,seconds)
                text=base64.b64encode(raw.tobytes()).decode('ascii')
                label=tag
                f.write(f'<script id="{name}_{label}" type="application/octet-stream">{text}</script>\n')
        f.write(tail)
    draft.replace(root/'Viewer.html')
    print('Embedded',len(study),'runs in',len(groups),'scenarios.')

if __name__=='__main__':build(Path(sys.argv[1]))
