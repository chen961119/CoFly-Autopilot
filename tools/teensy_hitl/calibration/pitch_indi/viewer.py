"""python -B viewer.py RESULT. Build an offline viewer with lossless native samples."""
from pathlib import Path
import base64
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
    return np.concatenate([d[k] for k in keys]).astype('<f8')

def build(root):
    head,tail=Path(__file__).with_name('viewer.html').read_text(encoding='utf8').split('<!--RAW-->')
    draft=root/'Viewer.partial'
    with draft.open('w',encoding='utf8') as f:
        f.write(head)
        for name,seconds in DURATION.items():
            chosen=(root/'selected.txt').read_text().strip()
            for tag,token in [('pid','original'),(chosen,'rate')]:
                raw=channels(root/'records'/name/tag,seconds)
                text=base64.b64encode(raw.tobytes()).decode('ascii')
                f.write(f'<script id="{name}_{token}" type="application/octet-stream">{text}</script>\n')
        f.write(tail)
    draft.replace(root/'Viewer.html')
    print('Embedded all six pairs with 42 unrounded native channels each.')

if __name__=='__main__':build(Path(sys.argv[1]))
