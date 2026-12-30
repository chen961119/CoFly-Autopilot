"""Build a self-contained viewer without rounding or decimating SIL samples."""
import base64
from pathlib import Path
import sys
import numpy as np

CASES = {'pitchOnly':18, 'pitchHigh':32, 'challenge':18, 'speed20':42}
VARIANTS = ('current', 'pitch7', 'pitch9')

def read(file, names, hz, duration):
    data=np.genfromtxt(file, delimiter=',', names=True, dtype=np.float64)
    assert len(data)==hz*duration and data.dtype.names==tuple(names.split()),file
    np.testing.assert_allclose(data[data.dtype.names[0]],np.arange(len(data))/hz,atol=1e-8,rtol=0)
    assert all(np.isfinite(data[k]).all() for k in data.dtype.names)
    return data

def load(folder,duration):
    y=read(folder/'response.csv','ti theta_1 theta_2 theta_3 p_1 p_2 p_3 q_1 q_2 q_3 air opp ail ele rud',500,duration)
    e=read(folder/'elevator.csv','ti de_1 de_2 de_3 us_1 us_2 us_3 speeds_1 speeds_2 speeds_3',500,duration)
    tr=read(folder/'tracking.csv','t ref phi thetaRef',50,duration)
    np.testing.assert_array_equal(y['air'],e['speeds_1'])
    columns=[tr['thetaRef'],tr['ref'],tr['phi'],y['ele']]
    for name,source in [('theta',y),('q',y),('de',e),('us',e),('speeds',e)]:
        columns.extend(source[f'{name}_{b}'] for b in range(1,4))
    assert max(max(series) for series in columns[-3:])<=20
    return columns

def build(base):
    page=Path(__file__).with_name('interactive.html').read_text(encoding='utf8')
    head,tail=page.split('<!--RAW-->')
    out=base/'Compare.tmp'
    with out.open('w',encoding='utf8') as f:
        f.write(head)
        for case,secs in CASES.items():
            commands=None
            for i,var in enumerate(VARIANTS):
                cols=load(base/'records'/case/var,secs)
                if commands is None:commands=cols[:2]
                np.testing.assert_array_equal(cols[:2],commands)
                buf=np.concatenate(cols).astype('<f8').tobytes()
                text=base64.b64encode(buf).decode('ascii')
                f.write(f'<script id="{case}{i}" type="application/octet-stream">{text}</script>\n')
        f.write(tail)
    out.replace(base/'Compare.html')
    print('Embedded 12 complete SIL runs, 19 columns each, lossless float64.')
if __name__=='__main__':build(Path(sys.argv[1]))
