"""Recompute saturation and opposing roll directly from the saved 500 Hz traces."""
import csv
import json
from pathlib import Path
import sys
import numpy as np


def check(folder):
    with (folder/'summary.csv').open(newline='') as f:
        summary = list(csv.DictReader(f))
    combos = []
    for filename in folder.glob('tp*/sil.json'):
        nodes = json.loads(filename.read_text())
        assert len(nodes)==3 and all(n['aborted'] and not n['errors'] and
                                      n['cycles']==n['commits'] and n['parameter_acks']>0 for n in nodes)
        combos.append(nodes[0].get('ibs_trial','PID'))
    assert sorted(combos)==sorted(['PID']+[f'{v},{flag}' for v in ['1,1','0.6,0.6','0.6,0.1']
                                          for flag in [0,1]])
    assert len(summary)==7
    result=[]
    for j,row in enumerate(summary):
        sid=row['session']
        x=np.genfromtxt(folder/f'motion_{sid}.csv',delimiter=',',names=True)
        assert len(x)==(13000 if 't90_4' in row else 6000)
        q=(x['p_2']-x['p_3'])/4
        np.testing.assert_allclose(q,x['differential'],atol=1e-11)
        np.testing.assert_allclose(np.std(q[-1000:]),float(row['diffTail']),atol=1e-9)
        assert np.sum(x['aileron']<=0)==int(row['limitSteps'])
        assert np.min(x['aileron'])==float(row['marginUs'])
        for surface in ['elevator','rudder']:
            assert np.sum(x[surface]<=0)==int(row[surface+'Steps'])
        for board in (1,2,3):
            assert (float(row[f'dampingPeak_{board}'])>0)==bool(int(row['localDamping']))
        z=q[-1000:]-q[-1000:].mean()
        f=np.fft.rfftfreq(len(z),.002)
        a=np.fft.rfft(z)
        band=np.sqrt(2*np.sum(np.abs(a[(f>=6)&(f<=8)])**2))/len(z)
        r=dict(session=sid,case=j,steps=len(x),tail_opposing_std=np.std(z),
               tail_6_8_hz_rms=band,aileron_clip_ticks=int(row['limitSteps']),
               clip_pct=100*np.mean(x['aileron']<=0),min_margin_us=int(row['marginUs']))
        result.append(r)
        print(folder.name, j, sid, f"6-8Hz {band:.6f} deg/s, clipped {r['clip_pct']:.3f}%")
    return result


if __name__=='__main__':
    for arg in sys.argv[1:]:
        check(Path(arg))
