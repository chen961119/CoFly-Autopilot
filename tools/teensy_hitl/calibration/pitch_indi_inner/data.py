import numpy as np
from conditions import CASES
LAYOUT={
    'tracking':(50, 't ref phi thetaRef'),
    'response':(500,'ti theta_1 theta_2 theta_3 p_1 p_2 p_3 q_1 q_2 q_3 air opp ail ele rud'),
    'elevator':(500,'ti de_1 de_2 de_3 us_1 us_2 us_3 speeds_1 speeds_2 speeds_3'),
    'aileron':(500,'ti da_1 da_2 da_3 da_4 da_5 da_6 pwmA_1 pwmA_2 pwmA_3 pwmA_4 pwmA_5 pwmA_6'),
    'segments':(50,'t segRef_1 segRef_2 segRate_1 segRate_2 segOut_1 segOut_2')
}
DURATION={k:v[1] for k,v in CASES.items()}
def load(folder,duration):
    data={}
    for stem,(hz,names) in LAYOUT.items():
        f=folder/(stem+'.csv')
        with f.open(encoding='utf-8-sig') as src:
            assert src.readline().strip().split(',')==names.split(),f
            raw=np.loadtxt(src,delimiter=',')
        assert raw.shape==(hz*duration,len(names.split())) and np.isfinite(raw).all(),f
        np.testing.assert_allclose(raw[:,0],np.arange(duration*hz)/hz,atol=1e-7,rtol=0)
        data.update(zip(names.split(),raw.T))
    np.testing.assert_allclose(data['opp'],(data['p_2']-data['p_3'])/4,atol=1e-9)
    np.testing.assert_allclose(data['air'],data['speeds_1'],atol=1e-9)
    return data
