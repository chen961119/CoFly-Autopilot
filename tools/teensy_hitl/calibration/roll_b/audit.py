"""Compare the archived flight files, the normalized baseline and all SIL profiles."""
from pathlib import Path
import sys
from analyse import PROFILES,write
from prepare_pitch_b import read
from prepare import roll_fields

def audit(root):
    rows=[]
    for aircraft in 'ABC':
        part=Path(aircraft)/'params.cfg'
        def params(folder):return read((root/folder/part).read_bytes(),aircraft)
        flight=params('reference/flight')
        base=params('reference/source_profiles/dec_seg')
        sets={k:params('profiles/'+k) for k in PROFILES}
        assert flight['integralControlEnabled:int']=='1' and len(flight)==158
        assert len(base)==141 and set(base)<=set(flight)
        assert all(k.startswith(('RC5_TUNE_','RC6_TUNE_','RC7_TUNE_','RC8_TUNE_')) or k=='integralControlEnabled:int' for k in flight if k not in base)
        assert {k for k in base if base[k]!=flight[k]}=={'flight_mode:int','roll_controller:int'}
        for name,v in sets.items():
            assert set(v)==set(base) and v['Ki_pitch_rate:float']=='0.16'
            assert all(v[k]==base[k] for k in base if k!='Ki_pitch_rate:float' and k.split(':')[0] not in roll_fields)
        for key,value in flight.items():
            if all(m.get(key)==value for m in sets.values()):continue
            rows.append({'aircraft':aircraft,'parameter':key,'flight':value,'dec_seg':base.get(key,''),
                         **{name:v.get(key,'') for name,v in sets.items()}})
    write(root/'tables/param_diff.csv',rows)
    print('Flight inputs and all 12 SIL profiles checked.')

if __name__=='__main__':audit(Path(sys.argv[1]) if len(sys.argv)>1 else Path('.'))
