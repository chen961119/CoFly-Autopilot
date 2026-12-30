"""Create checked three-board profiles for the one-variable pitch comparison."""
from pathlib import Path
import sys,zlib,csv
VARS=['current','pitch7','pitch9']
KEYS=['Kp_pitch_angle:float','Kp_pitch_rate:float','Ki_pitch_rate:float','Kff_pitch_rate:float']
def read(raw,b):
    lines=raw.decode('utf8').splitlines()
    assert lines[0]==f'COFLY_PARAMS AIRCRAFT_COUNT=3 AIRCRAFT_ID={ord(b)-64}'
    assert lines[1]=='COUNT=141' and zlib.crc32(('\n'.join(lines[:-1])+'\n').encode())==int(lines[-1].split('=')[1],16)
    a=dict(s.split('=',1) for s in lines[2:-1])
    assert len(a)==141
    return a
def build(current,old,dest):
    diff=[]
    for b in 'ABC':
        part=Path(b)/'params.cfg'
        raw=(current/'pid9_r1'/part).read_bytes()
        base=read(raw,b)
        assert [base[k+':float'] for k in ('Kp_roll_angle','Kp_roll_rate','Ki_roll_rate','Kd_roll_rate','Kff_roll_rate','B_loop_roll','B_loop_pitch')]==['9','0.18','0.035','0.0002','0.1375','1','1']
        assert base['roll_controller:int']=='1' and base['pitch_controller:int']=='0'
        for tag,src in zip(VARS,[None,'pid7_b1','pid9_b1']):
            source=base if not src else read((old/src/part).read_bytes(),b)
            selected={**base,**{k:source[k] for k in KEYS}}
            assert all(selected[k]==source[k] for k in source if 'pitch' in k)
            assert {k for k in selected if selected[k]!=base[k]}==(set(KEYS) if src else set())
            body=('\n'.join(raw.decode().splitlines()[:2]+[k+'='+v for k,v in selected.items()])+'\n').encode()
            out=body+f'CRC32={zlib.crc32(body):08x}\n'.encode()
            assert read(out,b)==selected and (src or out==raw)
            f=dest/'profiles'/tag/part
            f.parent.mkdir(parents=True,exist_ok=True)
            if f.exists():assert f.read_bytes()==out
            else:f.write_bytes(out)
            diff.append(dict(profile=tag,board=b,**{k.split(':')[0]:v for k,v in selected.items() if '_pitch_' in k or k.startswith('B_loop_')}))
    with (dest/'parameters.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=diff[0]);w.writeheader();w.writerows(diff)
    print('Nine checked profiles. Exactly four pitch parameters vary across schemes.')
if __name__=='__main__':build(*map(Path,sys.argv[1:]))
