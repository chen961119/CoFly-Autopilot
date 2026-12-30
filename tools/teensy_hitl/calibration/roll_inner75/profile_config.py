"""Single pitch baseline for the flexible three-aircraft SIL, starting from 12/23."""
from pathlib import Path
import sys,zlib

def pitch(board):
    return {'Kp_pitch_angle:float':'5','Ki_pitch_angle:float':'0','B_loop_pitch:float':'1',
            'Kp_pitch_rate:float':'0.2','Ki_pitch_rate:float':'0.3','Kd_pitch_rate:float':'0',
            'Kff_pitch_rate:float':'0.5' if board=='C' else '0.5729578'}

ROLL={'Kp_roll_angle:float':'7.5','Ki_roll_angle:float':'0','B_loop_roll:float':'1',
      'Kp_roll_rate:float':'0.17188734','Ki_roll_rate:float':'0.11459156',
      'Kd_roll_rate:float':'0.0002','Kff_roll_rate:float':'0.13750987'}
MODE={'flight_mode:int':'1','roll_controller:int':'1','pitch_controller:int':'0',
      'airspeed_control_enabled:int':'0','configurationAngle:float':'0'}

def read(raw,b):
    head,crc=raw.rsplit(b'CRC32=',1)
    assert zlib.crc32(head)==int(crc.strip(),16)
    lines=head.decode('utf-8-sig').splitlines()
    assert lines[0]==f'COFLY_PARAMS AIRCRAFT_COUNT=3 AIRCRAFT_ID={ord(b)-64}'
    values=dict(line.split('=',1) for line in lines[2:])
    assert len(values)==len(lines)-2 and lines[1]=='COUNT='+str(len(values))
    return values

def patched(raw,b,overrides):
    old=read(raw,b)
    assert set(overrides)<=set(old)
    v={**old,**overrides}
    sep='\r\n' if b'\r\n' in raw else '\n'
    body=(sep.join(raw.decode().splitlines()[:2]+[k+'='+a for k,a in v.items()])+sep).encode()
    out=body+(f'CRC32={zlib.crc32(body):08x}'+sep).encode()
    assert read(out,b)==v
    return out

def check(raw,b):
    v=read(raw,b)
    assert len(v)==141
    for k,x in {**pitch(b),**ROLL,**MODE}.items():
        assert v[k]==x,(b,k,v[k],x)
    return v

NEW={'Kp_roll_rate:float':'0.18','Ki_roll_rate:float':'0.035','Kd_roll_rate:float':'0.0002','Kff_roll_rate:float':'0.1375'}
def verify_pair(a,z,b):
    original=check(a,b)
    alt=read(z,b)
    assert alt=={**original,**NEW}
    changed={k for k in original if original[k]!=alt[k]}
    assert changed==set(NEW)-{'Kd_roll_rate:float'}
    return original,alt

def prepare(source,work):
    for b in 'ABC':
        part=Path(b)/'params.cfg'
        a=(source/part).read_bytes()
        z=patched(a,b,NEW)
        verify_pair(a,z,b)
        for name,raw in [('original',a),('rate',z)]:
            path=work/'profiles'/name/part
            path.parent.mkdir(parents=True,exist_ok=True)
            if path.exists():assert path.read_bytes()==raw
            else:path.write_bytes(raw)
        print(b,'141 parameters checked, changes restricted to rate P, I and FF.')

if __name__=='__main__':prepare(*map(Path,sys.argv[1:]))
