"""Build virtual pitch profiles for a fixed segmented roll controller."""
from pathlib import Path
import sys,zlib
def pitch(board):
    return {'Kp_pitch_angle:float':'5','Ki_pitch_angle:float':'0','B_loop_pitch:float':'1',
            'Kp_pitch_rate:float':'0.2','Ki_pitch_rate:float':'0.3','Kd_pitch_rate:float':'0',
            'Kff_pitch_rate:float':'0.5' if board=='C' else '0.5729578'}

ROLL={'Kp_roll_angle:float':'7.5','Ki_roll_angle:float':'0','B_loop_roll:float':'1',
      'Kp_roll_rate:float':'0.18','Ki_roll_rate:float':'0.035',
      'Kd_roll_rate:float':'0.0002','Kff_roll_rate:float':'0.1375'}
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

TRIALS={f'a{n}':(28,275.768,6,10,15,20,5) for n in range(40,111)}
LIMITS={};EXPERIMENTS={}
def prepare(ref,work):
    for tag in TRIALS:
        for b in 'ABC':
            v=(ref/b/'params.cfg').read_bytes()
            actual=read(v,b)
            params={**ROLL,**pitch(b),**MODE,'pitch_controller:int':'1','indi_pitch_effectiveness:float':'-275.768','indi_pitch_q_gain:float':'28','indi_pitch_servo_delay_s:float':'0.01','indi_pitch_servo_tau_s:float':'0.015','indi_pitch_cmd_lpf_fc_hz:float':'6','pitch_des_local_rate_lpf_fc:float':'5'}
            assert all(actual[t]==value for t,value in params.items())
            d=work/'profiles'/tag/b
            d.mkdir(exist_ok=True,parents=True)
            if (d/'params.cfg').exists():assert (d/'params.cfg').read_bytes()==v
            else:(d/'params.cfg').write_bytes(v)
        (d.parent/'test.txt').write_text('275.768 20 10',encoding='ascii')
if __name__=='__main__':prepare(*map(Path,sys.argv[1:]))
