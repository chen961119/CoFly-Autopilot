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

# Fixed G from the calibrated 15 and 17 m/s elevator model. All estimates use the SIL latency.
TRIALS={'pid':None, 'g17':(-275.768,35,2.5),
        'q45':(-275.768,45,2.5),'q55':(-275.768,55,2.5),
        'filter4':(-275.768,35,4),'g15':(-214.708,35,2.5),'start':(-113.65,25,6),
        'checkG':(-275.768,25,6),'checkK':(-275.768,35,6)}
def changes(tag):
    if tag=='pid':return {}
    G,q,f=TRIALS[tag]
    return {'pitch_controller:int':'1','indi_pitch_q_gain:float':str(q),
        'indi_pitch_effectiveness:float':str(G),'indi_pitch_cmd_lpf_fc_hz:float':str(f),
        'indi_pitch_servo_delay_ms:float':'10'}
def validate(raw,b,tag,pid):
    v=read(raw,b)
    assert v=={**pid,**changes(tag)}
    assert float(v.get('indi_pitch_eff_ref_mps:float',15))==15
    for k,x in {**ROLL,**pitch(b),**MODE,'pitch_controller:int':str(int(tag!='pid')),
                'indi_pitch_servo_tau_ms:float':'15','indi_pitch_up_deg:float':'20',
                'indi_pitch_down_deg:float':'20','pwm_channel3_mode:int':'0'}.items():
        assert v[k]==x,(k,v[k],x)
    return v
def prepare(source,work):
    for b in 'ABC':
        part=Path(b)/'params.cfg'
        raw=(source/part).read_bytes()
        base=read(raw,b)
        for tag in TRIALS:
            out=patched(raw,b,changes(tag))
            validate(out,b,tag,base)
            path=work/'profiles'/tag/part
            path.parent.mkdir(exist_ok=True,parents=True)
            if path.exists():assert path.read_bytes()==out
            else:path.write_bytes(out)
        print(b,'verified',len(TRIALS),'virtual parameter files')
if __name__=='__main__':prepare(*map(Path,sys.argv[1:]))
