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

# Fixed and scheduled runs import the same INDI parameter files.
TRIALS={'fixed':(-275.768,35,4),'dynamic':(-275.768,35,4)}
def validate(raw,b):
    v=read(raw,b)
    for k,x in {**ROLL,**pitch(b),**MODE,'pitch_controller:int':'1',
                'indi_pitch_effectiveness:float':'-275.768','indi_pitch_q_gain:float':'35',
                'indi_pitch_cmd_lpf_fc_hz:float':'4','indi_pitch_servo_delay_s:float':'0.01',
                'indi_pitch_servo_tau_s:float':'0.015','indi_pitch_up_rad:float':'0.34906584',
                'indi_pitch_down_rad:float':'0.34906584','pwm_channel3_mode:int':'0'}.items():
        assert v[k]==x,(k,v[k],x)
    return v
def prepare(source,work):
    for b in 'ABC':
        part=Path(b)/'params.cfg'
        raw=(source/part).read_bytes()
        validate(raw,b)
        for tag in TRIALS:
            path=work/'profiles'/tag/part
            path.parent.mkdir(exist_ok=True,parents=True)
            if path.exists():assert path.read_bytes()==raw
            else:path.write_bytes(raw)
if __name__=='__main__':prepare(*map(Path,sys.argv[1:]))
