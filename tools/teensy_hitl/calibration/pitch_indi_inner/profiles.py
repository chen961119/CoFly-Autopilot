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

TRIALS={
 'base':(35,.7,4),'acc50':(35,.5,4),'acc90':(35,.9,4),'rate22':(22,.7,4),
 'rate28':(28,.7,4),'fast':(35,.7,6),'mix':(22,.9,6),'mix2':(25,1.,4),
 'mix3':(20,1.,6),'rate18':(18,.7,4),'mix4':(25,.9,5),'rate30':(30,.7,4)}
TRIALS.update({'f8': (22, 0.7, 8), 'f10': (20, 0.7, 10), 'm8': (20, 0.9, 8), 'm6': (18, 1.1, 6), 'm10': (18, 0.85, 10)})
TRIALS.update({'r6': (25, 0.7, 6), 'r5': (24, 0.8, 5), 'r4': (22, 1, 4)})
TRIALS.update({'q28f6': (28,.7,6)})
def prepare(source,work):
    for b in 'ABC':
        raw=(source/b/'params.cfg').read_bytes()
        v=read(raw,b)
        for key,x in {**ROLL,**pitch(b),**MODE,'pitch_controller:int':'1','indi_pitch_effectiveness:float':'-275.768','indi_pitch_q_gain:float':'35','indi_pitch_cmd_lpf_fc_hz:float':'4'}.items():
            assert v[key]==x,(key,x,v[key])
        for tag,(q,k,f) in TRIALS.items():
            folder=work/'profiles'/tag
            dest=folder/b/'params.cfg'
            dest.parent.mkdir(parents=True,exist_ok=True)
            data=raw if tag=='base' else patched(raw,b,{'indi_pitch_q_gain:float':str(q),'indi_pitch_cmd_lpf_fc_hz:float':str(f)})
            if dest.exists():assert dest.read_bytes()==data
            else:dest.write_bytes(data)
            (folder/'kacc.txt').write_text(str(k),encoding='ascii')
if __name__=='__main__':prepare(*map(Path,sys.argv[1:]))
