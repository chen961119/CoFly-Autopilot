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

# (Kq, |G15|, command LPF Hz, estimate delay ms, time constant ms, Y acceleration LPF Hz, pitch reference slope LPF Hz)
TRIALS={
 'pid':(28,275.768,6,10,15,20,5),
 'prev':(28,275.768,6,10,15,20,5),
 'noLP':(28,275.768,0,10,15,20,5),
 'lp12':(28,275.768,12,10,15,20,5),
 'lp4':(28,275.768,4,10,15,20,5),
 'fastA':(28,275.768,6,10,15,45,5),
 'sync':(28,275.768,6,26,15,20,5),
 'slope':(28,214.708,6,10,15,20,5),
 'tau':(28,275.768,6,10,25,20,5),
 'ref':(28,275.768,6,10,15,20,12)}
TRIALS.update({'bare18': (18, 190, 0, 10, 15, 20, 12), 'bare70': (18, 190, 0, 10, 15, 70, 5), 'trim8': (22, 275.768, 8, 10, 15, 20, 5), 'gain32': (32, 275.768, 6, 10, 15, 20, 5), 'm6': (28, 275.768, 6, 10, 15, 20, 5), 'm0': (28, 275.768, 0, 10, 15, 20, 5), 'm12': (28, 275.768, 12, 10, 15, 20, 5), 'mA': (22, 190, 0, 10, 15, 20, 12), 'mB': (22, 190, 0, 10, 15, 70, 12)})
LIMITS={}
TRIALS.update({'lead30': (28, 275.768, 6, 10, 15, 20, 5), 'lead50': (26, 275.768, 7, 10, 15, 20, 10), 'lead60': (28, 275.768, 6, 10, 15, 20, 5), 'p28': (28, 275.768, 0, 10, 15, 20, 5), 'p36': (36, 275.768, 0, 10, 15, 20, 5), 'p32': (32, 245, 0, 10, 15, 20, 5), 'p30': (30, 225, 0, 10, 15, 20, 4), 'p40': (40, 310, 0, 10, 15, 20, 5), 'p34': (34, 275.768, 0, 10, 15, 20, 5), 'p36raw': (36, 275.768, 0, 10, 15, 20, 5)})
LIMITS.update({'lead30': 30, 'lead50': 50, 'lead60': 60, 'p28': 85, 'p36': 100, 'p32': 100, 'p30': 120, 'p40': 85, 'p34': 90, 'p36raw': 10})
EXPERIMENTS={'gj70':('p36',70), 'gj35':('p36',35),'gj140':('p36',140),'j28s':('p28',35),'j28h':('p28',140),'j36c':('p36',70),'jns':('noLP',35),'jnh':('noLP',140)}
for _key,(_src,_gj) in EXPERIMENTS.items():
    TRIALS[_key]=TRIALS[_src]
    LIMITS[_key]=85 if _key=='j36c' else LIMITS.get(_src,10)

def expected(raw,b,tag):
    q,G,fc,d,t,a,p=TRIALS[tag]
    settings={'pitch_controller:int':str(int(tag!='pid')),'indi_pitch_q_gain:float':str(q),'indi_pitch_effectiveness:float':str(-G),
       'indi_pitch_cmd_lpf_fc_hz:float':str(fc),'indi_pitch_servo_delay_s:float':str(d/1000),'indi_pitch_servo_tau_s:float':str(t/1000),
       'pitch_des_local_rate_lpf_fc:float':str(p)}
    if tag=='prev':assert all(read(raw,b)[key]==x for key,x in settings.items())
    return patched(raw,b,settings) if tag!='prev' else raw
def prepare(source,work):
    for b in 'ABC':
        raw=(source/b/'params.cfg').read_bytes()
        for key,x in {**ROLL,**pitch(b),**MODE,'pitch_controller:int':'1','indi_pitch_up_rad:float':'0.34906584','indi_pitch_down_rad:float':'0.34906584'}.items():
            assert read(raw,b)[key]==x,(key,x)
        for tag,(q,G,fc,d,t,a,p) in TRIALS.items():
            dest=work/'profiles'/tag/b/'params.cfg'
            dest.parent.mkdir(parents=True,exist_ok=True)
            data=expected(raw,b,tag)
            if dest.exists():assert dest.read_bytes()==data
            else:dest.write_bytes(data)
            (dest.parent.parent/'test.txt').write_text(f'{G} {a} {LIMITS.get(tag,10)}',encoding='ascii')
if __name__=='__main__':prepare(*map(Path,sys.argv[1:]))
