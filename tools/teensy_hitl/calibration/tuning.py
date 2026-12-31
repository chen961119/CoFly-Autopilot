"""Prepare working copies for SIL. Never write to the flight data or the SD card."""
from ctypes import c_float
from pathlib import Path
import math
import sys
import hashlib
import zlib
import shutil
import json
ROOT=Path(__file__).resolve().parents[1]
WORK=ROOT/'runs/tuning_1223'
ARCHIVE=ROOT.parents[1]/'flights/1223'
def read(p,board):
    lines=p.read_text(encoding='utf-8-sig').splitlines()
    assert lines[0]==f'COFLY_PARAMS AIRCRAFT_COUNT=3 AIRCRAFT_ID={ord(board)-64}'
    assert lines[1]==f'COUNT={len(lines)-3}'
    assert zlib.crc32(('\n'.join(lines[:-1])+'\n').encode())==int(lines[-1].split('=')[1],16)
    values=dict(s.split('=',1) for s in lines[2:-1])
    # Convert historical radian keys only, using the same float32 scale as firmware.
    deg_per_rad=c_float(math.degrees(1.0)).value
    for controller in ('indi_pitch','ibs_roll'):
        values.pop(f'{controller}_pwm_to_rad_k:float',None)
        for side in ('up','down'):
            old=f'{controller}_{side}_rad:float'
            key=f'{controller}_{side}_deg:float'
            if old in values:
                if key in values:
                    raise ValueError(f'{p}: duplicate travel units for {key}')
                radians=c_float(float(values.pop(old))).value
                values[key]=format(c_float(radians*deg_per_rad).value,'.9g')
            if key in values and not 0 < float(values[key]) <= 90:
                raise ValueError(f'{p}: {key} requires measured travel in (0, 90] degrees')
    # Historical flight and SIL files stored servo times in seconds.
    for field in ('delay','tau'):
        old=f'indi_pitch_servo_{field}_s:float'
        new=f'indi_pitch_servo_{field}_ms:float'
        if old in values:
            assert new not in values
            values[new]=format(float(values.pop(old))*1000,'.9g')
    if 'indi_pitch_effectiveness:float' in values:
        values.setdefault('indi_pitch_eff_ref_mps:float','15')
    return values
def prepare(source):
    for board in 'ABC':
        path=source/board/'params.cfg'
        read(path,board)
        saved=WORK/'input'/board/'params.cfg'
        saved.parent.mkdir(parents=True,exist_ok=True)
        if saved.resolve()!=path.resolve(): shutil.copyfile(path,saved)
def write(name,changes,base=False):
    for j,board in enumerate('ABC'):
        real=read(WORK/'input'/board/'params.cfg',board)
        schema=read(ROOT/'plants/flexible/params'/board/'params.cfg',board)
        assert real['integralControlEnabled:int']=='1'
        for key in ('ibs_roll_increment_gain:float','indi_pitch_increment_gain:float'):
            real.setdefault(key,schema[key])
        assert all(key in schema or key=='integralControlEnabled:int' or '_TUNE_' in key for key in real)
        for key in schema:
            if key.startswith('ibs_roll_'):
                real.setdefault(key,schema[key])
        values={key:(schema if base else real)[key] for key in schema}
        overrides={'flight_mode':1,'roll_controller':1,'pitch_controller':0,**changes}
        assert set(overrides)<=set(k.split(':')[0] for k in schema)
        for k in values:
            field=k.split(':')[0]
            if field in overrides:
                v=overrides[field]
                values[k]=str(v[j] if isinstance(v,(list,tuple)) else v)
        body=f'COFLY_PARAMS AIRCRAFT_COUNT=3 AIRCRAFT_ID={j+1}\nCOUNT={len(values)}\n'
        body+=''.join(f'{k}={v}\n' for k,v in values.items())
        dest=WORK/'profiles'/name/board/'params.cfg'
        dest.parent.mkdir(parents=True,exist_ok=True)
        dest.write_bytes((body+f'CRC32={zlib.crc32(body.encode()):08x}\n').encode())
        read(dest,board)
def pid_trials():
    write('dec_eq',dict(roll_controller=0))
    write('dec_seg',{})
    write('sil_seg',{},True)
    write('dec_speed',dict(airspeed_control_enabled=1,throttle_cruise=.14,Kp_airspeed=.2,Ki_airspeed=.06))
    write('pid1',dict(B_loop_roll=.04,B_loop_pitch=.08,Kp_pitch_angle=4,Kp_pitch_rate=.23,Ki_pitch_rate=.22,Kff_pitch_rate=.25,Kp_roll_rate=.20,Ki_roll_rate=.04,Kd_roll_rate=.0005,Kff_roll_rate=.105))
    write('pid2',dict(B_loop_roll=.035,B_loop_pitch=.07,Kp_pitch_angle=4,Kp_pitch_rate=.28,Ki_pitch_rate=.25,Kff_pitch_rate=.14,Kp_roll_rate=.26,Ki_roll_rate=.04,Kd_roll_rate=.001,Kff_roll_rate=.065))
    # Outer angle P, filter, rate P/I/D/feedforward for roll and pitch.
    for j,(r,p) in enumerate([
      ((8,.065,.295,.035,.0005,.090),(4.8,.10,.25,.26,0,.28)),
      ((8.5,.055,.35,.03,.0004,.085),(5.5,.09,.27,.29,0,.22)),
      ((8,.07,.38,.035,.0003,.10),(5,.10,.22,.32,.001,.33)),
      ((8.5,.055,.405,.035,.001,.06),(6,.08,.28,.38,.001,.20)),
      ((9,.07,.31,.035,.0005,.095),(5.6,.10,.25,.36,0,.31)),
      ((8,.08,.27,.035,.0004,.14),(6,.10,.23,.4,0,.32))
    ],3):
        gains={}
        for axis,values in [('roll',r),('pitch',p)]:
            for f,v in zip(('Kp_{}_angle','B_loop_{}','Kp_{}_rate','Ki_{}_rate','Kd_{}_rate','Kff_{}_rate'),values):
                gains[f.format(axis)]=v
        write('pid'+str(j),gains)

def incremental_trials():
    # Keep the direct-throttle setting and the 12/23 actuator endpoints.
    pitch=dict(Kp_pitch_angle=5.6,B_loop_pitch=.10,Kp_pitch_rate=.25,Ki_pitch_rate=.36,
               Kd_pitch_rate=0,Kff_pitch_rate=.31)
    for name,kc,kd in [('ibs50',.5,.1),('ibs60',.6,.1),('ibs70',.7,.1),('ibs80',.8,.1),
                       ('ibs65',.65,.08),('ibs75',.75,.08)]:
        write(name,dict(roll_controller=2,**pitch))
        (WORK/'profiles'/name/'ibs.txt').write_text(f'{kc},{kd},0',encoding='ascii')
    for name,G,q,delay_ms,fc in [
        ('indi_dec',-113.65,25,30,6),('indi10',-95.396,25,10,6),
        ('indi13',-161.272,25,10,6),('indi15',-214.708,25,10,6),
        ('indi15q',-214.708,40,10,6),('indi15f',-214.708,35,10,9),
        ('indi17',-275.768,40,10,6),('indi17f',-275.768,38,10,9)]:
        write(name,dict(roll_controller=2,pitch_controller=1,indi_pitch_effectiveness=G,
                       indi_pitch_q_gain=q,indi_pitch_servo_delay_ms=delay_ms,indi_pitch_cmd_lpf_fc_hz=fc,
                       **pitch))
        (WORK/'profiles'/name/'ibs.txt').write_text('0.6,0.1,0',encoding='ascii')
def speed_trials():
    for tag,scale in [('dec_low',.60),('dec_high',1.4)]:
        write(tag,dict(Kp_pitch_rate=.20*scale,Ki_pitch_rate=.15*scale,Kff_pitch_rate=[.5729578*scale,.5729578*scale,.5*scale]))
    write('dec_filter',dict(B_loop_pitch=.10))
    write('dec_ff',dict(Kff_pitch_rate=[.5729578*.6,.5729578*.6,.5*.6]))
    write('dec_p',dict(Kp_pitch_rate=.12))
def robust_trials():
    # Retain the 12/23 damping and throttle mode. Limit gain at high airspeed.
    p=dict(Kp_pitch_angle=5.6,B_loop_pitch=.10,Kp_pitch_rate=.13,Ki_pitch_rate=.27,
           Kd_pitch_rate=0,Kff_pitch_rate=.31)
    r=dict(Kp_roll_angle=9,B_loop_roll=.1,Kp_roll_rate=.18,Ki_roll_rate=.035,
           Kd_roll_rate=.0002,Kff_roll_rate=.1375)
    write('pid9',dict(**r,**p))
    # Omit the override file to test the compiled 0.20 / 0.10 allocator.
    write('ibs20',dict(roll_controller=2,**p))
    write('pid9eq',dict(roll_controller=0,**r,**p))
    write('pid9p',p)
    write('pid7p',dict(Kp_pitch_angle=5.6,B_loop_pitch=.10,Kp_pitch_rate=.25,Ki_pitch_rate=.36,
           Kd_pitch_rate=0,Kff_pitch_rate=.31))
    write('pid7r',dict(Kp_roll_angle=9,B_loop_roll=.07,Kp_roll_rate=.31,Ki_roll_rate=.035,
           Kd_roll_rate=.0005,Kff_roll_rate=.095))
    for name,kc,kd in [('ibs42',.42,.10),('ibs40',.40,.10),('ibs48',.48,.10),
                       ('ibs35',.35,.10),('ibs32',.32,.10),('ibs30',.30,.08),('ibs25',.25,.08)]:
        write(name,dict(roll_controller=2,**p))
        (WORK/'profiles'/name/'ibs.txt').write_text(f'{kc},{kd},0',encoding='ascii')
def combined_trials():
    for tag,G,q,fc in [('a',-214.708,25,3),('b',-214.708,32,3.5),('c',-275.768,32,3.5),
                       ('d',-161.272,22,2.5),('e',-214.708,18,2.5),('f',-275.768,25,2.5),
                       ('g',-275.768,35,2.5),('h',-214.708,32,2),('i',-214.708,35,4.5),
                       ('j',-161.272,32,2.5),('k',-214.708,40,2.5),('m',-214.708,40,1.5)]:
        name='mix_'+tag
        write(name,dict(roll_controller=2,pitch_controller=1,indi_pitch_effectiveness=G,
                       indi_pitch_q_gain=q,indi_pitch_servo_delay_ms=10,indi_pitch_cmd_lpf_fc_hz=fc))
        (WORK/'profiles'/name/'ibs.txt').write_text('0.42,0.1,0',encoding='ascii')
    # Isolate the common-mode gain at high speed, keeping INDI and opposing gain fixed.
    for tag,kc in [('32',.32),('25',.25),('20',.20),('15',.15),('12',.12)]:
        name='mix_g'+tag
        write(name,dict(roll_controller=2,pitch_controller=1,indi_pitch_effectiveness=-275.768,
                       indi_pitch_q_gain=35,indi_pitch_servo_delay_ms=10,indi_pitch_cmd_lpf_fc_hz=2.5))
        (WORK/'profiles'/name/'ibs.txt').write_text(f'{kc},0.1,0',encoding='ascii')
    write('mix_default',dict(roll_controller=2,pitch_controller=1,indi_pitch_effectiveness=-275.768,
                             indi_pitch_q_gain=35,indi_pitch_servo_delay_ms=10,indi_pitch_cmd_lpf_fc_hz=2.5))
if __name__=='__main__':
    source=Path(sys.argv[1]) if len(sys.argv)>1 else (ARCHIVE if ARCHIVE.is_dir() else WORK/'input')
    if not (source/'A/params.cfg').is_file():
        raise SystemExit('Pass the 1223 flexible flight folder containing A, B, C/params.cfg.')
    prepare(source)
    pid_trials()
    incremental_trials()
    speed_trials()
    robust_trials()
    combined_trials()
