"""Create an isolated timing experiment. Hold tests use the same timing on all surfaces."""
from pathlib import Path
import argparse
import shutil

root=Path(__file__).resolve().parents[1]
work=root/'runs/tuning_1223'


def prepare(ms, hold):
    # Copy a complete local SIL tree, excluding caches, hardware and flight files.
    dst=work/('delay'+str(ms)+('hold' if hold else ''))/'tools/teensy_hitl'
    dst.mkdir(exist_ok=True,parents=True)
    for sub in ['host','scripts','plants','build/sil/n3','build/models/n3','runs/tuning_1223/profiles']:
        shutil.copytree(root/sub,dst/sub,dirs_exist_ok=True,ignore=shutil.ignore_patterns('__pycache__'))
    for p in (root/'build').glob('*.mexw64'):
        if not p.name.startswith('flexible_'):shutil.copyfile(p,dst/'build'/p.name)
    shutil.copyfile(root/'runFlightTuningSil.m',dst/'runFlightTuningSil.m')
    config=dst.parents[1]/'src/config'
    config.mkdir(parents=True,exist_ok=True)
    shutil.copyfile(root.parents[1]/'src/config/aircraft_config.h',config/'aircraft_config.h')
    h=dst/'plants/flexible/ElevatorServo.h'
    text=h.read_text(encoding='utf8')
    assert text.count('ServoDelay delay;')==1 and text.count('delay.step(target)')==1
    # Identical five-tick FIFOs in series. Retain a single 15 ms first-order lag.
    n=ms//10
    delayed='target'
    for i in range(n):
        delayed=f'delay[{i}].step({delayed})'
    h.write_text(text.replace('ServoDelay delay;',f'ServoDelay delay[{n}];')
                 .replace('delay.step(target)',delayed),encoding='utf8')
    if hold:
        # Sample only the surface targets once per 20 ms; throttle and IMU stay unchanged.
        # 10 ms chain + 0..18 ms ZOH, or 20 ms chain + 0..18 ms ZOH.
        h=dst/'plants/flexible/AileronServo.h'
        text=h.read_text(encoding='utf8')
        assert text.count('delay.step(target)')==1
        h.write_text(text.replace('ServoDelay delay;',f'ServoDelay delay[{n}];')
                     .replace('delay.step(target)',delayed),encoding='utf8')
        h=dst/'plants/flexible/Actuator.h'
        text=h.read_text(encoding='utf8')
        assert text.count('const int n=a.count;')==1 and text.count('.step(inputs[')==4
        h.write_text(text.replace('double stepMs=0;', 'double stepMs=0; double held[15]{};')
            .replace('const int n=a.count;', '''const int n=a.count;
        if(tick%10==0) for(int i=0;i<3*n;i++)held[i]=inputs[i];''')
            .replace('.step(inputs[','.step(held[',3),encoding='utf8')
    (dst/'_work').mkdir(exist_ok=True)
    print('MATLAB working directory:',dst)
    print("addpath(fullfile(pwd,'scripts'));cd _work;buildFlexible;cd ..;rehash")
    print("runFlightTuningSil(string(strsplit('dec_seg dec_low dec_eq pid7')),'speed');")


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('ms',type=int,choices=[10,20,30])
    parser.add_argument('--hold',action='store_true')
    args=parser.parse_args()
    if args.hold and args.ms==30:parser.error('Do not add a 20 ms hold to the lumped 30 ms estimate.')
    prepare(args.ms,args.hold)
