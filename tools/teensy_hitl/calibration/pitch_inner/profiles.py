"""Use only the rigid-aircraft pitch-rate gains in the 1223 flexible configuration."""
import argparse
import hashlib
from pathlib import Path
import shutil
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from tuning import WORK, ROOT, read, write

RATE = ('Kp_pitch_rate','Ki_pitch_rate','Kd_pitch_rate','Kff_pitch_rate')
DEST = ROOT/'runs/pitch_inner_comparison'

def prepare(source):
    rigid=[]
    for board in 'ABC':
        a,b,flex = [source/name/board/'params.cfg' for name in ('刚性1','刚性2','柔性1')]
        assert a.read_bytes()==b.read_bytes()
        assert (WORK/'input'/board/'params.cfg').read_bytes()==flex.read_bytes()
        rigid.append(read(a,board))
        orig=read(flex,board)
        for k in ['pitch_controller:int','integralControlEnabled:int','i_limit_pitch_rate:float','B_loop_pitch:float']:
            assert rigid[-1][k]==orig[k]
        for p in (a,b,flex):
            saved=DEST/'inputs'/p.relative_to(source)
            saved.parent.mkdir(exist_ok=True,parents=True)
            if saved.resolve()!=p.resolve():shutil.copyfile(p,saved)
        print(board,[rigid[-1][k+':float'] for k in RATE], [orig[k+':float'] for k in RATE])
    for trial,keys in [('rig_inner',RATE),('rig_p',RATE[:1]),('rig_iff',RATE[1:]),('rig_eq',RATE),('flex_inner',())]:
        values={k:[data[k+':float'] for data in rigid] for k in keys}
        write(trial,dict(roll_controller=int(trial!='rig_eq'),**values))
        for board in 'ABC':
            baseline=read(WORK/'profiles'/('dec_eq' if trial=='rig_eq' else 'dec_seg')/board/'params.cfg',board)
            check=read(WORK/'profiles'/trial/board/'params.cfg',board)
            assert set(check)==set(baseline)
            assert all(k.split(':')[0] in keys or check[k]==baseline[k] for k in baseline)
        for name in ('delay30','delay20hold','delay10hold'):
            copy=WORK/name/'tools/teensy_hitl/runs/tuning_1223/profiles'
            if copy.exists():shutil.copytree(WORK/'profiles'/trial,copy/trial,dirs_exist_ok=True)
    print('All pitch-rate trial profiles checked.')

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('source',type=Path)
    prepare(parser.parse_args().source)
