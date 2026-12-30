"""Keep the 12/23 flexible aircraft pitch controller, with only the chosen Ki change."""
from pathlib import Path
import sys,zlib
from prepare_pitch_b import read

roll_fields=('Kp_roll_angle','Ki_roll_angle','B_loop_roll','Kp_roll_rate','Ki_roll_rate','Kd_roll_rate','Kff_roll_rate')

def prepare(src,work):
    for name,b0 in (('pid7','0.07'),('pid9','0.1')):
        for board in 'ABC':
            key=Path(board)/'params.cfg'
            flight=(src/'dec_seg'/key).read_bytes()
            base=read(flight,board)
            tuned=read((src/name/key).read_bytes(),board)
            assert base['Kp_pitch_rate:float']=='0.2' and base['Ki_pitch_rate:float']=='0.15'
            assert base['B_loop_pitch:float']=='1' and tuned['B_loop_roll:float']==b0
            assert base['roll_controller:int']=='1' and base['pitch_controller:int']=='0'
            assert len(base)==141 and base['Kp_pitch_angle:float']==('3.1' if board=='A' else '3.6')
            assert base['Kff_pitch_rate:float']==('0.5' if board=='C' else '0.5729578')
            for suffix,b in (('_b1',b0),('_r1','1')):
                params=base.copy()
                for field in roll_fields:
                    params[field+':float']=tuned[field+':float']
                params['B_loop_roll:float']=b
                params['Ki_pitch_rate:float']='0.16'
                head=flight.decode().splitlines()[:2]
                body=('\n'.join(head+[k+'='+v for k,v in params.items()])+'\n').encode()
                v=body+f'CRC32={zlib.crc32(body):08x}\n'.encode()
                assert read(v,board)==params
                f=work/'profiles'/(name+suffix)/key
                if f.is_file():assert f.read_bytes()==v,f
                else:
                    f.parent.mkdir(exist_ok=True,parents=True)
                    f.write_bytes(v)
    print('Validated all 12 profiles against dec_seg. Pitch P unchanged, rate Ki 0.15 to 0.16.')

if __name__=='__main__':prepare(*map(Path,sys.argv[1:]))
