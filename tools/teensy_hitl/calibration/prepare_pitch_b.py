"""Prepare isolated three-aircraft SIL profiles. Only the pitch target weight may differ."""
import csv
import zlib
import sys
from pathlib import Path

def read(raw,board):
    lines=raw.decode('utf-8').splitlines()
    assert lines[0]==f'COFLY_PARAMS AIRCRAFT_COUNT=3 AIRCRAFT_ID={ord(board)-64}'
    assert lines[1]==f'COUNT={len(lines)-3}'
    assert zlib.crc32(('\n'.join(lines[:-1])+'\n').encode())==int(lines[-1].split('=')[1],16)
    values=dict(s.split('=',1) for s in lines[2:-1])
    assert len(values)==len(lines)-3
    return values

def prepare(work,baseline):
    for name in ('pid7','pid9'):
        for board in 'ABC':
            key=Path(board)/'params.cfg'
            raw=(baseline/name/key).read_bytes()
            params=read(raw,board)
            assert params['B_loop_pitch:float']=='0.1'
            assert params['roll_controller:int']=='1' and params['pitch_controller:int']=='0'
            assert params['B_loop_roll:float']==('0.07' if name=='pid7' else '0.1')
            for suffix,value in (('b01','0.1'),('b1','1')):
                label=name+'_'+suffix
                dst=work/'profiles'/label/key
                body=raw.split(b'CRC32=')[0].replace(b'B_loop_pitch:float=0.1\n',('B_loop_pitch:float='+value+'\n').encode())
                new=body+f'CRC32={zlib.crc32(body):08x}\n'.encode()
                knobs=read(new,board)
                assert knobs=={**params,'B_loop_pitch:float':value}
                assert suffix!='b01' or new==raw
                if dst.exists(): assert dst.read_bytes()==new, dst
                else:
                    dst.parent.mkdir(parents=True,exist_ok=True)
                    dst.write_bytes(new)
                print(label,board,len(knobs),'parameters, pitch B =',value, 'CRC OK')

if __name__=='__main__':
    work=Path(sys.argv[1]) if len(sys.argv)>1 else Path('tools/teensy_hitl/runs/tuning_1223')
    prepare(work,Path(sys.argv[2]) if len(sys.argv)>2 else work/'profiles')
