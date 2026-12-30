"""Validate a three-board parameter file before comparing fields."""
import zlib

def read(raw,board):
    lines=raw.decode('utf-8').splitlines()
    assert lines[0]==f'COFLY_PARAMS AIRCRAFT_COUNT=3 AIRCRAFT_ID={ord(board)-64}'
    assert lines[1]==f'COUNT={len(lines)-3}'
    assert zlib.crc32(('\n'.join(lines[:-1])+'\n').encode())==int(lines[-1].split('=')[1],16)
    values=dict(s.split('=',1) for s in lines[2:-1])
    assert len(values)==len(lines)-3
    return values
