"""Read the same default aircraft count as PlatformIO, without editing the header."""
from pathlib import Path
import re

HEADER = Path(__file__).resolve().parents[3] / 'src/config/aircraft_config.h'
DEFINE = re.compile(r'(?m)^([ \t]*#[ \t]*define[ \t]+COFLY_AIRCRAFT_COUNT[ \t]+)([1-9]\d*)[ \t]*(?://[^\n]*)?$')
SUPPORTED_COUNTS = (1, 3, 5, 7)


def aircraft_count(plant='multibody', header=HEADER):
    text = re.sub(r'/\*.*?\*/', '', header.read_text(encoding='utf-8-sig'), flags=re.S)
    matches = DEFINE.findall(text)
    if len(matches) != 1:
        raise ValueError(f'{header}: expected one integer definition of COFLY_AIRCRAFT_COUNT')
    n = int(matches[0][1])
    if plant == 'flexible' and n not in (3, 5):
        raise ValueError(f'flexible 不支持 {n} 机。仅 3、5 机有完整数据。')
    if n not in SUPPORTED_COUNTS:
        raise ValueError(f'COFLY_AIRCRAFT_COUNT={n} 不受主代码支持，仅支持 1、3、5、7。')
    return n
