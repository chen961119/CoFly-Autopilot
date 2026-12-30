"""Recompute all aggregate tables from archived SIL traces without touching reference files."""
import csv
import math
import sys
from pathlib import Path
from audit_speed import study
from audit_tuning import summarize
from tuning import read

def verify(source, rebuilt):
    def rows(path):
        with path.open(newline='',encoding='utf8') as f:
            return list(csv.DictReader(f))
    a, b = rows(source), rows(rebuilt)
    assert len(a)==len(b) and a,source
    for x,y in zip(a,b):
        assert x.keys()==y.keys()
        for key,u in x.items():
            v=y[key]
            if u!=v:
                assert math.isclose(float(u),float(v),rel_tol=1e-7,abs_tol=1e-9),(key,u,v)

def main():
    root=Path(__file__).resolve().parents[1]
    trials=Path(sys.argv[1]) if len(sys.argv)>1 else root.parents[1]/'results/tuning'
    for mode in ('','delay30','delay10hold','delay20hold'):
        f=trials/mode
        out=root/'runs/audit'/mode
        out.mkdir(parents=True,exist_ok=True)
        for p in f.glob('*/*/metrics.csv'):
            for board in 'ABC':
                read(trials/'profiles'/p.parent.name/board/'params.cfg',board)
        summarize(f,out)
        study(f,out)
        for name in ('summary.csv','speed_windows.csv'):
            verify(f/name,out/name)
    print('PASS: all tuning tables, PWM counts, tracking errors and speed windows.')

if __name__=='__main__':
    main()
