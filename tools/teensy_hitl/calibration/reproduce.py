"""Run from the archive or checkout. No SD, hardware or MATLAB required."""
from pathlib import Path
import argparse
import csv
import hashlib
import json
import os
import shutil
import subprocess
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
BUNDLE = ROOT.parents[1]
OUT = ROOT / 'runs' / 'bailuyuan_fit'
DEPENDENCIES = BUNDLE / 'deps'
REFERENCE = BUNDLE / 'results' / 'fit'


def run(name, *args):
    print(f'\n-- {name} --', flush=True)
    subprocess.run([sys.executable, '-B', HERE / name, *args], cwd=ROOT, check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--flights', type=Path, default=BUNDLE / 'flights')
    parser.add_argument('--rebuild', action='store_true', help='Recompile the probe with MinGW-w64')
    parser.add_argument('--compiler', type=Path, help='Path to g++.exe for --rebuild')
    parser.add_argument('--check-only', action='store_true', help='Validate hashes and trim without refitting')
    parser.add_argument('--plot', action='store_true', help='Also render the comparison in MATLAB')
    args = parser.parse_args()
    os.environ.update(OPENBLAS_NUM_THREADS='1', PYTHONUTF8='1')
    import numpy as np
    OUT.mkdir(parents=True,exist_ok=True)
    raw = args.flights.resolve()
    manifest = REFERENCE / 'manifest.json'
    if manifest.is_file():
        files = json.loads(manifest.read_text(encoding='utf8'))
        for row in files.values():
            csv_path = raw / row['csv']
            for source, key in [(csv_path, 'sha256'), (csv_path.with_name('params.cfg'), 'cfg_sha256')]:
                if hashlib.sha256(source.read_bytes()).hexdigest() != row[key]:
                    raise ValueError(f'Input mismatch: {source}')
        print('Six flight logs and configurations verified.', flush=True)
    if args.rebuild or args.compiler or not (DEPENDENCIES/'probe.dll').is_file():
        run('build_probe.py', *([args.compiler.resolve()] if args.compiler else []))
    else:
        shutil.copyfile(DEPENDENCIES/'probe.dll', OUT/'probe.dll')
    run('install_case3.py')
    if args.check_only:
        return
    run('install_case3.py', '--prepare-fit')
    run('flight_logs.py', raw)
    for name in ('calibrate.py','validate.py','ablation.py','assisted.py'):
        run(name)
    run('install_case3.py','--verify-fit')
    run('effectiveness.py')
    if (REFERENCE/'fitted.txt').is_file():
        np.testing.assert_allclose(np.loadtxt(OUT/'fitted.txt'),np.loadtxt(REFERENCE/'fitted.txt'),
                                   rtol=1e-4,atol=1e-6)
        def read(folder, name):
            with (folder/name).open(newline='',encoding='utf8') as f:
                return list(csv.DictReader(f))
        for name in ('trim.csv','sensitivity.csv','modes.csv','windows.csv','validation.csv','assisted.csv','ablation.csv','effectiveness.csv'):
            rows, expected = read(OUT,name),read(REFERENCE,name)
            if len(rows)!=len(expected) or not rows:
                raise ValueError(f'Row count mismatch: {name}')
            for a,b in zip(rows,expected):
                for column,value in b.items():
                    try:
                        v = float(value)
                    except ValueError:
                        if a[column] != value:
                            raise ValueError(f'Label mismatch: {name} {column}')
                    else:
                        np.testing.assert_allclose(float(a[column]),v,rtol=1e-4,atol=1e-6,
                                                   err_msg=f'{name} {column}')
        print('PASS: fitted vector and all eight numerical tables match the archive.')
    if args.plot:
        subprocess.run(['matlab','-batch',"run('calibration/plot_calibration.m')"],cwd=ROOT,check=True)
    print(f'Output: {OUT}')


if __name__=='__main__':
    main()
