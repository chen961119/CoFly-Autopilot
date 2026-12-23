"""Isolated local CoFly batch sessions. No hardware discovery."""
from pathlib import Path
import os, time, socket, subprocess, sys, argparse, shutil, json
from aircraft_count import aircraft_count, HEADER, DEFINE, SUPPORTED_COUNTS
ROOT = Path(__file__).resolve().parents[1]
BUILD_ACTIONS = ('build', 'models')


def validate_sessions(path, stats, sessions):
    n=stats['count']
    aborts = stats['abort_nodes']
    assert len(aborts)==sessions and all(v==list(range(1,n+1)) for v in aborts.values())
    assert set(aborts)==set(stats['commits'])
    assert stats['withheld_commit_replies']==(3 if sessions>1 else 0)
    for sid, counts in stats['commits'].items():
        if sid=='77777':
            assert counts==[5]*(n-1)+[4]
        else:
            assert counts[0]>0 and len(set(counts))==1
    if (path/'fleet.json').exists():
        rows=json.loads((path/'fleet.json').read_text()).values()
    elif (path/'flexible.json').exists():
        rows=json.loads((path/'flexible.json').read_text()).values()
    else:
        rows=[json.loads((path/'multibody.json').read_text())]
        if sessions>1:
            rows.extend(json.loads((path/'performance.json').read_text()).values())
    for row in rows:
        counts=stats['commits'][str(int(row['session']))]
        assert row['completed']==row['plant']==min(counts)
        if 'expectedRadio' in row:
            samples=stats['radio_samples_board_A'][str(int(row['session']))]
            for step, expected in zip(('0','249'),row['expectedRadio'],strict=True):
                assert samples[step]==expected, (step,samples[step],expected)


def run(action, code, sessions=0, extra=(), test_count=None):
    if not shutil.which('matlab'):
        raise SystemExit('MATLAB executable missing from PATH')
    path = ROOT / 'runs' / (time.strftime('%Y%m%d-%H%M%S-') + action)
    path.mkdir(parents=True)
    print(path, flush=True)
    env = dict(os.environ, TEMP=str(path), TMP=str(path), MATLAB_PREFDIR=str(path/'prefs'),
               COFLY_RUN=str(path), COFLY_ROOT=str(ROOT), MATLABPATH=str(path))
    env.pop('COFLY_VERIFY_HEADER',None)
    if test_count is not None:
        # Only verification writes a derived header, always under runs/.
        header = path/'aircraft_config.h'
        header.write_text(DEFINE.sub(lambda m:m[1]+str(test_count),HEADER.read_text(encoding='utf8')),encoding='utf8')
        assert aircraft_count(header=header)==test_count
        env['COFLY_VERIFY_HEADER']='1'
    (path/'prefs').mkdir()
    (path/'startup.m').write_text("disp('CoFly isolated startup')\n")
    mock = None
    try:
        if sessions:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                sock.bind(('127.0.0.1',24550))
            ready = path/'ready'
            mock = subprocess.Popen([sys.executable, ROOT/'host/mock/mock_boards.py',
                '--ready-file',ready,'--output',path/'mock_loopback.json','--max-sessions',str(sessions),
                '--fault-session','77777','--fault-step','4','--timeout','240',*extra], cwd=path, env=env)
            for _ in range(150):
                if ready.exists() and ready.read_text()=='READY':
                    break
                if mock.poll() is not None:
                    raise RuntimeError('Mock failed to bind')
                time.sleep(.05)
            else:
                raise TimeoutError('mock READY')
        setup = ("root=getenv('COFLY_ROOT'); restoredefaultpath; disp(version); disp(prefdir);"
                 "addpath(fullfile(root,'scripts'));"
                 "Simulink.fileGenControl('set','CacheFolder',fullfile(pwd,'cache'),'CodeGenFolder',fullfile(pwd,'codegen'),'createDir',true);")
        if action not in BUILD_ACTIONS and (ROOT/'verification').is_dir():
            setup += "addpath(fullfile(root,'verification'));"
        batch = subprocess.Popen(['matlab','-wait','-sd',path,'-logfile',path/'matlab.log','-batch',setup+code],
                                 cwd=path,env=env)
        try:
            if batch.wait(timeout=1200):
                raise RuntimeError(f'MATLAB failed. See {path / "matlab.log"}')
        finally:
            if batch.poll() is None:
                if os.name == 'nt':
                    subprocess.run(['taskkill','/PID',str(batch.pid),'/T','/F'],check=False)
                if batch.poll() is None:
                    batch.kill()
                batch.wait()
        if mock:
            if mock.wait(timeout=10): raise RuntimeError('mock failed')
            stats=json.loads((path/'mock_loopback.json').read_text())
            validate_sessions(path, stats, sessions)
    finally:
        if mock and mock.poll() is None:
            mock.terminate()
            mock.wait()
    return path


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('action', choices=['build','counts','smoke','verify','reference','models','all','recheck','short','suite','rc-check'])
    parser.add_argument('--reference',type=Path)
    parser.add_argument('--plant',choices=['multibody','flexible'],default='multibody')
    parser.add_argument('--thrust-slope',type=float,default=.01,help='simulation N per microsecond around trim')
    parser.add_argument('--verify-count',type=int,help='isolated loopback regression with a copied header')
    args=parser.parse_args()
    if args.action not in BUILD_ACTIONS and not (ROOT/'verification').is_dir():
        parser.error(f'{args.action} 需要可选的 verification/ 验证源码。仅构建主机请使用 buildHIL 或 python scripts/run.py build。')
    plant=args.plant
    if args.verify_count is not None and args.action not in ('short','suite','rc-check','models','smoke'):
        parser.error('--verify-count is for isolated loopback checks only')
    if args.action=='counts':
        from tempfile import TemporaryDirectory
        with TemporaryDirectory() as folder:
            header=Path(folder)/'aircraft_config.h'
            for n in range(1,10):
                header.write_text(f'#define COFLY_AIRCRAFT_COUNT {n} // verification\n',encoding='utf8')
                for name,supported in [('multibody',SUPPORTED_COUNTS),('flexible',(3,5))]:
                    try:
                        assert aircraft_count(name,header)==n
                    except ValueError:
                        assert n not in supported
                    else:
                        assert n in supported
        print('PASS Python 18 plant/count combinations')
        run('counts','checkCountContracts')
        sys.exit(0)
    try:
        count=aircraft_count(plant) if args.verify_count is None else args.verify_count
    except ValueError as error:
        parser.error(str(error))
    if plant=='flexible' and count not in (3,5):
        parser.error(f'flexible 不支持 {count} 机。仅 3、5 机有完整数据。')
    if count not in SUPPORTED_COUNTS:
        parser.error('unsupported aircraft count')
    if not (0<args.thrust_slope<float('inf')): parser.error('invalid thrust slope')
    os.environ['COFLY_THRUST_SLOPE']=str(args.thrust_slope)
    if args.action in ('build','all','recheck'):
        run('build',"addpath(root);buildHIL")
        if args.action=='build':
            sys.exit(0)
    if args.action=='smoke':
        run('smoke','smokeHIL',test_count=args.verify_count)
        sys.exit(0)
    if args.action=='models':
        run('models','buildHILModels',test_count=args.verify_count)
        sys.exit(0)
    if args.action=='verify':
        if not args.reference: parser.error('verify requires a reference directory')
        os.environ['COFLY_REFERENCE']=str(args.reference.resolve(strict=True))
        run('verify','verifyMex')
        sys.exit(0)
    if args.action=='reference':
        run('reference','tonyReference')
        sys.exit(0)
    if count!=3:
        actions=['short','suite','rc-check'] if args.action in ('all','recheck') else [args.action]
        for action in actions:
            mode='flexible-suite' if plant=='flexible' else 'preset'
            code=f"fleetLoop('{plant}','{action}')"
            sessions={'short':1,'suite':3,'rc-check':1}[action]
            run(f'{plant}-{count}-{action}',code,sessions,('--mode',mode),args.verify_count)
        sys.exit(0)
    if args.verify_count is not None:
        parser.error('Use the regular three-aircraft regression with the default header')
    if plant=='flexible':
        if args.action in ('short','all','recheck'):
            run('flexible-short','flexibleLoop(false)',1,('--mode','trim'))
        if args.action in ('suite','all','recheck'):
            run('flexible-suite','flexibleLoop(true)',7,('--mode','flexible-suite'))
        if args.action in ('rc-check','all'):
            run('flexible-rc','flexibleRcTest',1,('--mode','pulse'))
    else:
        if args.action=='rc-check':
            parser.error('Three-aircraft multibody RC checks are included in suite')
        if args.action in ('short','all','recheck'):
            run('short','shortRun',1)
        if args.action in ('suite','all','recheck'):
            run('suite',"runRtVerificationSuite('part1');runRtVerificationSuite('part2');",8)
