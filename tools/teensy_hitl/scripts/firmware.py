"""Build only. Never run upload, monitor or device discovery."""
import os, subprocess, time, shutil, sys
from pathlib import Path
from aircraft_count import SUPPORTED_COUNTS
root=Path(__file__).resolve().parents[1]
repo=root.parents[1]
pio=shutil.which('pio') or shutil.which('platformio') or Path.home()/'.platformio/penv/Scripts/pio.exe'
env=dict(os.environ,PLATFORMIO_SETTING_ENABLE_TELEMETRY='no',
         PLATFORMIO_SETTING_CHECK_PLATFORMIO_INTERVAL='0',PLATFORMIO_SETTING_CHECK_PLATFORMS_INTERVAL='0',
         PLATFORMIO_SETTING_CHECK_LIBRARIES_INTERVAL='0')
out=root/'runs'/time.strftime('%Y%m%d-%H%M%S-pio')
out.mkdir(parents=True)
print(out,pio,flush=True)
subprocess.run([pio,'--version'],env=env,check=True)
names=['teensy41','teensy41_debug','teensy41_hil']
failed=[]
# The explicit matrix only changes compiler flags inside these child processes.
# Finish with a normal build so the shared firmware.elf follows aircraft_config.h.
matrix=sys.argv[1:]==['--matrix']
jobs=[('teensy41_hil',n) for n in SUPPORTED_COUNTS] if matrix else []
jobs.extend((key,None) for key in (names if matrix else (sys.argv[1:] or names)))
for name,count in jobs:
    assert name in names
    options=env.copy()
    label=name
    if count:
        label+=f'-{count}'
        options['PLATFORMIO_BUILD_FLAGS']=f'-DCOFLY_AIRCRAFT_COUNT={count}'
        options['PLATFORMIO_BUILD_DIR']=str(out/f'n{count}')
    log=out/(label+'.log')
    with log.open('wb') as stream:
        result=subprocess.run([pio,'run','-e',name,'-j','6'],env=options,cwd=repo,stdout=stream,stderr=subprocess.STDOUT)
    s=log.read_text(errors='replace')
    print(label,s[-550:],flush=True)
    if result.returncode:
        failed.append(label)
        continue
    build=(out/f'n{count}' if count else repo/'.pio/build')/name
    nm=Path(pio).resolve().parents[2]/'packages/toolchain-gccarmnoneeabi-teensy/bin/arm-none-eabi-nm.exe'
    if nm.exists():
        symbols=subprocess.check_output([nm,'-C',build/'firmware.elf'],text=True,errors='replace')
        hits=[s for s in symbols.splitlines() if any(k in s for k in ('Hil::','hilSetup()', 'QNEthernet','hilLoop()'))]
        (out/(label+'.symbols')).write_text('HITL symbols: '+str(len(hits))+'\n'+'\n'.join(hits))
        assert bool(hits)==(name=='teensy41_hil')
        assert ('qindesign::network::' in symbols)==(name=='teensy41_hil')
        assert ('Debug::begin(' in symbols)==(name=='teensy41_debug')
    if name!='teensy41_hil':
        assert 'QNEthernet' not in s and not list(build.rglob('hil_*.o'))
    else:
        assert list(build.rglob('hil_session*.o'))
if failed:
    raise SystemExit('Failed: '+str(failed))
