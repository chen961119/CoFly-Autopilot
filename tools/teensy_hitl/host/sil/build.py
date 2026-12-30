"""Build the Windows SIL node directly from the flight sources. No PlatformIO."""
import argparse
import ctypes
import concurrent.futures
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
SRC = ROOT.parents[1] / 'src'
sys.path.insert(0, str(ROOT / 'scripts'))
from aircraft_count import aircraft_count

# Keep physical drivers and firmware entry points out of the desktop library.
def sources():
    yield HERE / 'node.cpp'
    yield from sorted((SRC / 'control').rglob('*.cpp'))
    for folder, names in {
        'flight_mode_manager': 'control_modes',
        'tasks': 'control_task airspeed_task',
        'airspeed': 'throttle_controller',
        'mixer': ('common_master_mixer equivalent_master_mixer segmented_master_mixer '
                        'ibs_master_mixer aileron_actuator_model '
                        'slave_mixer command_fusion command_generation mix_controls'),
        'config': 'aircraft_config',
        'mixer/actuators': 'actuator_output',
        'telemetry': 'debug_print',
        'links': 'interaircraft_common interaircraft_comm',
        'math': 'math_utils',
        'system': 'flight_clock',
        'sensors': 'sensor_processing',
        'imu': 'filters',
        'radio': 'radio_comm',
        'logger': 'flight_service_sample',
        'parameters': 'control_parameters parameter_record parameter_text parameter_registry radio_tuning',
        'hil': ('hil_adapter hil_clock hil_control_lifecycle hil_firmware_backend hil_log_reply '
                'hil_output hil_runtime hil_profile hil_protocol hil_serial_hooks hil_serial_phase '
                'hil_session hil_virtual_params'),
    }.items():
        for name in names.split():
            yield SRC / folder / (name + '.cpp')


def build(compiler, count, work, output):
    compiler = Path(compiler)
    if not compiler.suffix and compiler.with_suffix('.exe').is_file():
        compiler = compiler.with_suffix('.exe')
    env = os.environ.copy()
    msvc = compiler.stem.lower() == 'cl'
    if msvc:
        vc = next((p for p in compiler.parents if p.name.lower() == 'vc'), None)
        if not vc:
            raise RuntimeError('Cannot locate Visual Studio VC tools from ' + str(compiler))
        setup = vc / 'Auxiliary/Build/vcvars64.bat'
        settings = subprocess.check_output(f'call "{setup}" >nul && set', shell=True, text=True)
        env.update(line.split('=', 1) for line in settings.splitlines() if '=' in line and not line.startswith('='))
    else:
        env['PATH'] = str(compiler.parent) + os.pathsep + env['PATH']
    includes = [HERE / 'include', SRC, ROOT / 'plants/multibody/cpp/third_party/eigen3']
    defines = ['COFLY_BUILD_HIL=1', 'COFLY_BUILD_SIL=1', f'COFLY_AIRCRAFT_COUNT={count}',
               'NDEBUG', 'EIGEN_DONT_PARALLELIZE']
    flags = (['/nologo', '/std:c++17', '/EHsc', '/utf-8', '/MT', '/O2', '/c'] if msvc
             else ['-std=c++17', '-O2', '-c'])
    flags += ['-D' + d for d in defines] + ['-I' + str(p) for p in includes]

    def compile_one(source):
        obj = source.stem + '.obj'
        target = ['/Fo' + obj] if msvc else ['-o', obj]
        subprocess.run([compiler, *flags, source, *target], env=env, cwd=work, check=True)
        return obj

    files = list(sources())
    with concurrent.futures.ThreadPoolExecutor(max_workers=min(6, os.cpu_count() or 1)) as pool:
        jobs = [pool.submit(compile_one, f) for f in files]
        objects = []
        for job in concurrent.futures.as_completed(jobs):
            objects.append(job.result())
    dll = work / 'cofly_sil.dll'
    flags = ['/nologo', '/LD', '/Fe:' + str(dll)] if msvc else ['-shared', '-static', '-o', dll]
    subprocess.run([compiler, *flags, *sorted(objects)], env=env, cwd=work, check=True)
    output.mkdir(exist_ok=True, parents=True)
    for i in range(count):
        shutil.copyfile(dll, output / f'node_{i+1}.dll')
    library = ctypes.CDLL(str(dll))
    buffer = ctypes.create_string_buffer(1024)
    rows = []
    while True:
        size = library.sil_descriptor(len(rows), buffer, len(buffer))
        if size == 0:
            break
        if not 0 < size < len(buffer):
            raise RuntimeError('Invalid parameter descriptor')
        rows.append(buffer.raw[:size])
    if sum(map(len, rows)) > 65536:
        raise RuntimeError('Parameter definitions exceed local transport capacity')
    (output / 'parameters.tsv').write_bytes(b''.join(rows))
    import _ctypes
    _ctypes.FreeLibrary(library._handle)
    print(f'  SIL  {len(files)} C++ sources, {count} independent nodes', flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('compiler')
    args = parser.parse_args()
    count = aircraft_count()
    (ROOT / '_work').mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=ROOT / '_work') as tmp:
        build(args.compiler, count, Path(tmp), ROOT / 'build/sil' / f'n{count}')
