"""Build and replay the production controllers and UART parsers without hardware."""
import os
from pathlib import Path
import subprocess
import sys

root = Path(__file__).resolve().parents[2]
here = Path(__file__).resolve().parent
work = root / "build" / "rtos_replay"
work.mkdir(parents=True, exist_ok=True)
compiler = os.environ.get("CXX", "g++")
if Path(compiler).is_absolute():
    os.environ["PATH"] = str(Path(compiler).parent) + os.pathsep + os.environ.get("PATH", "")
src = root / "src"
for option in (None, "USE_MPU6050_I2C", "USE_ICM42688P_I2C"):
    exe = work / f"imu-{option or 'default'}.exe"
    subprocess.run([compiler, "-std=c++17", "-O3", "-ffast-math",
                    *([f"-D{option}"] if option else []), "-I", here / "stubs", "-I", src,
                    here / "imu.cpp", src / "sensors/filters.cpp", src / "sensors/imu_filter.cpp",
                    "-o", exe], check=True)
    subprocess.run([exe], check=True)

files = [here / "replay.cpp", src / "config/aircraft_config.cpp",
         src / "sensors/filters.cpp", src / "parameters/control_parameters.cpp"]
for folder in ("control", "allocation", "interaircraft_comm"):
    files.extend(sorted((src / folder).rglob("*.cpp")))
for count in (map(int, sys.argv[1:]) if sys.argv[1:] else (1, 3, 5, 7)):
    exe = work / f"replay-{count}.exe"
    subprocess.run([compiler, "-std=c++17", "-O3", "-ffast-math",
                    f"-DCOFLY_AIRCRAFT_COUNT={count}", "-I", here / "stubs",
                    "-I", src, *files, "-o", exe], check=True)
    subprocess.run([exe, "master"], check=True)
    if count > 1:
        for role in ("left", "right"):
            subprocess.run([exe, role], check=True)
