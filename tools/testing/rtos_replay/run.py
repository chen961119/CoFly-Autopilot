"""Build and replay the production controllers and CAN FD links without hardware."""
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
from telemetry_check import check_telemetry

root = Path(__file__).resolve().parents[3]
here = Path(__file__).resolve().parent
work = root / "build" / "rtos_replay"
work.mkdir(parents=True, exist_ok=True)
compiler = os.environ.get("CXX", "g++")
if Path(compiler).is_absolute():
    os.environ["PATH"] = str(Path(compiler).parent) + os.pathsep + os.environ.get("PATH", "")
src = root / "src"

ms4525 = work / "ms4525.exe"
subprocess.run([compiler, "-std=c++17", "-O2", "-ffast-math", "-I", here / "stubs/ms4525",
                "-I", here / "stubs", "-I", src, "-I", root / "lib/MS4525",
                here / "ms4525.cpp", root / "lib/MS4525/MS4525.cpp",
                src / "air_sensor/airspeed_sensor.cpp", "-o", ms4525], check=True)
subprocess.run([ms4525], check=True)

# Override only the active IMU in a private include tree. Keep the firmware's
# single-IMU check and all other settings intact, even if the default changes.
imus = ("USE_BMI088_SPI", "USE_MPU6050_I2C", "USE_ICM42688P_I2C")
config = (src / "config/flight_config.h").read_text(encoding="utf-8")
selection = re.compile(r"^[ \t]*#[ \t]*define[ \t]+(" + "|".join(imus) + r")\b", re.MULTILINE)
active = selection.findall(config)
if len(active) != 1:
    raise ValueError("Expected exactly one active IMU in src/config/flight_config.h")

with tempfile.TemporaryDirectory(dir=work) as include:
    header = Path(include) / "config/flight_config.h"
    header.parent.mkdir()
    for option in imus:
        header.write_text(selection.sub(f"#define {option}", config), encoding="utf-8")
        if option == "USE_BMI088_SPI":
            driver = work / "bmi088-init.exe"
            subprocess.run([compiler, "-std=c++17", "-O2", "-I", include, "-I", here / "stubs/bmi088",
                            "-I", here / "stubs", "-I", src, here / "bmi088_init.cpp",
                            src / "imu/bmi088_fifo.cpp", "-o", driver], check=True)
            subprocess.run([driver], check=True)
        exe = work / f"imu-{'default' if option == active[0] else option}.exe"
        subprocess.run([compiler, "-std=c++17", "-O3", "-ffast-math",
                        "-I", include, "-I", here / "stubs", "-I", src,
                        here / "imu.cpp", src / "imu/filters.cpp", src / "imu/imu_filter.cpp",
                        "-o", exe], check=True)
        subprocess.run([exe], check=True)

rx_sources = ["-DCOFLY_RX_REPLAY", src / "system/frame_rx.cpp", src / "system/uart_rx.cpp",
              *sorted((src / "gps").glob("*.cpp"))]
gps = work / "gps.exe"
subprocess.run([compiler, "-std=c++17", "-O2", "-ffast-math", "-I", here / "stubs", "-I", src,
                here / "gps.cpp", src / "tasks/gps_task.cpp", *rx_sources, "-o", gps], check=True)
subprocess.run([gps], check=True)
uart = work / "uart_rx.exe"
subprocess.run([compiler, "-std=c++17", "-O2", "-I", here / "stubs", "-I", src,
                here / "uart_rx.cpp", *rx_sources, "-o", uart], check=True)
subprocess.run([uart], check=True)

sd_files = work / "sd_files.exe"
subprocess.run([compiler, "-std=c++17", "-O2", "-I", here / "stubs/sd",
                "-I", here / "stubs", "-I", src, here / "sd_files.cpp",
                "-o", sd_files], check=True)
subprocess.run([sd_files], check=True)

calibration = work / "calibration.exe"
subprocess.run([compiler, "-std=c++17", "-O2", "-ffast-math",
                "-I", here / "stubs/panel", "-I", here / "stubs", "-I", src,
                "-I", root / "lib/Adafruit_GFX_Library",
                here / "calibration.cpp", src / "sensors/sensor_calibration.cpp", *sorted((src / "hmi").glob("*.cpp")),
                "-o", calibration], check=True)
subprocess.run([calibration], check=True)

sync = work / "parameter_sync.exe"
subprocess.run([compiler, "-std=c++17", "-O2", "-ffast-math", "-I", here / "stubs/params",
                "-I", here / "stubs", "-I", src, here / "parameter_sync.cpp",
                src / "parameters/parameter_sync.cpp", src / "parameters/parameter_record.cpp",
                src / "parameters/parameter_text.cpp", src / "storage/parameter_sd.cpp",
                src / "config/aircraft_config.cpp", "-o", sync], check=True)
subprocess.run([sync], check=True)

telemetry = work / "telemetry.exe"
subprocess.run([compiler, "-std=c++17", "-O2", "-I", here / "stubs", "-I", src,
                '-DCOFLY_GIT_COMMIT="0123456789abcdef0123456789abcdef01234567"',
                here / "telemetry.cpp", src / "telemetry/telemetry.cpp", *rx_sources,
                src / "sensors/sensor_calibration.cpp",
                src / "storage/parameter_storage.cpp", src / "storage/storage_files.cpp",
                src / "telemetry/ground_station_service.cpp",
                src / "parameters/parameter_record.cpp", src / "parameters/parameter_text.cpp",
                src / "parameters/radio_tuning.cpp", src / "parameters/control_parameters.cpp",
                src / "parameters/parameter_sync.cpp",
                src / "config/aircraft_config.cpp", src / "system/flight_lock.cpp",
                "-o", telemetry], check=True)
check_telemetry(telemetry)

files = [here / "replay.cpp", src / "parameters/parameter_sync.cpp", *rx_sources, src / "config/aircraft_config.cpp",
         src / "radio/radio_comm.cpp", root / "lib/SBUS/SBUS.cpp",
         src / "imu/filters.cpp", src / "parameters/control_parameters.cpp"]
files.extend(sorted((src / "control").rglob("*.cpp")))
files.extend([src / "tasks/links_task.cpp", src / "tasks/control_task.cpp", src / "tasks/airspeed_task.cpp",
              src / "flight_mode_manager/control_modes.cpp"])
for folder in ("airspeed", "mixer", "links"):
    files.extend(sorted((src / folder).glob("*.cpp")))
for count in (map(int, sys.argv[1:]) if sys.argv[1:] else (1, 3, 5, 7)):
    exe = work / f"replay-{count}.exe"
    command = [compiler, "-std=c++17", "-O3", "-ffast-math",
               f"-DCOFLY_AIRCRAFT_COUNT={count}", "-I", here / "stubs",
               "-DARDUINO=10819", "-D__IMXRT1062__", "-I", root / "lib/SBUS",
               "-I", src, *files]
    subprocess.run([*command, here / "can_fd.cpp", "-o", exe], check=True)
    subprocess.run([exe], check=True)
    subprocess.run([exe, "master"], check=True)
    if count > 1:
        for role in ("left", "right"):
            subprocess.run([exe, role], check=True)
