"""Build an isolated copy of the existing flexible model for offline analysis."""
import concurrent.futures
import os
from pathlib import Path
import subprocess
import sys
from flight_logs import ROOT, OUT

plant = ROOT / "plants/flexible"
compiler = Path(sys.argv[1] if len(sys.argv)>1 else
                r'C:\ProgramData\MATLAB\SupportPackages\R2025b\3P.instrset\mingw_w64.instrset\bin\g++.exe')
OUT.mkdir(parents=True, exist_ok=True)
env = os.environ.copy()
env["PATH"] = str(compiler.parent) + os.pathsep + env["PATH"]
source = [p for p in plant.glob("*/*.cpp") if p.parent.name not in ("mex","simulink")]
source.append(Path(__file__).with_name("plant_probe.cpp").resolve())
def compile_one(s):
    target = OUT / (s.stem + ".o")
    if target.exists() and target.stat().st_mtime > max(s.stat().st_mtime, *[p.stat().st_mtime for p in plant.rglob("*.h")]):
        return target
    subprocess.run([compiler,"-O2","-std=c++17","-DNDEBUG","-DEIGEN_DONT_PARALLELIZE",
                    "-I"+str(plant), "-I"+str(ROOT/"plants/multibody/cpp/third_party/eigen3"),
                    "-c",s,"-o",target],env=env,check=True)
    return target
with concurrent.futures.ThreadPoolExecutor(max_workers=5) as pool:
    objs=list(pool.map(compile_one,source))
subprocess.run([compiler,"-shared","-static",*objs,"-o",OUT/"probe.dll"],env=env,check=True)
