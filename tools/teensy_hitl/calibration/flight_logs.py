"""Read-only import of the two Bailuyuan campaigns. No source CSV edits."""
from pathlib import Path
import argparse
import hashlib
import json
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "runs" / "bailuyuan_fit"
FLIGHTS = {
    "F12": ("20261112张子扬白鹿原第一次飞行试验", "刚性连接柔性机翼"),
    "F20": ("20261120张子扬白鹿原", "柔性1"),
}


def extract(root):
    OUT.mkdir(parents=True, exist_ok=True)
    manifest = {}
    for name, folder in FLIGHTS.items():
        for board in "ABC":
            path = root.joinpath(*folder, board)
            csv, = [p for p in path.glob("*.csv") if p.stem.lower() != "theta"]
            cfg = path / "params.cfg"
            key = name + board
            with csv.open(encoding="utf-8-sig") as f:
                fields = f.readline().strip().split(",")
                raw = np.fromstring(f.read().replace("\n", ",").strip().strip(","), sep=",")
            a = raw.reshape(-1, len(fields))
            assert len(fields) == len(set(fields))
            values = {k: a[:, i] for i, k in enumerate(fields)}
            params = {k.split(":")[0]: float(v) for k, v in
                      (s.split("=",1) for s in cfg.read_text(encoding="utf-8-sig").splitlines() if ":" in s)}
            np.savez(OUT / (key+".npz"), **values)
            manifest[key] = dict(csv=str(csv.relative_to(root)), rows=len(a), params=params,
                                 sha256=hashlib.sha256(csv.read_bytes()).hexdigest(),
                                 cfg_sha256=hashlib.sha256(cfg.read_bytes()).hexdigest())
            print(key, len(a), len(fields), flush=True)
    (OUT/"inputs.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")


def read(key):
    with np.load(OUT/(key+".npz")) as f:
        a = {k: f[k] for k in f.files}
    a["time"] = a["current_time"] * 1e-6
    return a, json.loads((OUT/"inputs.json").read_text(encoding="utf-8"))[key]["params"]


# Positive surface deflection is down. Degrees of travel from the flexible
# airframe calibration, with aileron spans as in the three-board SIL.
def decode(log, params, ch):
    low = params[f"pwm_servo{ch}_min_us"]
    mid = params[f"pwm_channel{ch}_trim"]
    high = params[f"pwm_servo{ch}_max_us"]
    sign = params[f"pwm_channel{ch}_rev"]
    assert low < mid < high and sign in (-1,1) and params[f"pwm_channel{ch}_mode"] == 0
    us = log[f"ActuatorOutput[{ch-1}]"]
    assert np.all((us>=low)&(us<=high))
    u = sign*(us-mid)/np.where(us>=mid,high-mid,mid-low)
    up,down = (15,20) if ch==3 else (12,24)
    return np.deg2rad(np.where(u>=0,down,up)*u)


# Bounds avoid handling, take-off and landing. No pressure channel on B/C.
BOUNDS = {"F12": (170,214), "F20": (486,705)}
def grid(name,step=.022,offsets=(0,0,0)):
    t = np.arange(*BOUNDS[name],step)
    x = {}
    raws=[]
    for i,board in enumerate("ABC"):
        a,p=read(name+board)
        ts=a["time"]-offsets[i]
        assert np.all(np.diff(ts)>0)
        raw = {k: a[k] for k in ("att[1]","ang_vel[0]","ang_vel[1]","ang_vel[2]","acc[2]","targets.pitch","currentFlightMode","airspeed")}
        for j,ch in enumerate((1,3,2)):
            raw["ler"[j]]=decode(a,p,ch)
        raw["throttle"]=(a["ActuatorOutput[3]"]-1000)/1000
        raw["gap"]=np.r_[0,np.diff(ts)]
        raws.append({k:np.interp(t,ts,v) for k,v in raw.items()})
    for k in raws[0]:
        x[k]=np.stack([v[k] for v in raws],axis=1)
    x["time"]=t
    return x


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("root", type=Path)
    extract(ap.parse_args().root)
