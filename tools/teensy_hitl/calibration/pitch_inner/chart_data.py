"""Export charts from the run index and saved, unfiltered SIL measurements.

    python chart_data.py SIL_comparisons chart_data.json

Each numeric array covers the entire run at a uniform cadence. Sample i is
at duration*i/len(array) seconds. Angular units are deg, deg/s, airspeed m/s
and endpoint margins microseconds. No interpolation or filtering is applied.
The 14 first-stage sessions logged pitch and airspeed at 50 Hz, not 500 Hz.
Optional --early-source and --early-extra extract their 50 Hz pitch samples
from the original SIL datalogs if the extra CSVs are not already in records.
"""
import argparse
import csv
import json
from pathlib import Path
import numpy as np


def matrix(path, names, n):
    with path.open(encoding="utf-8-sig") as source:
        fields = next(csv.reader(source))
        values = np.loadtxt(source, delimiter=",", usecols=[fields.index(s) for s in names])
    assert len(values) == n and np.isfinite(values).all(), path
    return values


def timeline(t, hz):
    np.testing.assert_allclose(t, np.arange(len(t)) / hz, atol=1e-8, rtol=0)


def first_stage(path, row, n, source, extra):
    d = path.parent
    scenario = row["场景"]
    sid = path.stem.split("_")[1]
    index = int(row["方案"].removeprefix("sweep"))
    with (d / "summary.csv").open(encoding="utf-8-sig") as f:
        assert list(csv.DictReader(f))[index]["session"] == sid
    t, pa, pb, pc, pd, ail, ele = matrix(
        path, ["fast", "p_1", "p_2", "p_3", "differential", "aileron", "elevator"], n).T
    p = np.column_stack((pa, pb, pc))
    timeline(t, 500)
    np.testing.assert_allclose(pd, (pb - pc) / 4, atol=1e-10)
    t, ref, phi = matrix(d / "roll_traces.csv", ["t", "target", f"phi_{index+1}"], n // 10).T
    timeline(t, 50)
    air, roll_ref, pitch_ref = matrix(d / f"speed_{sid}.csv",
                                       ["airspeed", "targets.roll", "targets.pitch"], n // 10).T
    np.testing.assert_allclose(np.rad2deg(roll_ref), ref, atol=4e-5, rtol=0)
    fields = ["time_s", "thetaA_deg", "thetaB_deg", "thetaC_deg",
              "qA_deg_s", "qB_deg_s", "qC_deg_s"]
    dest = (extra / scenario if extra else d) / f"extra_{sid}.csv"
    if source:
        session, = (source / scenario).glob(f"sil_*sid{sid}")
        raw = np.stack([matrix(session / board / "datalog.csv",
                               ["current_time", "att[1]", "ang_vel[0]", "ang_vel[1]"], n // 10)
                        for board in "ABC"], axis=1)
        for i in range(3):
            timeline(raw[:, i, 0] * 1e-6, 50)
        # Verify board identities, units and sample alignment with the raw 500 Hz rates.
        np.testing.assert_allclose(np.rad2deg(raw[:, :, 2]), p[::10], atol=4e-5, rtol=0)
        dest.parent.mkdir(exist_ok=True, parents=True)
        np.savetxt(dest, np.c_[t, np.rad2deg(raw[:, :, 1]), np.rad2deg(raw[:, :, 3])],
                   delimiter=",", header=",".join(fields), fmt="%.12g", comments="")
    if dest.exists():
        values = matrix(dest, fields, n // 10)
        timeline(values[:, 0], 50)
        theta, q = values[:, 1:4], values[:, 4:7]
    else:
        theta = q = None
    return phi, ref, theta, np.rad2deg(pitch_ref), air, p, q, ail, ele


def second_stage(path, n):
    t, ref, phi, pitch_ref = matrix(path.with_name("tracking.csv"),
                                     ["t", "ref", "phi", "thetaRef"], n // 10).T
    timeline(t, 50)
    v = matrix(path, ["ti", "theta_1", "theta_2", "theta_3", "p_1", "p_2", "p_3",
                      "q_1", "q_2", "q_3", "air", "opp", "ail", "ele"], n)
    timeline(v[:, 0], 500)
    np.testing.assert_allclose(v[:, 11], (v[:, 5] - v[:, 6]) / 4, atol=1e-10)
    return phi, ref, v[:, 1:4], pitch_ref, v[:, 10], v[:, 4:7], v[:, 7:10], v[:, 12], v[:, 13]


def series(v, digits=4):
    if v is None:
        return None
    if not digits:
        np.testing.assert_array_equal(v, np.rint(v))
        return v.astype(int).tolist()
    rounded = v.round(digits)
    rounded[rounded == 0] = 0
    return rounded.tolist()


def channels(bundle, row, source, extra):
    n = int(row["总拍数"])
    assert n == float(row["时长_s"]) * 500
    path = bundle / row["数据文件"]
    if row["时序"] == "early":
        result = first_stage(path, row, n, source, extra)
    else:
        result = second_stage(path, n)
    phi, ref, theta, pitch_ref, air, p, q, ail, ele = result
    assert int((ail <= 0).sum()) == int(row["副翼触限拍"])
    assert int((ele <= 0).sum()) == int(row["升降舵触限拍"])
    np.testing.assert_allclose([air.min(), air.max()],
                               [float(row["Vmin_m_s"]), float(row["Vmax_m_s"])], atol=.000051, rtol=0)
    np.testing.assert_allclose(np.sqrt(np.mean((phi - ref)**2)),
                               float(row["滚转RMSE_deg"]), atol=.0000051, rtol=0)
    if row["俯仰RMSE_deg"]:
        error = theta[::10][50:] - pitch_ref[50:, None]
        np.testing.assert_allclose(np.sqrt(np.mean(error**2)),
                                   float(row["俯仰RMSE_deg"]), atol=.0000051, rtol=0)
    out = dict(phi=series(phi), ref=series(ref), thetaRef=series(pitch_ref), air=series(air),
               pDiff=series((p[:, 1] - p[:, 2]) / 4), pMax=series(np.abs(p).max(1), 3),
               ail=series(ail, 0), ele=series(ele, 0))
    out["theta"] = series(theta.mean(1)) if theta is not None else None
    out["thetaSpan"] = series(theta[:, 1] - theta[:, 2]) if theta is not None else None
    out["qDiff"] = series((q[:, 1] - q[:, 2]) / 2) if q is not None else None
    out["qMax"] = series(np.abs(q).max(1), 3) if q is not None else None
    elevator_path = path.with_name("elevator.csv")
    de = None
    if elevator_path.is_file():
        de = matrix(elevator_path, ["ti", "de_1", "de_2", "de_3"], n)
        timeline(de[:, 0], 500)
        np.testing.assert_allclose(de[0, 1:], 0, atol=1e-9)
    for i, board in enumerate("ABC"):
        out["theta" + board] = series(theta[:, i]) if theta is not None else None
        out["q" + board] = series(q[:, i], 3) if q is not None else None
        out["p" + board] = series(p[:, i], 3)
        out["de" + board] = series(de[:, i + 1]) if de is not None else None
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bundle", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--early-source", type=Path)
    parser.add_argument("--early-extra", type=Path)
    args = parser.parse_args()
    if args.early_source and not args.early_extra:
        parser.error("Use --early-extra to select a separate output folder for pitch data.")
    with (args.bundle / "tables/conditions.csv").open(encoding="utf-8-sig") as f:
        rows = list(csv.DictReader(f))
    ids = [r["编号"] for r in rows]
    assert len(ids) == len(set(ids)) and set(ids) == {f"{i:02}" for i in range(1, 94)}
    missing = []
    args.output.parent.mkdir(exist_ok=True, parents=True)
    tmp = args.output.with_suffix(args.output.suffix + ".tmp")
    with tmp.open("w", encoding="utf8") as out:
        out.write("{")
        for i, row in enumerate(rows):
            data = channels(args.bundle, row, args.early_source, args.early_extra)
            if data["theta"] is None:
                missing.append(row["编号"])
            out.write(("," if i else "") + json.dumps(row["编号"]) + ":")
            out.write(json.dumps(data, separators=(",", ":"), allow_nan=False))
        out.write("}")
    tmp.replace(args.output)
    print(f"{len(rows)} runs verified. Missing pitch data: {missing}. Output: {args.output.stat().st_size} bytes.")


if __name__ == "__main__":
    main()
