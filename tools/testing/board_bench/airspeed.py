"""P6. Keep sessions and boot clocks separate, and never infer validity from speed alone."""
import csv
import json
import math
from .record import save
from .timing import delta, unpack


def ranges(rows, keys):
    result = {}
    for key in keys:
        values = [r[key] for r in rows if key in r]
        if values:
            result[key] = [min(values), max(values)]
    return result


def throttle_window(path, start_ms, end_ms):
    fields = ["airspeed", "targets.throttle", "commands.local.throttle", "ActuatorOutput[3]"]
    rows, lines = [], []
    with path.open(encoding="ascii", newline="") as f:
        reader = csv.DictReader(f)
        fields += [k for k in reader.fieldnames if k.startswith("throttleControlOutput.")]
        for line, row in enumerate(reader, 2):
            stamp = int(row["current_time"])
            if not start_ms * 1000 <= stamp <= end_ms * 1000:
                continue
            if None in row or None in row.values():
                raise ValueError(f"日志第 {line} 行列数异常")
            values = {k: float(row[k]) for k in fields}
            if not all(math.isfinite(v) for v in values.values()):
                raise ValueError(f"日志第 {line} 行非有限值")
            rows.append(values)
            lines.append(line)
    if not rows:
        raise ValueError("指定 CSV 在当前板载时间窗中无记录")
    return dict(file=path.name, lines=[lines[0], lines[-1]], rows=len(rows),
                ranges=ranges(rows, fields),
                stick_over_2pct=sum(r["targets.throttle"] > .02 for r in rows),
                automatic_rows=sum(r["throttleControlOutput.speedControlActive"] == 1 for r in rows),
                direct_equal=sum(r["targets.throttle"] == r["throttleControlOutput.throttleCommand"]
                                 == r["commands.local.throttle"] for r in rows))


def analyze_airspeed(root, session, flight_csv):
    rx = []
    with (root/"events.jsonl").open(encoding="utf8") as f:
        for n, line in enumerate(f, 1):
            e = json.loads(line)
            if e["session"] != session or e["direction"] != "RX" or e.get("error"):
                continue
            if e["kind"] in ("TIMES", "DATA", "AIRSPEED", "DT"):
                rx.append(dict(e, line=n))
    def frames(kind):
        return [e for e in rx if e["kind"] == kind and e.get("match") in ("reply", "stream", None)]

    result = dict(session=session)
    for kind, fields in (
        ("TIMES", ["airspeed_ms","pressure_ms","airspeed_rx_ms","airspeed_zeroed"]),
        ("DATA", ["locked","mode","radio_valid","airspeed"]),
        ("AIRSPEED", ["rx","read_ok","status","reads","failed","airspeed"]),
        ("DT", ["aux.air","air_read","air","stack_words.AirspeedSensor","stack_words.AirspeedBasedControl",
                "imu_missed","missed","fifo_reset","log_drops"])):
        events = frames(kind)
        if not events:
            result[kind] = None
            continue
        first, last = events[0], events[-1]
        records = [unpack(e["data"]) for e in events]
        span = (last["elapsed_ns"] - first["elapsed_ns"]) / 1e9
        summary = dict(count=len(events), lines=[first["line"],last["line"]],
                       seconds=round(span,4), ranges=ranges(records, fields))
        if kind == "DT" and span > 0:
            hz = {}
            for key in ("air_read","air","pub","stabilize","cycles"):
                steps = [delta(a.get(key), b.get(key)) for a,b in zip(records,records[1:])]
                if None not in steps:
                    hz[key] = round(sum(steps)/span,3)
            summary["hz"] = hz
        if kind in ("TIMES","DATA"):
            stamps = [r["ms"] for r in records]
            if any(b < a for a,b in zip(stamps,stamps[1:])):
                raise ValueError("板载时钟回退或回绕，请按启动和回绕点分段")
            summary["ms"] = [stamps[0], stamps[-1]]
        result[kind] = summary
    if not result["DATA"]:
        raise ValueError("没有本会话的飞行数据")
    if flight_csv:
        start, end = result["DATA"]["ms"]
        if end >= 2**32/1000:
            raise ValueError("微秒时钟已回绕，需要单独对齐日志")
        if result["TIMES"]:
            lo, hi = result["TIMES"]["ms"]
            if lo < hi:
                start, end = max(start,lo), min(end,hi)
        result["csv"] = throttle_window(flight_csv, start, end)
    out = root/f"airspeed-{session}.json"
    save(out, result)
    print(out)
    print(json.dumps(result, ensure_ascii=False))
