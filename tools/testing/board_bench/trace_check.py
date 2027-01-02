"""P7. Inspect real board activation exports. Does not open a port."""
from bisect import bisect_left, bisect_right
import csv
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import subprocess
from uuid import uuid4

from .record import ROOT, save

PRIORITY = {"Startup": 9, "Tmr Svc": 9, "EVENT": 8, "Links": 8, "IMUSensor": 8,
            "ImuBasedControl": 8, "Mixer": 8, "AirspeedBasedControl": 7, "Radio": 4,
            "Flight Mode Manager": 4, "Logger": 3, "Rotate": 3, "AirspeedSensor": 3,
            "HMI": 2, "Telemetry": 2, "Parameters": 2, "Storage": 1, "IDLE": 0, "YIELD": 0}
PERIOD = {"IMUSensor": 2000, "Logger": 20000, "AirspeedSensor": 5000, "AirspeedBasedControl": 20000}
TASK_NAMES = {"FlightMgr": "Flight Mode Manager", "Parameter": "Parameters",
              "IMU": "IMUSensor", "AirSensor": "AirspeedSensor",
              "Control": "ImuBasedControl", "Airspeed": "AirspeedBasedControl",
              "AirspeedBasedCon": "AirspeedBasedControl"}
TIMES = ("ready_us", "first_in_us", "finish_us", "wait_us", "running_us", "elapsed_us")


@dataclass(slots=True)
class Activation:
    line: int
    ready: float
    first: float
    finish: float
    wait: float
    cpu: float
    elapsed: float
    slices: int
    segment: int


def stats(pairs):
    """Nearest-rank percentiles. Keep first occurrence of a tied maximum."""
    samples = sorted(pairs, key=lambda item: item[0])
    n = len(samples)
    if not n:
        return {"n": 0}
    result = {"n": n}
    for p in (50, 95, 99, 100):
        value, row = samples[math.ceil(p*n/100)-1]
        result["max" if p == 100 else f"p{p}"] = round(value, 3)
    result["worst_csv_line"] = next(a.line for v, a in samples if v == value)
    return result


def summary(rows):
    out = {field: stats((getattr(a, attr), a) for a in rows) for field, attr in
           (("wait_us", "wait"), ("running_us", "cpu"), ("elapsed_us", "elapsed"),
            ("slices", "slices"))}
    out["split"] = sum(a.slices > 1 for a in rows)
    out["resumed_wait_us"] = stats((max(0, a.finish-a.first-a.cpu), a)
                                   for a in rows if a.slices > 1)
    for key, attr in (("ready_interval_us", "ready"), ("start_interval_us", "first")):
        out[key] = stats((getattr(b, attr)-getattr(a, attr), b)
                         for a, b in zip(rows, rows[1:]) if a.segment == b.segment)
    return out


def candidates(tasks, rows, path):
    """Only count a unique downstream READY inside each upstream activation."""
    series = []
    for name in path:
        matching = [rows[k] for k, t in tasks.items() if t["name"] == name]
        if len(matching) != 1 or not matching[0]:
            return {"available": False, "missing_or_multiple": name}
        series.append(matching[0])
    targets = [([a.ready for a in s], s) for s in series[1:]]
    missing = ambiguous = 0
    failures, durations = [], []
    for origin in series[0]:
        a = origin
        for stamps, sequence in targets:
            lo, hi = bisect_left(stamps, a.first), bisect_right(stamps, a.finish)
            if hi-lo != 1:
                missing += hi == lo
                ambiguous += hi-lo > 1
                if len(failures) < 10:
                    failures.append(origin.line)
                break
            a = sequence[lo]
        else:
            durations.append((a.finish-origin.ready, origin))
    return {"available": True, "upstream": len(series[0]), "missing": missing, "multiple": ambiguous,
            "examples_csv_lines": failures, "candidate_elapsed_us": stats(durations)}


def inspect(path, meta, start=0, end=math.inf):
    tasks, rows, segments = {}, {}, {}
    gaps = meta.get("gaps", [])
    # CSV timestamps have three decimal places. Break period pairs at every gap,
    # even for tasks that were blocked throughout a missing interval.
    boundaries = [round(g[1], 3) for g in gaps]
    def register(ident, name, priority):
        name = TASK_NAMES.get(name, name)
        if ident not in tasks:
            tasks[ident] = dict(id=ident, name=name, priority=priority,
                                expected_priority=PRIORITY.get(name), incomplete=0, excluded=0,
                                overlaps_gap=0, complete=0, deleted_us=None, first_in_us=None)
            rows[ident], segments[ident] = [], 0
        t = tasks[ident]
        if (t["name"], t["priority"]) != (name, priority):
            raise ValueError(f"任务 {ident} 的名称或优先级不一致")
        return t

    for task in meta.get("tasks", []):
        t = register(task["id"], task["name"], task["priority"])
        t.update(task, name=t["name"])
        t["capture_running_us"] = t.pop("running_us")
    with path.open(encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f)
        required = {"task_id", "task", "priority_at_creation", "complete", "slices", "end_event", *TIMES}
        if not required.issubset(reader.fieldnames or []):
            raise ValueError("请提供调度查看器导出的激活 CSV")
        for r in reader:
            i = int(r["task_id"])
            t = register(i, r["task"], int(r["priority_at_creation"]))
            if t["first_in_us"] is None and r["first_in_us"]:
                t["first_in_us"] = float(r["first_in_us"])
            if r["end_event"] == "delete" and r["finish_us"]:
                t["deleted_us"] = float(r["finish_us"])
            if r["complete"] == "0":
                segments[i] += 1
                t["incomplete"] += 1
                continue
            values = [float(r[k]) for k in TIMES]
            ready, first, finish, wait, cpu, elapsed = values
            slices = int(r["slices"])
            if (r["complete"] != "1" or r["end_event"] not in ("delete", "block") or slices < 1
                    or not all(math.isfinite(v) and v >= 0 for v in values)
                    or not ready <= first <= finish or cpu > finish-first+.002
                    or abs(first-ready-wait) > .002 or abs(finish-ready-elapsed) > .002):
                raise ValueError(f"激活记录第 {reader.line_num} 行的时间或状态无效")
            if ready < start or finish > end:
                t["excluded"] += 1
                segments[i] += 1
                continue
            j = bisect_right(boundaries, ready)
            if j < len(gaps) and finish > round(gaps[j][0], 3):
                t["overlaps_gap"] += 1
                segments[i] += 1
                continue
            if rows[i] and ready < rows[i][-1].finish:
                raise ValueError(f"同任务激活重叠或无序，CSV 第 {reader.line_num} 行")
            rows[i].append(Activation(reader.line_num, *values, slices, segments[i]+j))
            t["complete"] += 1
    if not tasks or not any(rows.values()):
        raise ValueError("该区间无完整激活")
    for k, task in tasks.items():
        task.update(summary(rows[k]))
        task["nominal_period_us"] = PERIOD.get(task["name"])
    paths = [("IMUSensor", "ImuBasedControl", "Mixer"), ("Radio", "Flight Mode Manager"),
             ("AirspeedSensor", "AirspeedBasedControl")]
    return dict(tasks=list(tasks.values()), incomplete=sum(t["incomplete"] for t in tasks.values()),
                complete=sum(t["complete"] for t in tasks.values()),
                priority_mismatch=[t["name"] for t in tasks.values() if t["expected_priority"] is not None
                                   and t["expected_priority"] != t["priority"]],
                chains={" → ".join(path): candidates(tasks, rows, path) for path in paths})


def analyze_trace(args):
    path = args.file.resolve(strict=True)
    export = path.suffix.lower() == ".bin"
    if not export and path.suffix.lower() != ".csv":
        raise ValueError("仅支持 .bin 或 .csv")
    out = args.out or ROOT/"build/board_bench"/("trace_"+uuid4().hex[:8])
    out.mkdir(parents=True, exist_ok=False)
    meta, source = {}, path
    if export:
        source = out/"activations.csv"
        result = subprocess.run(["node", Path(__file__).with_name("trace_export.js"), path, source,
                                 out/"timeline.html"],
                                capture_output=True, encoding="utf8")
        if result.returncode:
            raise ValueError(result.stderr)
        meta = json.loads(result.stdout)
        save(out/"trace_meta.json", meta)
    report = inspect(source, meta, args.start*1e6, math.inf if args.end is None else args.end*1e6)
    report.update(file=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                  csv=str(source.resolve()), condition=args.condition, start_s=args.start, end_s=args.end,
                  capture={k:v for k,v in meta.items() if k != "tasks"} or None)
    save(out/"trace-check.json", report)
    print(out, args.condition, "完整激活", report["complete"], "全文件不完整", report["incomplete"])
    if meta:
        print("全程交互时间轴", out/"timeline.html")
        print("事件", meta["events"], "丢失", meta["drops"], "缺口", len(meta["gaps"]),
              "完整结束", not meta["partial"])
    else:
        print("CSV 未保存事件总数、创建时刻或缺口标记。跨缺口周期与候选关联需用原始 bin 核实。")
    print("任务 / 优先级 / 样本数 / 首次等待、累计运行、总耗时 (μs) 各 P50 P95 P99 最大值 @CSV行")
    for t in report["tasks"]:
        parts = []
        for field in ("wait_us", "running_us", "elapsed_us"):
            d = t[field]
            parts.append(" ".join(str(d[k]) for k in ("p50", "p95", "p99", "max"))
                         + " @" + str(d["worst_csv_line"]) if d["n"] else "—")
        print(t["name"], t["priority"], t["complete"], " | ".join(parts))
    print("创建优先级不符", report["priority_mismatch"])
    print("候选关系，无通知 ID，不能证明因果", report["chains"])
