"""Counter deltas from real bench sessions, split at control and clock boundaries."""
import bisect
import csv
import json
import re
from collections import defaultdict
from pathlib import Path

COUNT = ("gyr", "acc", "pub", "air_read", "air", "sbus_rx", "manual", "stabilize",
         "cycles", "rx.L", "rx.R", "rx.P", "tx.state", "tx.L", "tx.R",
         "intervals_ge_2ms")
ERRORS = ("missed", "imu_missed", "fifo_reset", "execution_gt_1ms", "log_drops",
          "log_write_errors", "sbus_rx_err", "rx_drop.L", "rx_drop.R", "rx_drop.X6", "rx_drop.USB")
MOD = 2**32
# Preserve the original spelling in raw events, normalize old task names in reports.
_STACK_NAMES = {"airSensor": "AirspeedSensor", "imu": "IMUSensor",
                "control": "ImuBasedControl", "speed": "AirspeedBasedControl"}


def unpack(fields):
    result = {}
    for k, value in fields.items():
        group = re.fullmatch(r"(\w+)\(([^()]+)\)", k)
        if group and isinstance(value, list):
            names = group[2].split("/")
            if len(names) == len(value):
                for name, v in zip(names, value):
                    if group[1] == "stack_words":
                        name = _STACK_NAMES.get(name, name)
                    result[group[1] + "." + name] = v
        else:
            result[k] = value
    return result


def delta(a, b):
    if not isinstance(a, int) or not isinstance(b, int) or not (0 <= a < MOD and 0 <= b < MOD):
        return None
    if b >= a or (a > MOD - 2**24 and b < 2**24):
        return (b-a) % MOD
    return None


def segments(events, markers):
    """Compare like clocks. TIMES is prepared before queuing, DATA at sampling."""
    clocks, samples = [], []
    # The transmitter may send a new LINK ahead of an already prepared TIMES.
    # Only the stream clocks are stamped while selecting the actual TX frame.
    stream_clocks = {"HEARTBEAT", "LINK"}
    use_stream = sum(e["kind"] in stream_clocks and e.get("match") == "stream"
                     and not e.get("error") for e in events) >= 2
    clock_kinds = stream_clocks if use_stream else {"TIMES"}
    mode, locked, last_status, last_counters = None, False, None, {}
    previous_ms = previous_time = None
    valid, paused = False, False
    since = 0
    marker = 0
    for e in events:
        t, kind = e["t"], e["kind"]
        if t is None:
            continue
        cut = None
        while marker < len(markers) and markers[marker] <= t:
            marker += 1
            cut = "人工工况变更"
        good = not e.get("error") and e["direction"] == "RX"
        if e["direction"] == "SYS" and kind in ("OVERFLOW", "PASSIVE", "DISCONNECT"):
            cut, valid, paused = kind, False, True
        if kind in ("SD_BEGIN", "SD_CANCEL", "READ"):
            cut = "文件或参数会话"
        if good and kind == "CONFIG" and e.get("match") in ("reply", "stream"):
            d = e["data"]
            valid = (not paused and d.get("config_valid") == 1 and d.get("count") == 3
                     and d.get("aircraft_id") == "ABC".index(e["board"]) + 1)
            if not valid:
                cut = "身份异常"
        if good and kind == "DATA" and e.get("match") in ("reply", "stream"):
            d = e["data"]
            if (mode, locked) != (d["mode"], bool(d["locked"])):
                cut = "模式或锁定变化"
            mode, locked, last_status = d["mode"], bool(d["locked"]), t
        anchor = good and kind in clock_kinds and e.get("match") == (
            "stream" if use_stream else "reply")
        if anchor:
            ms = e["data"]["ms"]
            if previous_ms is not None:
                step = delta(previous_ms, ms)
                if step is None or abs(step/1000 - (t-previous_time)) > .25:
                    cut = "板载时间跳变或复位"
                elif ms < previous_ms:
                    cut = "板载 ms 回绕"
            previous_ms, previous_time = ms, t
        if good and kind == "DT":
            counters = unpack(e["data"])
            for k in COUNT + ERRORS:
                if k in counters and k in last_counters and counters[k] < last_counters[k]:
                    wrap = delta(last_counters[k], counters[k]) is not None
                    cut = ("计数回绕 " if wrap else "计数回退 ") + k
                    break
            if last_status is None or t-last_status > 1 or not valid or not locked:
                cut = "缺少有效状态"
            last_counters = counters
        if cut:
            if samples:
                yield samples, clocks, cut
            samples, clocks, since = [], [], t
        if anchor:
            clocks.append((t, previous_ms))
        if good and kind == "DT" and t-since >= 2 and valid and locked:
            samples.append(dict(e, counts=counters, mode=mode))
    if samples:
        yield samples, clocks, "会话结束"


def clock_at(clocks, t):
    i = bisect.bisect_right(clocks, (t, float("inf")))
    if 0 < i < len(clocks):
        t0, ms0 = clocks[i-1]
        t1, ms1 = clocks[i]
        if t1-t0 <= 2 and ms1 > ms0:
            return (ms0+(ms1-ms0)*(t-t0)/(t1-t0))/1000
    return None


def periods(frames, clocks):
    # Drop unbracketed edges only when a usable board time base is available.
    timed = [(f, clock_at(clocks, f["t"])) for f in frames]
    usable = [(e, s) for e, s in timed if s is not None]
    if len(usable) >= 2 and usable[-1][1] - usable[0][1] >= .95*(frames[-1]["t"]-frames[0]["t"]):
        timing, clock = usable, "板载 ms 插值"
    else:
        timing, clock = [(e, e["t"]) for e in frames], "主机单调时钟"
    stamps = [s for _, s in timing]
    a, b = timing[0][0], timing[-1][0]
    if stamps[-1] <= stamps[0]:
        return
    yield "全段", clock, a, b, stamps[-1]-stamps[0]
    next_start = stamps[0]
    for i, t in enumerate(stamps):
        if t < next_start:
            continue
        end = bisect.bisect_left(stamps, t+10, lo=i+1)
        if end >= len(stamps):
            break
        if stamps[end] - t <= 10.5:
            yield "滑窗", clock, timing[i][0], timing[end][0], stamps[end]-t
        next_start += 1


def targets(board, mode, air_present=True):
    expected = dict(gyr=2000, acc=1600, pub=500, air_read=200 if air_present else 0,
                    air=50 if air_present and board == "A" else 0)
    if mode == "MANUAL":
        expected.update(manual=500, stabilize=0, cycles=500)
    if mode == "STABILIZE":
        expected.update(stabilize=500, manual=0, cycles=500)
    if board in ("B", "C"):
        expected["tx.state"] = 500
    return expected


def measure(first, last, duration, tolerance):
    a, b = first["counts"], last["counts"]
    expected = targets(first["board"], first["mode"], a.get("aux.air", 1))
    values = {}
    issues, missing = [], []
    for k in COUNT + ERRORS:
        change = delta(a.get(k), b.get(k))
        if change is None:
            missing.append(k)
            continue
        values[k] = change if k in ERRORS or k == "intervals_ge_2ms" else round(change/duration, 3)
        if k in ERRORS and change:
            issues.append(k)
        if k in expected and abs(values[k]-expected[k]) > expected[k]*tolerance:
            issues.append(k)
    return values, issues, missing


def details(frames):
    highs, lows, warnings = {}, {}, []
    for e in frames:
        for k, v in e["counts"].items():
            if not isinstance(v, (float, int)):
                continue
            if k.startswith("stack_words."):
                lows[k[12:]] = min(lows.get(k[12:], v), v)
            if k.startswith("max_"):
                highs[k] = max(highs.get(k, v), v)
    for a, b in zip(frames, frames[1:]):
        for k in ERRORS:
            if delta(a["counts"].get(k), b["counts"].get(k)):
                warnings.append((k, a, b))
    return highs, lows, warnings


def analyze(directory, tolerance=.05):
    root = Path(directory)
    events = defaultdict(list)
    marks = []
    with (root / "markers.csv").open(encoding="utf-8-sig") as f:
        for mark in csv.DictReader(f):
            if mark["type"] == "observed":
                marks.append(int(mark["elapsed_ns"])/1e9)
    with (root / "events.jsonl").open(encoding="utf8") as f:
        for line, raw in enumerate(f, 1):
            e = json.loads(raw)
            if e.get("session") and e.get("elapsed_ns") is not None:
                events[e["session"]].append(dict(e, n=line, t=e["elapsed_ns"]/1e9))
    summary = ["# P1 实板时序", "",
               "每次切换模式、锁定、现场工况和 SD 会话后剔除 2 秒。按前后累计计数差计算。"
               "时长优先在邻近板载时钟帧之间插值估算，同时保留主机跨度。全段至少 60 秒。"
               f"滑窗约 10 秒，每秒取一次。标称频率初筛容差 ±{100*tolerance:g}%。",
               "", "频率单位为 Hz。异常计数和 intervals_ge_2ms 保留增量。栈余量单位为 32 位字。"
               "历史峰值和栈最小值包含本次启动的早期记录。", ""]
    rows = []
    for session, observations in events.items():
        summary += ["## " + session, ""]
        initial = next((e for e in observations if e["kind"] == "DT"), None)
        if initial is None:
            summary.append("证据不足，未收到 dt 诊断。")
            continue
        first_counts = unpack(initial["data"])
        earlier = {k: first_counts[k] for k in ERRORS if first_counts.get(k)}
        if earlier:
            summary += [f"首条诊断（events.jsonl 第 {initial['n']} 行）已有累计错误 {earlier}。"
                        "发生时刻未知，单列记录，后续窗口只判断增量。", ""]
        for j, (frames, anchors, reason) in enumerate(segments(observations, marks), 1):
            high, low, anomalies = details(frames)
            slices = list(periods(frames, anchors))
            if not slices:
                summary.append("片段过短，未测。")
                continue
            absent = {"baro"} if any(e["kind"] == "CAPS" and e.get("match") == "reply"
                                     and isinstance(e.get("data"), dict)
                                     and e["data"].get("barometer") == "DISABLED"
                                     for e in observations) else set()
            if frames[0]["board"] != "A":
                absent.update(("radio", "flightModeManager"))
            for key, task in (("aux.air", "AirspeedSensor"), ("aux.rotate", "rotate")):
                if frames[0]["counts"].get(key) == 0:
                    absent.add(task)
            inactive = [key for key in low if key in absent and low[key] == 0]
            active = {k: v for k, v in low.items() if k not in inactive}
            zero = [k for k, v in active.items() if v == 0]
            gaps = [(b["t"]-a["t"], a["n"], b["n"]) for a, b in zip(frames, frames[1:])]
            gap = max(gaps)[0]
            skipped = [(a, b) for length, a, b in gaps if length > .15]
            base = len(rows)
            for window, clock, first, last, dt in slices:
                metrics, bad, missing = measure(first, last, dt, tolerance)
                if zero:
                    bad.extend("stack."+k for k in zero)
                status = "失败" if bad else "证据不足" if (dt < 10 or
                         (window == "全段" and (dt < 60 or gap > 1 or not active))
                         or missing) else "通过"
                rows.append(dict(session=session, segment=j, mode=first["mode"], window=window,
                                 clock=clock, seconds=round(dt, 5),
                                 host_seconds=round(last["t"]-first["t"], 5),
                                 first_line=first["n"], last_line=last["n"], raw=first["raw"],
                                 offset=first["offset"], end=last["offset"]+last["length"],
                                 result=status, flags=" ".join(bad), missing=" ".join(missing),
                                 **metrics))
            full = rows[base]
            failed = [r for r in rows[base+1:] if r["result"] != "通过"]
            verdict = full["result"]
            if failed and verdict == "通过":
                verdict = "失败" if any(r["flags"] for r in failed) else "证据不足"
            summary.extend([f"### 第 {j} 段 · {full['mode']} · {verdict}", "",
                f"时长 {full['seconds']:.3f} 秒（{full['clock']}），主机跨度 {full['host_seconds']:.3f} 秒。"
                f"见 events.jsonl 第 {full['first_line']}～{full['last_line']} 行，"
                f"{full['raw']} 字节区间 [{full['offset']}, {full['end']})。结束原因是{reason}。",
                f"最长诊断间隔 {gap:.3f} 秒。共 {len(slices)-1} 个滑窗，需检查 {len(failed)} 个。",
                f"超过 150 ms 的诊断间隔共 {len(skipped)} 处。"
                + (f"首处见第 {skipped[0][0]}、{skipped[0][1]} 行。" if skipped else ""),
                "", "| 指标 | 全段 | 预期 |", "|---|---:|---:|"])
            expected = targets(frames[0]["board"], full["mode"],
                               frames[0]["counts"].get("aux.air", 1))
            for key in COUNT + ERRORS:
                goal = 0 if key in ERRORS else expected.get(key, "仅记录")
                summary.append(f"| {key} | {full.get(key, '未测')} | {goal} |")
            summary.extend(["", "历史峰值 " + str(high), "", "最小剩余栈 " + str(active),
                            "", "未创建任务 " + str(inactive), ""])
            if anomalies:
                k, a, b = anomalies[0]
                summary += [f"首次异常计数增长 {k}，第 {a['n']}、{b['n']} 行。", "",
                            "~~~text", a["text"], b["text"], "~~~"]
            if failed:
                r = failed[0]
                summary += [f"首个待查滑窗为第 {r['first_line']}～{r['last_line']} 行，"
                            f"涉及 {r['flags']} {r['missing']}。"]
            print(session, j, verdict, full["seconds"], "s",
                  {k: full.get(k) for k in ("gyr", "acc", "pub", "air_read", "air",
                                           "manual", "stabilize", "cycles", "tx.state")},
                  "flags", full["flags"], "missing", full["missing"], "windows", len(failed))
    if not rows:
        summary.append("没有可用的稳定窗口，时序指标未测。")
    fields = list(dict.fromkeys(k for row in rows for k in row))
    # Do not overwrite previous evaluations when rerunning with different tolerances.
    stem = "timing"
    i = 1
    while any((root / (stem+ext)).exists() for ext in (".csv", ".md")):
        i += 1
        stem = f"timing-{i}"
    with (root / (stem+".csv")).open("x", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields or ["result"])
        w.writeheader()
        w.writerows(rows)
    with (root / (stem+".md")).open("x", encoding="utf8") as f:
        f.write("\n".join(summary)+"\n")
    print(root.name + "/" + stem + ".md")
