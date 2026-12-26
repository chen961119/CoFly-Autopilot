"""P3. Use only host-stamped serial records, never align different uptime clocks."""
import csv
import json
import math
import re
from collections import defaultdict
from pathlib import Path
from statistics import median

from .timing import delta, segments, periods

SIDES = {"B": ("L", "left", "ab"), "C": ("R", "right", "ac")}
KEYS = ("pub", "stabilize", "manual", "cycles", "roll", "rx.L", "rx.R",
        "rx.P", "tx.state", "tx.L", "tx.R", "rx_drop.L", "rx_drop.R",
        "missed", "imu_missed", "fifo_reset", "log_drops", "log_write_errors")


def read_sessions(root, start=0, end=None):
    groups = defaultdict(list)
    with (root / "events.jsonl").open(encoding="utf8") as src:
        for n, line in enumerate(src, 1):
            e = json.loads(line)
            if e.get("elapsed_ns") is None:
                raise ValueError("P3 需要带主机时刻的实板串口记录")
            t = e["elapsed_ns"] / 1e9
            if t < start or end is not None and t > end:
                continue
            if e.get("session") and e["board"] in ("A", "B", "C"):
                groups[e["session"]].append(dict(e, n=n, t=t))
    return groups


def received(events, kind):
    return [e for e in events if e["direction"] == "RX" and e["kind"] == kind
            and not e.get("error") and e.get("match") in ("reply", "stream")]


def window(first, last):
    return (f"{first['t']:.3f}–{last['t']:.3f} s · "
            f"L{first['n']}–{last['n']}")


def rate(first, last, key):
    n = delta(first["counts"].get(key), last["counts"].get(key))
    span = last["t"] - first["t"]
    return round(n / span, 3) if n is not None and span > 0 else None


def number(value):
    return "未测" if value is None else str(value)


def command_rate(events, summary):
    # The unmodified wing firmware can report the actual receive generation
    # in human-readable debug lines. Count increments, not printed lines.
    frames = []
    for e in events:
        if e["kind"] != "TEXT" or e["direction"] != "RX":
            continue
        m = re.fullmatch(r"=== 帧#([0-9]+) ===", e["data"])
        if m:
            frames.append((e, int(m[1])))
    if len(frames) < 2 or any(e["kind"] in ("PASSIVE", "OVERFLOW") for e in events):
        return
    (first, a), (last, b) = frames[0], frames[-1]
    if last["t"]-first["t"] < 10 or any(
            not delta(u[1], v[1]) for u, v in zip(frames, frames[1:])):
        return
    change = delta(a, b)
    if change is not None:
        summary.append(f"- 上级指令接收序号 {a} → {b}，按主机跨度估计 "
                       f"{change/(last['t']-first['t']):.3f} Hz。{window(first, last)}。"
                       "这是调试标题中的累计接收计数，不能证明独立的本机控制频率。")


def hz_ok(value, target):
    return value is not None and abs(value-target) <= max(1, target)*.05


def timeline(events, log):
    # These are observations on the host. A stalled device time bounds a hiatus,
    # while a new timestamp only proves reception had resumed by that poll.
    ts = received(events, "TIMES")
    cfg = received(events, "CONFIG")
    for e in events:
        if e["direction"] == "SYS" or e.get("error"):
            log(e, e["kind"], e.get("reason") or e.get("error") or "")
    board = events[0]["board"]
    for kind, key in (("DATA", "mode"), ("DATA", "locked"), ("CONFIG", "left_valid"),
                      ("CONFIG", "right_valid")):
        last = None
        for e in received(events, kind):
            value = e["data"].get(key)
            if last != value:
                log(e, key, value)
                last = value
    for key in (("left_ms", "right_ms") if board == "A" else ("parent_ms",)):
        for prev, cur in zip(ts, ts[1:]):
            x, y = prev["data"], cur["data"]
            if delta(x["ms"], y["ms"]) is None:
                log(cur, "板载时钟回退", y["ms"])
            elif x[key] and x[key] == y[key]:
                log(cur, key + " 未推进", y[key])
            elif y[key] and (not x[key] or (x["ms"]-x[key]) % 2**32 > 100):
                log(cur, key + " 更新", f"{prev['t']:.3f}–{cur['t']:.3f} s")
    return ts, cfg


def time_checks(ts, cfg, board, topology, restart, summary):
    for peer, (_, side, angle) in SIDES.items():
        if board != "A" and peer != board:
            continue
        key = side + "_ms" if board == "A" else "parent_ms"
        expected = peer in topology
        values = [e["data"][key] for e in ts]
        valid = [e["data"][side+"_valid"] for e in cfg] if board == "A" else []
        if len(values) < 2:
            summary.append(f"- {key} 证据不足，缺少连续 TIMES。")
            continue
        advancing = sum((delta(x, y) or 0) > 0 for x, y in zip(values, values[1:]))
        ages = [(e["data"]["ms"]-v) % 2**32 for e, v in zip(ts, values) if v]
        text = (f"{values[0]} → {values[-1]} ms，推进 {advancing}/{len(values)-1} 次，"
                f"最大观测龄期 {max(ages) if ages else '—'} ms")
        if board == "A" and cfg:
            text += f"，{side}_valid 有效 {int(sum(valid))}/{len(valid)}"
        ok = (advancing == len(values)-1 and all(valid)) if expected else (
            not any(values) and not any(valid))
        result = "通过" if ok else "失败"
        if restart or ts[-1]["t"]-ts[0]["t"] < 10 or (board == "A" and not cfg):
            result = "分段核对" if restart else "证据不足"
        goal = "持续更新" if expected else "无接收"
        summary.append(f"- {key} 预期{goal}，{result}。{text}。{window(ts[0], ts[-1])}")
        if board != "A" or not expected:
            continue
        samples = [x for x in cfg if x["data"][side+"_valid"] and angle in x["data"]]
        if not samples:
            if any(valid):
                summary.append(f"- {angle} 未测，收到的构型帧未提供相对滚转角。")
            continue
        start = median(x["data"][angle] for x in samples[:5])
        peak = max(samples, key=lambda e: abs(e["data"][angle]-start))
        other = "ac" if angle == "ab" else "ab"
        info = (f"，同时 {other} 为 {peak['data'][other]:.2f}°"
                if topology == "ABC" and other in peak["data"] else "")
        summary.append(f"- {angle} 前五次中位数 {start:.2f}°，最大偏离时为 "
                       f"{peak['data'][angle]:.2f}°{info}，尾值 {samples[-1]['data'][angle]:.2f}°"
                       f"。峰值在 {peak['t']:.3f} s，L{peak['n']}。动作归属须对照操作记录。")


def record_motion(cfg, side, angle, log):
    # Mark departures from the initial attitude. These are measurements, not
    # assumed operator times or acceptance thresholds for directional response.
    valid = [e for e in cfg if e["data"][side+"_valid"] and angle in e["data"]]
    if len(valid) < 5:
        return
    baseline = median(e["data"][angle] for e in valid[:5])
    active = False
    for e in valid:
        value = e["data"][angle]
        moving = abs(value-baseline) > (3 if active else 8)
        if moving != active:
            log(e, angle + (" 离开初值" if moving else " 接近初值"), value)
        active = moving


def interruptions(ts, cfg, board, restart, summary, log):
    if board == restart or restart != "A" and board != "A":
        return
    key = "parent_ms" if restart == "A" else SIDES[restart][1]+"_ms"
    count = 0
    # Require both a previously advancing source and an unchanged last-valid
    # stamp. A gap in PC polling alone cannot establish a link interruption.
    for i, e in enumerate(ts[1:-1], 1):
        value = e["data"][key]
        if not value or ts[i-1]["data"][key] == value or ts[i+1]["data"][key] != value:
            continue
        j = i+1
        while j+1 < len(ts) and ts[j+1]["data"][key] == value:
            j += 1
        stop = ts[j]
        if delta(e["data"]["ms"], stop["data"]["ms"]) is None:
            continue
        count += 1
        detail = "未观察到恢复"
        if j+1 < len(ts) and delta(value, ts[j+1]["data"][key]):
            next_rx = ts[j+1]
            detail = f"首次观察到再次更新的区间为 {window(stop, next_rx)}"
            log(next_rx, key+" 恢复区间", detail)
        if board == "A":
            side = SIDES[restart][1]
            stale = [c for c in cfg if e["t"] <= c["t"] <= stop["t"]
                     and not c["data"][side+"_valid"]]
            detail += f"，期间有效标志为 0 的 CONFIG 共 {len(stale)} 次"
        summary.append(f"- {key} 停在 {value} ms，{window(e, stop)}。{detail}。")
    if not count:
        summary.append(f"- {key} 未观察到连续相同的非零时间戳，停顿时长和恢复证据不足。")


def restart_window(frames, ts, board, restart, summary):
    """Use diagnostics from the uninterrupted observer only."""
    if board == restart or (board != "A" and restart != "A"):
        return
    key = "parent_ms" if restart == "A" else SIDES[restart][1]+"_ms"
    other = "rx.R" if restart == "B" else "rx.L"
    target = "rx.P" if restart == "A" else "rx."+SIDES[restart][0]
    samples = [e for e in ts if frames[0]["t"] <= e["t"] <= frames[-1]["t"]]
    for i, e in enumerate(samples[:-1]):
        value = e["data"][key]
        if not value or (i and samples[i-1]["data"][key] == value):
            continue
        j = i
        while j+1 < len(samples) and samples[j+1]["data"][key] == value:
            j += 1
        if j == i or j+1 == len(samples):
            continue
        first = samples[i]
        last = samples[j]
        new = samples[j+1]
        if not delta(value, new["data"][key]):
            continue
        low = delta(value, last["data"]["ms"])
        high = delta(value, new["data"][key])
        if low is None or low > high:
            continue
        summary.append(f"- 观察板本机时钟上，末次接收到恢复的间隔为 {low}～{high} ms。"
                       "上限取恢复后首个查询所见的最新包，不等同于精确重启耗时。")
        for label, values in (
            ("中断前", [x for x in frames if x["t"] < first["t"]]),
            ("时间戳保持期间", [x for x in frames if first["t"] <= x["t"] <= last["t"]]),
            ("恢复后", [x for x in frames if x["t"] > new["t"]]),
        ):
            if len(values) < 2:
                summary.append(f"- {label}完整诊断不足。")
                continue
            a, b = values[0], values[-1]
            keys = (target, other, "roll", "stabilize", "pub") if board == "A" else (
                target, "pub", "cycles", "tx.state")
            counts = "，".join(f"{k} +{number(delta(a['counts'].get(k), b['counts'].get(k)))}"
                               for k in keys)
            summary.append(f"- {label} {b['t']-a['t']:.3f} s，{counts}。{window(a, b)}")


def count_window(topology, first, last, dt, restart):
    board, mode = first["board"], first["mode"]
    diffs = {k: delta(first["counts"].get(k), last["counts"].get(k)) for k in KEYS}
    hz = {k: round(v/dt, 3) if v is not None else None for k, v in diffs.items()}
    expected = {"pub": 500}
    if mode == "STABILIZE":
        expected.update(stabilize=500, cycles=500)
    if board == "A":
        for peer, (letter, _, _) in SIDES.items():
            expected["rx."+letter] = 500 if peer in topology else 0
            if hz["cycles"] is not None:
                expected["tx."+letter] = hz["cycles"]
        if mode == "STABILIZE":
            expected["roll"] = 500 if topology == "ABC" else 0
    else:
        expected["tx.state"] = 500
        expected["cycles"] = 500
        if mode == "STABILIZE":
            expected["rx.P"] = 500
    missing = [k for k in KEYS if diffs[k] is None]
    bad = [k for k, v in expected.items() if hz[k] is not None and not hz_ok(hz[k], v)]
    errors = [k for k in KEYS if k.startswith("rx_drop") or k in
              ("missed", "imu_missed", "fifo_reset", "log_drops", "log_write_errors")]
    bad.extend(k for k in errors if diffs[k])
    # A silent branch after it previously participated is not a one-wing boot.
    if board == "A" and topology != "ABC":
        unused = "rx.R" if topology == "AB" else "rx.L"
        if first["counts"].get(unused) != 0:
            missing.append("另一侧本次启动已有接收或缺少累计值")
    if restart:
        status = "分段核对"
    elif dt < 10 or missing:
        status = "证据不足"
    else:
        status = "失败" if bad else "通过"
    return dict(result=status, flags=" ".join(bad), missing=" ".join(missing),
                **{k: diffs[k] if k in errors else hz[k] for k in KEYS})


def compare(streams, topology, summary):
    for peer, (letter, _, _) in SIDES.items():
        if peer not in topology:
            continue
        summary.extend(["", f"## A 与 {peer}", "",
                        "| 方向 | 同时观测窗 | 发送 Hz | 接收 Hz | 两端证据 |",
                        "|---|---|---|---|---|"])
        for src, dst, sent, rx in ((peer, "A", "tx.state", "rx."+letter),
                                   ("A", peer, "tx."+letter, "rx.P")):
            count = 0
            for a in streams[src]:
                for b in streams[dst]:
                    left = max(a[0]["t"], b[0]["t"])
                    right = min(a[-1]["t"], b[-1]["t"])
                    if right-left < 10:
                        continue
                    txs, rxs = ([e for e in s if left <= e["t"] <= right] for s in (a, b))
                    if min(len(txs), len(rxs)) < 2:
                        continue
                    v, w = rate(txs[0], txs[-1], sent), rate(rxs[0], rxs[-1], rx)
                    summary.append(f"| {src} → {dst} | {left:.3f}–{right:.3f} s | "
                                   f"{number(v)} | {number(w)} | L{txs[0]['n']}–{txs[-1]['n']} / "
                                   f"L{rxs[0]['n']}–{rxs[-1]['n']} |")
                    count += 1
            if not count:
                def observed(board, key):
                    if not streams[board]:
                        return "未测"
                    seq = max(streams[board], key=lambda s: s[-1]["t"]-s[0]["t"])
                    return f"{number(rate(seq[0], seq[-1], key))} (L{seq[0]['n']}–{seq[-1]['n']})"
                summary.append(f"| {src} → {dst} | 未覆盖 | {observed(src, sent)} | "
                               f"{observed(dst, rx)} | 双端对照证据不足 |")


def write_table(path, rows):
    with path.open("x", encoding="utf-8-sig", newline="") as f:
        keys = list(dict.fromkeys(k for row in rows for k in row))
        writer = csv.DictWriter(f, fieldnames=keys or ["result"])
        writer.writeheader()
        writer.writerows(rows)


def flight_log(path):
    """Analyze the A board's SD rows on their own clock, including pre-USB data."""
    first = {}
    peaks = {}
    pwm = defaultdict(set)
    count = invalid = 0
    clipped = False
    with path.open(encoding="utf-8-sig", newline="") as f:
        columns = next(csv.reader(f))
        for line, text in enumerate(f, 2):
            if not text.endswith("\n"):
                clipped = True
                break
            values = next(csv.reader([text]))
            if len(columns) != len(values):
                invalid += 1
                continue
            row = dict(zip(columns, map(float, values)))
            if not all(map(math.isfinite, row.values())):
                invalid += 1
                continue
            count += 1
            stamp = row["current_time"]/1e6
            for i, peer in enumerate("BC"):
                angle = row[f"wingAttitude[{i}][0]"]
                if angle:
                    first.setdefault(peer, (line, stamp, math.degrees(angle)))
                    diff = math.degrees(angle - row["att[0]"])
                    if peer not in peaks or abs(diff) > abs(peaks[peer][2]):
                        peaks[peer] = line, stamp, diff
            eq = row["equivalentRollControlOutput.equivalentRollAngle"]
            if eq:
                first.setdefault("等效滚转", (line, stamp, math.degrees(eq)))
            for k in columns:
                if k.startswith("ActuatorOutput["):
                    pwm[k].add(row[k])
    result = ["", "## A 板原始日志", "",
              f"{path.name}，完整且有限的记录 {count} 条，异常记录 {invalid} 条。"
              + ("忽略末尾未收齐的行。" if clipped else ""),
              "下列时间来自原始 CSV 的 current_time，独立于 USB 窗口。"
              "仅报告首个非零值，不能把姿态值为零等同于未收到帧。", ""]
    for key, (line, t, v) in first.items():
        result.append(f"- {key} 首个非零滚转角 {v:+.3f}°，{t:.6f} s，第 {line} 行。")
    for key, (line, t, v) in peaks.items():
        result.append(f"- A 与 {key} 的相对角绝对值最大时为 {v:+.3f}°，{t:.6f} s，第 {line} 行。")
    if pwm:
        result.append("- 日志输出范围（μs）为 " + "，".join(
            f"{k} {min(v):g}～{max(v):g}" for k, v in pwm.items()) + "。未测引脚波形。")
    return result


def analyze_links(directory, topology=None, restart=None, start_s=0, end_s=None, flight_csv=None):
    root = Path(directory)
    settings = json.loads((root/"manifest.json").read_text(encoding="utf8"))["settings"]
    topology = topology or settings.get("links")
    restart = restart or settings.get("restart")
    if topology not in ("AB", "AC", "ABC") or restart and restart not in topology:
        raise ValueError("需要指定实测接线 AB、AC 或 ABC 及有效目标板")
    summary = [f"# P3 机间通讯 · {topology}", "", settings.get("condition", ""),
               "", "时间从主机采集开始计算。L 对应 events.jsonl 行号。稳定计数剔除前 2 秒，"
               "频率初筛容差 ±5%。检验增稳、IMU 和各有效方向约 500 Hz，"
               "A 下行跟随混控，编队滚转在单侧启动时为 0，双侧增稳时约 500 Hz。"
               "30 秒拓扑、300 秒增稳以及动作和复位需另核实际覆盖。"]
    if start_s or end_s is not None:
        summary += ["", f"选取范围 {start_s} s 至 {str(end_s)+' s' if end_s else '结束'}。"]
    streams = defaultdict(list)
    logrows, metrics = [], []

    def log(e, event, value):
        logrows.append(dict(seconds=round(e["t"], 6), session=e["session"], event=event,
                            value=value, line=e["n"]))

    with (root/"markers.csv").open(encoding="utf-8-sig") as f:
        for row in csv.DictReader(f):
            logrows.append(dict(seconds=int(row["elapsed_ns"])/1e9, session="host",
                                event=row["type"], value=row["note"], line=""))
    for session, events in read_sessions(root, start_s, end_s).items():
        board = events[0]["board"]
        summary.extend(["", "## " + session, ""])
        ts, cfg = timeline(events, log)
        data = received(events, "DATA")
        identity = (board in topology and cfg and all(e["data"]["aircraft_id"] ==
                    "ABC".index(board)+1 and e["data"]["count"] == 3 and
                    e["data"]["master"] == int(board == "A") and
                    e["data"]["config_valid"] == 1 for e in cfg))
        if not identity or not data or any(e["data"]["locked"] != 1 for e in data):
            summary.append("身份、锁定或有效状态未确认，整段不判通过。")
            continue
        time_checks(ts, cfg, board, topology, restart, summary)
        if board != "A":
            command_rate(events, summary)
        if board == "A":
            for peer, (_, side, angle) in SIDES.items():
                if peer in topology:
                    record_motion(cfg, side, angle, log)
        if restart:
            interruptions(ts, cfg, board, restart, summary, log)
        if any(e["kind"] in ("PASSIVE", "OVERFLOW", "DISCONNECT") for e in events):
            summary.append("- 存在采集异常或断开，见时间线。以下仅分析可用分段。")
        for i, (frames, clocks, reason) in enumerate(segments(events, []), 1):
            if len(frames) < 2:
                continue
            streams[board].append(frames)
            if restart:
                restart_window(frames, ts, board, restart, summary)
            start = len(metrics)
            for typ, source, a, b, duration in periods(frames, clocks):
                metrics.append(dict(session=session, segment=i, mode=a["mode"], window=typ,
                                    start_s=round(a["t"], 5), end_s=round(b["t"], 5),
                                    seconds=round(duration, 5), clock=source,
                                    first_line=a["n"], last_line=b["n"],
                                    **count_window(topology, a, b, duration, restart)))
            if len(metrics) == start:
                continue
            m = metrics[start]
            for a, b in zip(frames, frames[1:]):
                for k in ("rx_drop.L", "rx_drop.R", "missed", "imu_missed", "fifo_reset"):
                    inc = delta(a["counts"].get(k), b["counts"].get(k))
                    if inc:
                        log(b, k, f"+{inc}，前值见 L{a['n']}")
            windows = metrics[start+1:]
            issues = [w for w in windows if w["flags"] or w["missing"]]
            flags = " ".join(filter(None, (m["result"], m["flags"], m["missing"])))
            summary.extend(["", f"**{m['mode']} · {m['seconds']:.3f} s**，"
                            f"L{m['first_line']}–{m['last_line']}，{reason}。全段频率初筛"
                            f"{flags}。"
                            f"10 秒滑窗 {len(windows)} 个，其中 {len(issues)} 个需核对。",
                            "", " / ".join(f"{k} {number(m[k])}" for k in KEYS[:11]) + " Hz。",
                            "", "诊断计数增量 " +
                            "，".join(f"{k} {number(m[k])}" for k in KEYS[11:]) + "。"])
            if issues:
                w = issues[0]
                summary.append(f"首个待查窗口 L{w['first_line']}–{w['last_line']}，"
                               f"{w['flags']} {w['missing']}。")
        if not streams[board]:
            summary.append("缺少稳定的 dt 计数，未测本机控制频率。")
    compare(streams, topology, summary)
    if flight_csv:
        summary.extend(flight_log(flight_csv))
    summary.extend(["", "双端比较取各自落在共同主机时间窗内的首末完整诊断，按各自跨度归一化。"
                    "独立时钟、USB 排队和快照覆盖使计数差无法直接换算为丢包数或单向延迟。"
                    "rx_drop 含未消费快照覆盖和串口接收异常。仅有 A 时，B/C 的实收和指令保持均缺证据。"
                    "CONFIG 角度单位为度，SD 原始姿态单位为弧度。"])
    logrows.sort(key=lambda row: row["seconds"])
    stem, idx = "links", 1
    while any((root/(stem+ext)).exists() for ext in (".md", ".csv", "-timeline.csv")):
        idx += 1
        stem = f"links-{idx}"
    write_table(root/(stem+".csv"), metrics)
    write_table(root/(stem+"-timeline.csv"), logrows)
    with (root/(stem+".md")).open("x", encoding="utf8") as file:
        file.write("\n".join(summary)+"\n")
    print(root.name + "/" + stem + ".md")
