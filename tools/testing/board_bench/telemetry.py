"""Analyze the P4 recorder's host-stamped telemetry and PING replies."""

from collections import Counter, defaultdict
import json
import math
from pathlib import Path
from statistics import median

STREAMS = ("HEARTBEAT", "DATA", "CONFIG", "LINK")
SECOND_NS = 1_000_000_000
MASK = (1 << 32) - 1


def summarize(events):
    opened = next(e["elapsed_ns"] for e in events if e["kind"] == "OPEN")
    end = events[-1]["elapsed_ns"]
    window = [e for e in events if e["elapsed_ns"] >= opened + 2 * SECOND_NS]
    span = (end - opened - 2 * SECOND_NS) / SECOND_NS
    stream = [e for e in window if e.get("match") == "stream" and not e.get("error")
              and e["kind"] in STREAMS and "seq" in e["data"]]

    sequence_gaps = duplicate_sequences = sequence_backtracks = 0
    for a, b in zip(stream, stream[1:]):
        step = (b["data"]["seq"] - a["data"]["seq"]) & MASK
        if step == 0:
            duplicate_sequences += 1
        elif step >= 1 << 31:
            sequence_backtracks += 1
        else:
            sequence_gaps += step - 1

    rates = {}
    for kind in STREAMS:
        times = [e["elapsed_ns"] for e in stream if e["kind"] == kind]
        count = len(times)
        rates[kind] = {
            "frames": count,
            "hz": round((count - 1) * SECOND_NS / (times[-1]-times[0]), 3)
            if count >= 2 and times[-1] > times[0] else None,
            "max_gap_ms": round(max(b-a for a, b in zip(times, times[1:]))/1e6, 2)
            if count >= 2 else None,
        }

    sent = {e["id"] for e in window if e["direction"] == "TX" and e["kind"] == "PING"}
    replies = {e["id"]: e["elapsed_request_ns"] / 1e6 for e in window if e["kind"] == "PING"
               and e.get("match") == "reply" and e["id"] in sent and not e.get("error")}
    delays = sorted(replies.values())
    link = [e["data"] for e in stream if e["kind"] == "LINK"]
    locked = [e["data"]["locked"] for e in stream if e["kind"] == "DATA"]
    heartbeat = [e["data"]["ms"] for e in stream if e["kind"] == "HEARTBEAT"]
    return {
        "window_seconds": round(max(span, 0), 3),
        "streams": rates,
        "stream_bytes_per_second": round(sum(e["length"] for e in stream)/span, 1) if span > 0 else None,
        "sequence_gaps": sequence_gaps,
        "duplicate_sequences": duplicate_sequences,
        "sequence_backtracks": sequence_backtracks,
        "board_clock_backtracks": sum(((b-a) & MASK) >= 1 << 31
                                      for a, b in zip(heartbeat, heartbeat[1:])),
        "lock_ok": bool(locked) and all(locked),
        "invalid_frames": sum(bool(e.get("error")) and e["kind"] != "PARTIAL" for e in events),
        "diagnostic_lines": sum(e["kind"] in ("DT", "AIRSPEED") for e in window),
        "ping_sent": len(sent),
        "ping_replies": len(replies),
        "ping_without_reply": len(sent - replies.keys()),
        "rtt_p50_ms": round(median(delays), 2) if delays else None,
        "rtt_p95_ms": round(delays[math.ceil(.95*len(delays))-1], 2) if delays else None,
        "rtt_max_ms": round(max(delays), 2) if delays else None,
        "config_target_hz": dict(Counter(d["config_hz"] for d in link)),
        "link_stalls_change": (link[-1]["stalls"]-link[0]["stalls"]) & MASK if link else None,
        "link_skipped_change": (link[-1]["skipped"]-link[0]["skipped"]) & MASK if link else None,
    }


def analyze_telemetry(directory):
    root = Path(directory)
    sessions = defaultdict(list)
    anomalies = []
    with (root / "events.jsonl").open(encoding="utf8") as source:
        for line, raw in enumerate(source, 1):
            event = json.loads(raw)
            if event["elapsed_ns"] is None:
                raise ValueError("P4 需要主机采集时间")
            if event["session"]:
                sessions[event["session"]].append(event)
            if event["direction"] == "SYS" and event["kind"] not in ("OPEN", "CLOSE"):
                anomalies.append({k: event.get(k) for k in ("label", "kind", "reason", "elapsed_ns")})
                anomalies[-1]["line"] = line
    result = {"sessions": {name: summarize(events) for name, events in sessions.items()},
              "transport_events": anomalies}
    output = root / "telemetry.json"
    output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf8")
    print(root.name + "/" + output.name)
    return result
