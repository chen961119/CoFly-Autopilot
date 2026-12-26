"""Observe one serial connection. Timing uses the host monotonic clock only."""
from collections import deque
from datetime import datetime
import json

STREAM_KINDS = {"HEARTBEAT", "DATA", "CONFIG", "LINK"}
RATE_WINDOW = 4.0  # Includes five LINK periods even in low-bandwidth mode.


class TelemetryMonitor:
    def __init__(self):
        self.seq = None
        self.received = self.lost = self.last_gap = self.max_gap = 0
        self.started_at = self.heartbeat = None
        self.quality = {}
        self.last_link = None
        self.rate_start = None
        self.arrivals = {kind: deque() for kind in STREAM_KINDS}
        self.ping = None
        self.next_ping = 0
        self.rtt_ms = None
        self.slow_until = 0

    def accept(self, kind, values, now):
        seq = values["seq"]
        if self.seq is not None:
            delta = (seq - self.seq) & 0xffffffff
            if not delta:
                return False
            if delta >= 0x80000000:
                # A reboot may leave the ground radio's COM port open.
                if kind != "HEARTBEAT":
                    return False
                self.__init__()
            elif delta > 1:
                self.last_gap = delta - 1
                self.lost += self.last_gap
                self.max_gap = max(self.last_gap, self.max_gap)
                self.slow_until = now + 2
        self.seq = seq
        self.received += 1
        if kind == "LINK" and self.quality and any(
                self.quality.get(key) != values.get(key) for key in ("data_hz", "config_hz", "link_hz")):
            # Keep a change of schedule from mixing the two rates in one measurement.
            for times in self.arrivals.values():
                times.clear()
            self.rate_start = now
        if self.rate_start is None:
            self.rate_start = now
        times = self.arrivals[kind]
        times.append(now)
        while times[0] <= now - RATE_WINDOW:
            times.popleft()
        if kind == "HEARTBEAT":
            self.heartbeat = now
        elif kind == "LINK":
            self.quality = values
            self.last_link = now
        return True

    def online(self, now):
        """Return None only during the initial heartbeat grace period."""
        if self.started_at is None:
            self.started_at = now
        if self.heartbeat is None:
            return None if now - self.started_at <= 3 else False
        return now - self.heartbeat <= 3

    def start_ping(self, request_id, now):
        self.ping = request_id, now
        self.next_ping = now + 1
        return int(now < self.slow_until)

    def complete_ping(self, request_id, now):
        if not self.ping or self.ping[0] != request_id:
            return
        self.rtt_ms = round((now - self.ping[1]) * 1000)
        self.ping = None
        if self.rtt_ms >= 500:
            self.slow_until = now + 2

    def expire_ping(self, now):
        if not self.ping or now - self.ping[1] < 1.5:
            return False
        self.ping = self.rtt_ms = None
        self.slow_until = now + 2
        return True

    def summary(self, now):
        total = self.lost + self.received
        loss = f"{100*self.lost/total:.1f}%" if total else "—"
        delay = f"{self.rtt_ms} ms" if self.rtt_ms is not None else "—"
        return (f"往返 {delay}    丢帧率 {loss}    累计丢帧 {self.lost}    "
                f"最近 / 最长连续丢帧 {self.last_gap} / {self.max_gap}")

    @property
    def low_bandwidth(self):
        return bool(self.quality.get("low", self.quality.get("config_hz") == 0.5))

    def details(self, now, *, direct_usb=False):
        if self.last_link is None or now - self.last_link > 3:
            return "等待飞控链路统计"
        q = self.quality
        # USB text LINK reports CONFIG only. DATA and LINK have fixed schedules on USB.
        targets = (("HEARTBEAT", "心跳", 1),
                   ("DATA", "飞行数据", q.get("data_hz", 5 if direct_usb else None)),
                   ("CONFIG", "构型", q["config_hz"]),
                   ("LINK", "链路统计", q.get("link_hz", 1 if direct_usb else None)))
        rates = ["实收/目标 (Hz)"]
        for kind, label, target in targets:
            received = "—"
            if self.rate_start is not None and now - self.rate_start >= RATE_WINDOW:
                count = sum(t > now - RATE_WINDOW for t in self.arrivals[kind])
                received = f"{count / RATE_WINDOW:g}"
            goal = "—" if target is None else f"{target:g}"
            rates.append(f"{label} {received}/{goal}")
        mode = "低带宽模式    " if self.low_bandwidth else ""
        return ("    ".join(rates) + "\n" +
                f"{mode}飞控发送停顿 {q['stalls']} 次    跳过发布 {q['skipped']} 次")


def record_event(path, port, link, event, detail):
    """Bound local logs to two files. Do not record payloads or parameter values."""
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        if path.exists() and path.stat().st_size > 1024 * 1024:
            path.replace(path.with_suffix(".previous.jsonl"))
        entry = dict(time=datetime.now().astimezone().isoformat(timespec="milliseconds"),
                     port=port, link=link, event=event, detail=detail)
        with path.open("a", encoding="utf-8") as out:
            out.write(json.dumps(entry, ensure_ascii=False) + "\n")
        return True
    except OSError:
        return False
