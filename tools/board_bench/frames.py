"""Decode mixed USB diagnostics and station replies without losing byte offsets."""
import math
import re
from dataclasses import asdict

from tools.ground_station.protocol import MAX_REPLY_LINE, parameter_from_fields, parse_reply
from tools.ground_station.station_protocol import decode_fields

STRUCTURED = {"CAPS", "DATA", "CONFIG", "TIMES", "LINK", "HEARTBEAT", "PING", "CAL_STATUS"}


def number(value):
    if re.fullmatch(r"[+-]?\d{1,18}", value):
        return int(value)
    try:
        f = float(value)
        if math.isfinite(f):
            return f
    except ValueError:
        pass
    return value


def decode(line):
    reply = parse_reply(line)
    if reply:
        request, kind, fields = reply
        entry = {"id": request, "kind": kind}
        try:
            if kind in STRUCTURED:
                entry["data"] = decode_fields(kind, fields)
            elif kind == "VALUE":
                entry["data"] = asdict(parameter_from_fields(fields))
            else:
                entry["data"] = fields
        except (ValueError, OverflowError) as exc:
            entry.update(error=str(exc), data=fields)
        return entry
    text = line.decode("utf-8", "replace")
    if line.startswith(b"@COFLY") or "\ufffd" in text or "\x00" in text:
        return {"kind": "INVALID", "data": text, "error": "乱码或非法协议行"}
    if text.startswith(("dt:", "[AIRSPEED]")):
        kind = "DT" if text.startswith("dt:") else "AIRSPEED"
        values = {}
        for key, val in re.findall(r"([^\s=:]+)[:=]\s*([^\s]+)", text):
            values[key] = [number(v) for v in val.split("/")] if "/" in val else number(val)
        return {"kind": kind, "text": text, "data": values}
    return {"kind": "STARTUP" if re.search(
        r"init|retry|boot|startup|failed|ready|loaded", text, re.I) else "TEXT", "data": text}


class Lines:
    """One framer per connection. Keep only a bounded prefix until the next LF."""
    def __init__(self):
        self.buffer = bytearray()
        self.start = self.offset = 0
        self.discard = None

    def feed(self, chunk):
        parts = chunk.split(b"\n")
        for i, part in enumerate(parts):
            self.offset += len(part)
            if not self.discard:
                if len(self.buffer) + len(part) > MAX_REPLY_LINE:
                    self.discard = "OVERLONG"
                else:
                    self.buffer.extend(part)
            if i == len(parts) - 1:
                break
            self.offset += 1
            if self.discard:
                entry = {"kind": self.discard, "error": "丢弃至下一个 LF"}
            else:
                entry = decode(bytes(self.buffer).removesuffix(b"\r"))
            yield {"offset": self.start, "length": self.offset - self.start, **entry}
            self._reset()

    def _reset(self):
        self.buffer.clear()
        self.start = self.offset
        self.discard = None

    def finish(self):
        if self.offset > self.start:
            entry = {"offset": self.start, "length": self.offset - self.start,
                     "kind": self.discard or "PARTIAL", "error": "未收到行尾 LF"}
            self._reset()
            return entry


class Parameters:
    """A single snapshot, accepted only on a matching READ transaction."""
    def __init__(self):
        self.header = None
        self.values = {}

    def accept(self, kind, fields):
        if kind == "BEGIN" and self.header is None and len(fields) in (4, 7, 8):
            count = int(fields[1])
            if not fields[0] or not 0 < count <= 512 or fields[2] not in ("SD_READY", "NO_SD"):
                raise ValueError("BEGIN 声明无效")
            if len(fields) >= 7:
                matched, defaults, skipped = map(int, fields[4:7])
                if min(matched, defaults, skipped) < 0 or matched + defaults != count:
                    raise ValueError("参数迁移统计无效")
            self.limit = int(fields[7]) if len(fields) == 8 else 27
            if not 1 <= self.limit <= 128:
                raise ValueError("参数名限长无效")
            self.header, self.count = fields, count
        elif kind == "VALUE" and self.header:
            name = fields["name"]
            if name in self.values or len(name) > self.limit or len(self.values) >= self.count:
                raise ValueError("参数名重复、过长或条数超限")
            self.values[name] = fields
        elif kind == "END" and self.header and len(fields) == 1:
            if len(self.values) != self.count or int(fields[0]) != self.count:
                raise ValueError("BEGIN、VALUE、END 数量不一致")
            return {"begin": self.header, "parameters": self.values}
        else:
            raise ValueError("参数表消息顺序或格式无效")
