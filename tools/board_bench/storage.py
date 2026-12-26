"""Read-only P5 USB file operations with exact offsets and whole-file checks."""
from contextlib import contextmanager
import hashlib
import json
import time
import zlib

import serial

from .frames import Lines
from .live import EXPECTED, HANDSHAKE, IDS
from .record import Run, ports, save
from .report import report


class UsbRecorder:
    def __init__(self, run, label, device, rx, tx):
        self.run, self.label, self.device = run, label, device
        self.rx, self.tx = rx, tx
        self.session = label + "-001"
        self.decoder = Lines()
        self.latest = {}
        self.times = {}

    def emit(self, direction, **event):
        return self.run.event(self.label, self.device.port, self.session, direction,
                              time.monotonic_ns(), **event)

    def receive(self, request=None):
        block = self.device.read(max(1, min(16384, self.device.in_waiting)))
        self.rx.write(block)
        result = []
        for frame in self.decoder.feed(block):
            kind, data, ident = frame["kind"], frame.get("data"), frame.get("id")
            match = ("reply" if ident and ident == request else "storage" if kind == "STORAGE"
                     else "stream" if ident == 0 else "late_or_unmatched" if ident else None)
            event = dict(frame, match=match, raw=self.session+".rx.bin")
            if kind == "SD_DATA" and len(data) == 3:
                event["data"] = [data[0], "raw", data[2]]
            self.emit("RX", **event)
            if frame.get("error"):
                raise ValueError(frame["error"])
            if match == "late_or_unmatched":
                continue
            if kind == "CONFIG":
                target = EXPECTED[self.label]
                if tuple(data[k] for k in ("aircraft_id","count","master","config_valid")) != (
                        target, 3, int(target == 1), 1):
                    raise RuntimeError("板号、构型或角色不符")
            if kind == "DATA":
                previous = self.latest.get("DATA", {}).get("ms")
                if data["locked"] != 1:
                    raise RuntimeError("失去锁定")
                if previous is not None and (int(data["ms"])-int(previous)) % 2**32 >= 2**31:
                    raise RuntimeError("板载时钟回退")
                if previous == data["ms"]:
                    if match == "reply":
                        result.append(frame)
                    continue
            self.times[kind] = time.monotonic()
            self.latest[kind] = data
            result.append(frame)
        return result

    def refresh(self):
        for kind in ("CONFIG", "DATA"):
            if time.monotonic() - self.times.get(kind, 0) > 1:
                self.query(kind)
        if any(time.monotonic()-self.times[k] > 2 for k in ("CONFIG", "DATA")):
            raise RuntimeError("状态过期")

    def query(self, kind, *fields):
        if kind in (*HANDSHAKE, "CAL_STATUS"):
            command, expected = "GCS " + kind, kind
        elif kind in ("SD_OPEN", "SD_READ", "SD_CANCEL", "SD_LIST", "SD_NEXT"):
            command = kind.replace("_", " ")
            expected = {"SD_READ": ("SD_DATA", "SD_EOF"), "SD_LIST": "SD_BEGIN",
                        "SD_NEXT": ("SD_ENTRY", "SD_END")}.get(kind, kind)
        else:
            raise ValueError(kind)
        ident = next(IDS)
        line = " ".join((command, str(ident), *map(str, fields))) + "\n"
        if "\n" in line[:-1] or "\r" in line:
            raise ValueError("命令须为单行")
        payload = line.encode("ascii")
        count = self.device.write(payload)
        self.emit("TX", kind=kind, id=ident, raw=self.session+".tx.bin", offset=self.tx.tell(), length=count)
        self.tx.write(payload[:count])
        if count != len(payload):
            raise IOError("USB 短写")
        end = time.monotonic()+4
        while time.monotonic() < end:
            for frame in self.receive(ident):
                if frame.get("id") != ident:
                    continue
                if frame["kind"] not in ((expected,) if isinstance(expected, str) else expected):
                    raise RuntimeError((kind, frame["kind"], str(frame.get("data"))[:100]))
                return frame["data"]
        raise TimeoutError(command)

    def file_size(self, name):
        self.refresh()
        fields = self.query("SD_OPEN", ("/"+name).encode("ascii").hex())
        size = int(fields[0])
        print(name, size, "bytes", flush=True)
        return size

    def fetch(self, name):
        size = self.file_size(name)
        dest = self.run.directory / name
        partial = dest.with_suffix(dest.suffix+".part")
        chunk = min(4096, int(self.latest["CAPS"].get("sd_block", 256)))
        if size <= 0 or chunk < 1:
            raise ValueError("空文件或分块长度无效")
        pos = crc = blocks = 0
        digest = hashlib.sha256()
        with partial.open("xb") as f:
            while pos < size:
                self.refresh()
                offset, text, checksum = self.query("SD_READ", pos, chunk)
                body = bytes.fromhex(text)
                if (int(offset) != pos or len(body) != min(size-pos, chunk)
                        or zlib.crc32(body) != int(checksum, 16)):
                    raise ValueError(f"分块校验失败 {name}@{pos}")
                f.write(body)
                digest.update(body)
                crc = zlib.crc32(body, crc)
                pos += len(body)
                blocks += 1
            self.refresh()
            eof, checksum = self.query("SD_READ", pos, chunk)
            if int(eof) != size or int(checksum,16) != crc:
                raise ValueError("文件长度或整文件 CRC32 不符")
        partial.rename(dest)
        return dict(name=name, size=size, crc32=f"{crc:08x}", sha256=digest.hexdigest(), blocks=blocks)


@contextmanager
def connection(binding, reference, condition, *, trace=False):
    label, _, port = binding.partition("=")
    source = json.loads((reference/"manifest.json").read_text(encoding="utf8"))
    old = source["devices"][label]["device"]
    current = ports()[port]
    if (label not in EXPECTED or not old["serial_number"] or
            any(current[k] != old[k] for k in ("vid", "pid", "serial_number"))):
        raise RuntimeError("端口设备与参考板不符")
    settings = dict(storage=True, condition=condition, reference=reference.name,
                    firmware_source=source.get("firmware_source"))
    if trace:
        settings.update(trace=True, firmware_source=condition)
    run = Run("serial", settings, {label:dict(port=port, baud=921600, device=current, format="8N1")})
    try:
        with serial.Serial(port, 921600, timeout=.025, write_timeout=.5) as device, \
                (run.directory/f"{label}-001.rx.bin").open("xb") as rx, \
                (run.directory/f"{label}-001.tx.bin").open("xb") as tx:
            link = UsbRecorder(run, label, device, rx, tx)
            link.emit("SYS", kind="OPEN")
            try:
                for kind in HANDSHAKE:
                    link.query(kind)
                print(label, "locked", link.latest["DATA"]["mode"], link.latest["TIMES"]["ms"], flush=True)
                yield link
            except Exception as exc:
                link.emit("SYS", kind="ERROR", reason=str(exc))
                raise
            finally:
                link.emit("SYS", kind="CLOSE")
    finally:
        run.close()
        report(run.directory)


def download(args):
    active = f"datalog{args.active:03d}.csv"
    with connection(args.port, args.reference, args.condition) as link:
        if link.latest["CAPS"].get("sd_files") != "USB_V1":
            raise RuntimeError("USB 文件协议不可用")
        result = dict(board=link.label, active=active, start_ms=link.latest["TIMES"]["ms"])
        try:
            result["before"] = link.file_size(active)
            if args.closed is not None:
                name = f"datalog{args.closed:03d}.csv"
                result["download"] = link.fetch(name)
                print(result["download"], flush=True)
                if link.file_size(name) != result["download"]["size"]:
                    raise ValueError("下载期间文件大小发生变化")
            result["paused"] = link.file_size(active)
        finally:
            link.query("SD_CANCEL")
        result["resume_ms"] = link.query("TIMES")["ms"]
        print("已退出 SD 会话，开始观察日志恢复", flush=True)
        end = time.monotonic() + args.seconds
        while time.monotonic() < end:
            link.receive()
            link.refresh()
        result["end_ms"] = link.query("TIMES")["ms"]
        try:
            result["after"] = link.file_size(active)
            if args.closed is not None:
                result["closed_after"] = link.file_size(name)
        finally:
            link.query("SD_CANCEL")
        link.query("DATA")
        result["growth"] = result["after"] - result["paused"]
        result["resumed"] = result["growth"] > 0 and result["before"] == result["paused"]
        if args.closed is not None:
            result["size_stable"] = result["closed_after"] == result["download"]["size"]
        save(link.run.directory/"storage.json", result)
        print(result, flush=True)
