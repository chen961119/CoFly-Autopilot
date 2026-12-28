"""One serial reader per port. No arbitrary command path."""
import itertools
import queue
import secrets
import sys
import threading
import time
from contextlib import ExitStack

import serial

from tools.ground_station.protocol import MAX_REPLY_LINE

from .frames import Lines, Parameters, RadioFrames
from .record import ports, save

SECOND = 1_000_000_000
HANDSHAKE = ("CAPS", "CONFIG", "DATA", "TIMES")
EXPECTED = {"A": 1, "B": 2, "C": 3}
IDS = itertools.count(secrets.randbelow(900_000_000) + 1)


class Bindings:
    """An aircraft can have two links. A numeric ID cannot belong to two roles."""
    def __init__(self):
        self.seen = {}
        self.blocked = {}
        self.lock = threading.Lock()

    def register(self, label, actual):
        role = label[0]
        with self.lock:
            for other, previous in self.seen.items():
                if other[0] == role and previous != actual:
                    self.blocked[role] = f"{role} 身份变化或两条链路不一致，{previous} → {actual}"
                if other[0] != role and actual and previous == actual:
                    reason = f"{other} 与 {label} 重复报告 ID {actual}"
                    self.blocked[role] = self.blocked[other[0]] = reason
            self.seen[label] = actual
            return self.blocked.get(role)


def read_bytes(device, chunks, stop, framer):
    missing = 0
    partial = False
    try:
        while not stop.is_set():
            data = device.read(max(1, min(8192, device.in_waiting)))
            if data:
                partial = not data.endswith((b"\n", b"\0"))
                try:
                    chunks.put_nowait((time.monotonic_ns(), data, missing))
                    missing = 0
                except queue.Full:
                    missing += len(data)
        # A blocking read of one byte may return the next '@' at the deadline.
        # Finish only that line, bounded by the serial timeout and frame limit.
        if partial:
            end = b"\0" if isinstance(framer, RadioFrames) and framer.link.mode == "binary" else b"\n"
            tail = device.read_until(end, size=MAX_REPLY_LINE + 1)
            if tail:
                chunks.put((time.monotonic_ns(), tail, missing))
                missing = 0
    except (OSError, serial.SerialException, ValueError) as exc:
        error = str(exc)
    else:
        error = ""
    chunks.put((time.monotonic_ns(), None, (missing, error)))


class Session:
    def __init__(self, run, label, port, index, interval, read_params, files, bindings):
        self.run, self.label, self.port = run, label, port
        self.bindings = bindings
        self.name = f"{label}-{index:03d}"
        self.interval = interval
        self.read_params = read_params and index == 1
        self.sd_query = "SD_BEGIN" if run.check_sd and index == 1 and "-" not in label else None
        self.rx, self.tx = [files.enter_context((run.directory / f"{self.name}.{side}.bin")
                            .open("xb", buffering=0)) for side in ("rx", "tx")]
        self.lines = RadioFrames() if label.endswith("-X6") else Lines()
        self.params = Parameters()
        self.opened = time.monotonic_ns()
        self.due = self.opened + 80_000_000
        self.passive = False
        self.step = 0
        self.pending = None
        self.last_data = self.last_config = self.board_ms = None
        self.emit("SYS", self.opened, kind="OPEN")

    def emit(self, direction, stamp, **fields):
        self.run.event(self.label, self.port, self.name, direction, stamp, **fields)

    def halt(self, reason):
        if not self.passive:
            self.passive = True
            self.emit("SYS", time.monotonic_ns(), kind="PASSIVE", reason=reason)
            print(self.name, "停止查询，继续记录", reason, flush=True)

    def check_status(self, kind, data, stamp):
        if kind == "CONFIG":
            expected = EXPECTED[self.label[0]]
            actual = data.get("aircraft_id")
            conflict = self.bindings.register(self.label, actual)
            if conflict:
                self.halt(conflict)
            elif not actual or data.get("config_valid") != 1:
                self.halt("飞机未配置或缺少活动身份")
            elif actual != expected or data["count"] != 3 or data["master"] != (expected == 1):
                self.halt(f"身份冲突，预期 ID {expected}，实收 ID {actual}，count={data['count']}")
            self.last_config = stamp
        elif kind == "DATA":
            if data["locked"] != 1:
                self.halt("DATA.locked=0")
            ms = int(data["ms"])
            if self.board_ms is not None and (ms - self.board_ms) % (2**32) >= 2**31:
                self.halt("板载 DATA 时钟回退")
            if ms != self.board_ms:
                self.last_data, self.board_ms = stamp, ms

    def reply(self, frame, stamp):
        request, kind = frame.get("id"), frame["kind"]
        if request is None:
            return
        if not request:
            frame["match"] = "storage" if kind == "STORAGE" else "stream"
        elif not self.pending or request != self.pending[0] or stamp < self.sent:
            frame["match"] = "late_or_unmatched"
            return
        elif stamp > self.deadline:
            frame["match"] = "late"
            if self.pending[1] == "PING":
                self.expire_ping(stamp)
            else:
                self.halt("应答超时")
            return
        else:
            expected = self.pending[1]
            if expected == "SD_BEGIN" and kind == "ERROR":
                frame.update(match="reply", elapsed_request_ns=stamp-self.sent)
                print(self.name, "SD", frame["data"], flush=True)
                self.pending = None
                self.sd_query = "SD_CANCEL" if frame["data"][:1] == ["OPEN_FAILED"] else None
                if frame["data"][:1] not in (["NO_SD"], ["OPEN_FAILED"]):
                    self.halt("SD 检查被拒绝 " + str(frame["data"]))
                return
            if expected == "READ" and kind == "PROGRESS":
                self.deadline = stamp + 8*SECOND
                frame["match"] = "progress"
                return
            if kind != expected and not (expected == "READ" and kind in ("BEGIN", "VALUE", "END")):
                frame["match"] = "wrong_kind"
                self.halt(f"预期 {expected} 收到 {kind}")
                return
            frame.update(match="reply", elapsed_request_ns=stamp-self.sent)
        if "error" in frame:
            if request or kind in ("CONFIG", "DATA"):
                self.halt(frame["error"])
            return
        data = frame["data"]
        self.check_status(kind, data, stamp)
        if not request or self.passive:
            return
        if expected in ("SD_BEGIN", "SD_CANCEL"):
            self.sd_query = "SD_CANCEL" if expected == "SD_BEGIN" else None
            print(self.name, expected, flush=True)
        elif expected == "READ":
            try:
                result = self.params.accept(kind, data)
            except ValueError as exc:
                frame["error"] = str(exc)
                self.halt(str(exc))
                return
            if result is None:
                self.deadline = stamp + 8*SECOND
                return
            frame["snapshot"] = f"{self.name}.parameters.json"
            save(self.run.directory / frame["snapshot"], result)
        elif self.step < len(HANDSHAKE):
            self.step += 1
            keys = {"CAPS": ("version", "imu", "stream"), "CONFIG": ("count", "aircraft_id",
                    "master", "config_valid"), "DATA": ("locked", "mode", "ms"), "TIMES": ("ms",)}
            print(self.name, kind, {k: data.get(k) for k in keys[kind]}, flush=True)
        self.pending = None
        if kind in ("TIMES", "PING"):
            self.due = self.sent + self.interval

    def expire_ping(self, stamp):
        self.emit("SYS", stamp, kind="PING_TIMEOUT", id=self.pending[0], reason="PING 请求超时")
        self.pending = None
        self.due = stamp

    def tick(self, device):
        now = time.monotonic_ns()
        if self.passive:
            return
        conflict = self.bindings.blocked.get(self.label[0])
        if conflict:
            self.halt(conflict)
            return
        if any(t is not None and now-t > 3*SECOND for t in (self.last_data, self.last_config)):
            self.halt("DATA 或 CONFIG 超过 3 秒未更新")
            return
        if isinstance(self.lines, RadioFrames) and self.lines.link.mode is None and now-self.opened < SECOND:
            return  # Wait for a valid stream frame before selecting the wire format.
        if self.pending:
            if isinstance(self.lines, RadioFrames) and self.lines.link.mode == "binary":
                if self.lines.link.tick():
                    self.halt("X6 参数补包失败")
                    return
                while self.lines.outgoing:
                    self.send(device, self.lines.outgoing.pop(0), now, "REPEAT", self.pending[0])
            if now > self.deadline:
                if self.pending[1] == "PING":
                    self.expire_ping(now)
                else:
                    self.halt(f"{self.pending[1]} 请求超时")
            return
        if self.step < len(HANDSHAKE):
            if not self.step and now < self.due:
                return
            kind = HANDSHAKE[self.step]
        elif self.sd_query:
            kind = self.sd_query
        elif self.read_params:
            kind = "READ"
            self.read_params = False
        elif self.interval and now >= self.due:
            kind = "PING" if self.run.ping else "TIMES"
        else:
            return
        request = next(IDS)
        if kind == "SD_BEGIN":
            payload = f"SD LIST {request} 2f\n".encode("ascii")
        elif kind == "SD_CANCEL":
            payload = f"SD CANCEL {request}\n".encode("ascii")
        elif kind == "PING":
            payload = f"GCS PING {request} 0\n".encode("ascii")
        else:
            prefix = "PARAM" if kind == "READ" else "GCS"
            payload = f"{prefix} {kind} {request}\n".encode("ascii")
        if isinstance(self.lines, RadioFrames) and self.lines.link.mode == "binary":
            self.lines.link.send(payload)
            if len(self.lines.outgoing) != 1:
                self.halt("无法编码 X6 只读请求")
                return
            payload = self.lines.outgoing.pop()
        if self.send(device, payload, now, kind, request):
            self.sent, self.pending = now, (request, kind)
            timeout = 8 if kind in ("CAPS", "READ") else 1.5 if kind == "PING" else 3
            self.deadline = now + int(timeout * SECOND)

    def send(self, device, payload, now, kind, request):
        try:
            count = device.write(payload)
        except (serial.SerialException, OSError) as exc:
            self.halt(f"发送结果未知，未重试 {exc}")
            return
        pos = self.tx.tell()
        self.tx.write(payload[:count])
        self.emit("TX", now, kind=kind, id=request, raw=f"{self.name}.tx.bin",
                  offset=pos, length=count)
        if count != len(payload):
            self.halt("命令未完整发出")
            return
        return True

    def consume(self, device, stop):
        chunks = queue.Queue(maxsize=1024)
        reader = threading.Thread(target=read_bytes, args=(device, chunks, stop, self.lines), daemon=True)
        reader.start()
        raw = f"{self.name}.rx.bin"
        while True:
            try:
                stamp, data, extra = chunks.get(timeout=0.02)
            except queue.Empty:
                if not stop.is_set():
                    self.tick(device)
                continue
            missing = extra[0] if data is None else extra
            if missing:
                self.emit("SYS", stamp, kind="OVERFLOW", raw=raw, offset=self.rx.tell(), dropped=missing)
                self.lines.discard = "GAP"
                self.halt("接收队列溢出")
            if data is None:
                partial = self.lines.finish()
                if partial:
                    self.emit("RX", stamp, raw=raw, **partial)
                self.emit("SYS", stamp, kind="DISCONNECT" if extra[1] else "CLOSE", reason=extra[1],
                          pending=self.pending)
                reader.join()
                return
            self.rx.write(data)
            for frame in self.lines.feed(data):
                self.reply(frame, stamp)
                self.emit("RX", stamp, raw=raw, **frame)
            if not stop.is_set() and chunks.empty():
                self.tick(device)


def maintain(run, label, config, stop, interval, read_params, bindings):
    port, baud = config["port"], config["baud"]
    index = 0
    previous_error = None
    original = config["device"]
    while not stop.is_set():
        try:
            info = ports().get(port)
            if not info:
                raise OSError("未找到指定串口")
            if original and any(original[k] != info[k] for k in ("vid", "pid", "serial_number")):
                raise OSError("端口设备已更换，需重新确认")
            original = info
            device = serial.Serial(port, baudrate=baud, timeout=.05, write_timeout=.3)
        except (serial.SerialException, OSError) as exc:
            if str(exc) != previous_error:
                previous_error = str(exc)
                run.event(label, port, None, "SYS", time.monotonic_ns(), kind="UNAVAILABLE",
                          reason=previous_error)
                print(label, port, previous_error, flush=True)
            stop.wait(1)
            continue
        previous_error = None
        index += 1
        with device, ExitStack() as files:
            session = Session(run, label, port, index, interval, read_params, files, bindings)
            session.consume(device, stop)
        stop.wait(0.5)


def wait_for_markers(run, seconds):
    end = time.monotonic() + seconds
    if not sys.stdin.isatty():
        time.sleep(seconds)
        return
    print("输入现场事件并回车，提示以 ? 开头。Ctrl+C 收尾。", flush=True)
    text = ""
    while time.monotonic() < end:
        if sys.platform == "win32":
            import msvcrt
            if not msvcrt.kbhit():
                time.sleep(.025)
                continue
            char = msvcrt.getwch()
            if char in ("\x00", "\xe0"):
                msvcrt.getwch()
                continue
            if char == "\b":
                if text:
                    print("\b \b", end="", flush=True)
                    text = text[:-1]
                continue
            if char not in ("\r", "\n"):
                text += char
                print(char, end="", flush=True)
                continue
            print()
        else:
            import select
            if not select.select([sys.stdin], [], [], .05)[0]:
                continue
            text = sys.stdin.readline().strip()
        if text:
            run.mark("prompt" if text.startswith("?") else "observed", text)
            text = ""


def capture(run, devices, args):
    stop = threading.Event()
    bindings = Bindings()
    interval = int(SECOND / args.times_hz) if args.times_hz else 0
    threads = []
    if args.prompt:
        run.mark("prompt", args.prompt)
        print(args.prompt, flush=True)
    try:
        for label, config in devices.items():
            read = args.read_params and ("-" not in label or label[0] not in devices)
            thread = threading.Thread(target=maintain,
                                      args=(run, label, config, stop, interval, read, bindings))
            thread.start()
            threads.append(thread)
        wait_for_markers(run, args.seconds)
    except KeyboardInterrupt:
        run.mark("stop", "Ctrl+C")
    finally:
        stop.set()
        for thread in threads:
            thread.join()
        run.mark("end", "采集结束")
        run.close()
