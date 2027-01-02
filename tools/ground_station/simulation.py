"""Local transport for the ordinary GCS and PARAM commands (cofly_live.h)."""
import ctypes as ct
import math
import mmap
import os
import queue
import re
import struct
import time
import zlib
from contextlib import contextmanager

from parameter_file import FORMERLY_FIXED, LEGACY_IBS_EFF, RENAMED_CONTROLS
from serial_worker import SerialWorker

PREFIX = "Local\\CoFlyLiveV1_"
SYNC, SYNC_ROW, SYNC_STRIDE = 3072, 80, 304
TABLE = 4096
LIMIT = 16384
META = TABLE + 7 * LIMIT
SIZE = META + 65536
SWITCH = "sd_param_save_enabled"
HIL_DEBUG_OVERRIDES = {"usb_commandlink_debug", "usb_sensorlink_debug"}


def local_port(name):
    return re.fullmatch(r"(SIL|HIL) · ([A-G])", name)


def _uint(view, offset):
    return struct.unpack_from("<I", view, offset)[0]


@contextmanager
def channel(kind):
    if os.name != "nt":
        raise OSError("本地仿真需要 Windows")
    kernel = ct.windll.kernel32
    kernel.OpenFileMappingW.restype = ct.c_void_p
    name = PREFIX + ("sil" if kind == "SIL" else "bench")
    handle = kernel.OpenFileMappingW(6, False, name)
    if not handle:
        raise OSError("等待仿真运行")
    try:
        with mmap.mmap(-1, SIZE, tagname=name) as view:
            yield view
    finally:
        kernel.CloseHandle(ct.c_void_p(handle))


def ports():
    result = []
    for kind in ("SIL", "HIL"):
        try:
            with channel(kind) as view:
                if _uint(view, 0) and 1 <= _uint(view, 4) <= 7:
                    result.extend(f"{kind} · {chr(65+i)}" for i in range(_uint(view, 4)))
        except OSError:
            pass
    return result


def snapshot(view, node, full=False):
    for _ in range(40):
        revision = _uint(view, 12)
        if not revision & 1:
            data = view[:SIZE if full else TABLE]
            if revision == _uint(view, 12) and _uint(data, 0) and node < _uint(data, 4) <= 7:
                return data
        time.sleep(.001)
    raise OSError("仿真会话已结束")


def definitions_by_name(data):
    definitions = {}
    for line in data[META:].rstrip(b"\0").decode("ascii").splitlines():
        key, dtype, lo, hi, group, description = line.split("\t")
        definitions[key] = dtype, lo, hi, group, description
    return definitions


def sync_enabled(data, node):
    return (_uint(data, 4) == 3 and _uint(data, SYNC) == _uint(data, 0)
            and _uint(data, SYNC + SYNC_ROW + node * SYNC_STRIDE + 4) == 32)


def profile_writable(data, node):
    return bool(_uint(data, 256 + node * 256) & (1 << 24)) and not (_uint(data, 28) & (1 << node))


def sync_fields(data, node, rows):
    # The PC file skips some registry entries and appends EEPROM fields.
    # Verify the full registry before translating the firmware masks by name.
    base = SYNC + SYNC_ROW + node * SYNC_STRIDE
    indices = {key: i for i, key in enumerate(definitions_by_name(data))}

    def signature(names):
        return zlib.crc32(b"".join(k.encode("ascii") + b"\0" for k in names))

    if _uint(data, base) != signature(indices):
        raise ValueError("SIL registry changed. Rebuild SIL.")

    def mask(offset):
        result = [0] * ((len(rows) + 3) // 4)
        for bit, name in enumerate(rows):
            i = indices[name]
            if int(chr(data[base+offset+i//4]), 16) & (1 << (i%4)):
                result[bit//4] |= 1 << (bit%4)
        return "".join(format(v, "x") for v in result)

    storage = "SAVED" if rows[SWITCH][2] == "1" else "RAM_ONLY"
    return [f"names={signature(rows)}", f"limit={_uint(data, base+4)}",
            f"allowed={mask(16)}", f"checked={mask(145)}", f"storage={storage}"]


def parameters(data, node):
    flags = _uint(data, 256 + node * 256)
    definitions = definitions_by_name(data)
    start = TABLE + node * LIMIT
    records = data[start:start + LIMIT].rstrip(b"\0").decode("ascii").splitlines()[2:-1]
    records += [f"{SWITCH}:int={int(bool(flags & (1 << 25)))}", f"aircraft_id:int={node+1}"]
    values = {}
    writable = profile_writable(data, node)
    sil_sync = sync_enabled(data, node)
    for record in records:
        field, text = record.split("=")
        key, dtype = field.split(":")
        # The shared buffer holds the PC file, including pre-migration names.
        if "ibs_roll_eff" in definitions and key in LEGACY_IBS_EFF and dtype == "float":
            if LEGACY_IBS_EFF[key] != node + 1:
                continue
            key = "ibs_roll_eff"
        if key not in definitions and RENAMED_CONTROLS.get(key) in definitions:
            key = RENAMED_CONTROLS[key]
        if key not in definitions or definitions[key][0] != dtype:
            raise ValueError("参数定义不一致，请重新构建")
        readonly = (key == "aircraft_id" or definitions[key][3] == "RC tuning"
                    or (key in HIL_DEBUG_OVERRIDES and not sil_sync) or not writable)
        storage = "EEPROM" if key in (SWITCH, "aircraft_id") else "SD"
        values[key] = [key, dtype, text, *definitions[key][1:], storage, "IMMEDIATE",
                       "READ_ONLY" if readonly else "EDITABLE"]
    # Show the same defaults the firmware supplied for an older PC profile.
    for key, text in FORMERLY_FIXED.items():
        if key in definitions and key not in values:
            values[key] = [key, "float", text, *definitions[key][1:], "SD", "IMMEDIATE",
                           "EDITABLE" if writable else "READ_ONLY"]
    # Legacy PC files omit inactive bindings. The node initializes those slots to zero.
    if sil_sync:
        for key, (dtype, lo, hi, group, description) in definitions.items():
            if group == "RC tuning" and key not in values:
                values[key] = [key, dtype, "0", lo, hi, group, description, "SD", "IMMEDIATE", "READ_ONLY"]
    return values


def change(view, sid, node, record, stopping):
    # One mailbox for all nodes. Serialize writers including separate GCS processes.
    kernel = ct.windll.kernel32
    kernel.CreateMutexW.restype = ct.c_void_p
    mutex = ct.c_void_p(kernel.CreateMutexW(None, 0, PREFIX + f"write_{sid}"))
    if not mutex or kernel.WaitForSingleObject(mutex, 1200) not in (0, 128):
        if mutex:
            kernel.CloseHandle(mutex)
        return 7
    try:
        request = _uint(view, 32)
        if _uint(view, 0) != sid or _uint(view, 16) != request or stopping.is_set():
            return 7
        request = request % 0xffffffff + 1
        struct.pack_into("<II64s", view, 36, sid, node, record)
        struct.pack_into("<I", view, 32, request)
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline and _uint(view, 0) == sid:
            if _uint(view, 16) == request:
                return _uint(view, 20)
            if stopping.wait(.005):
                break
        return 10
    finally:
        kernel.ReleaseMutex(mutex)
        kernel.CloseHandle(mutex)


def frames(data, node):
    count = _uint(data, 4)
    base = 256 + 256 * node
    values = struct.unpack_from("<39f", data, base + 4)
    rc = struct.unpack_from("<8H", data, base + 160)
    ms = (_uint(data, 8) * 2) & 0xffffffff
    state = dict(binary=2, ms=ms, locked=0, airspeed=values[21],
                 mode="STABILIZE" if _uint(data, base + 4 + 38*4) else "MANUAL",
                 sd_param_save=int(bool(_uint(data, base) & (1 << 25))),
                 radio_valid=int(node == 0))
    for i, key in enumerate(("roll", "pitch", "yaw", "gx", "gy", "gz")):
        state[key] = math.degrees(values[6 + i])
    for i, key in enumerate(("ax", "ay", "az")):
        state[key] = values[18 + i] / 9.80665
    for i in range(8):
        state[f"rc{i+1}"] = rc[i] if not node else 0
        state[f"n{i+1}"] = values[25+i]
    config = dict(binary=2, ms=ms, count=count, aircraft_id=node+1, config_valid=1,
                  master=int(node == 0), left_valid=int(count > 1), right_valid=int(count > 1))
    for i in range(count):
        suffix = chr(97 + i)
        roll, pitch = struct.unpack_from("<ff", data, 256 + 256*i + 4 + 6*4)
        config[f"r_{suffix}"] = math.degrees(roll)
        config[f"p_{suffix}"] = math.degrees(pitch)
        config[f"v_{suffix}"] = 1
    return state, config


class LocalWorker(SerialWorker):
    def reply(self, request, kind, *fields):
        line = "\t".join(("@COFLY", str(request), kind, *map(str, fields)))
        self.emit("rx", (line + "\n").encode("ascii"))

    def command(self, view, node, sid, raw):
        self.emit("tx", raw)
        fields = raw.decode("ascii", errors="replace").split()
        if len(fields) < 3 or not fields[2].isdigit():
            return
        cmd, request = fields[:2], fields[2]
        data = snapshot(view, node, full=cmd[0] == "PARAM" or cmd == ["GCS", "SYNC"])
        if cmd == ["GCS", "CAPS"]:
            self.reply(request, "CAPS", "version=1", "imu=SIM", "imu_sampled=1", "airspeed=SIM",
                       "rotate=DISABLED", "radio=SIM", "calibration=DISABLED", "stream=1",
                       "flight_modes=MANUAL,STABILIZE", "virtual=1",
                       f"param_sync={2 if sync_enabled(data, node) else 0}")
        elif cmd == ["GCS", "SYNC"] and sync_enabled(data, node):
            extra = []
            if len(fields) != 3:
                key = fields[3]
                row = parameters(data, node).get(key)
                if (len(fields) != 5 or fields[4] not in ("0", "1") or not row or row[-3] != "SD"
                        or not profile_writable(data, node)):
                    self.reply(request, "ERROR", "SYNC_INVALID", key)
                    return
                enabled = fields[4] == "1"
                record = ("@sync" + ("+" if enabled else "-") + key).encode("ascii")
                status = change(view, sid, node, record, self.stopping) if len(record) < 64 else 3
                if status not in (0, 9):
                    self.reply(request, "ERROR", {7: "BUSY", 8: "PC_SAVE_FAILED", 10: "UNCONFIRMED",
                                                   11: "SYNC_FULL"}.get(status, "SYNC_INVALID"), key)
                    return
                data = snapshot(view, node, full=True)
                if enabled:
                    extra = ["name=" + key, "value=" + parameters(data, node)[key][2]]
            self.reply(request, "SYNC", *sync_fields(data, node, parameters(data, node)), *extra)
        elif cmd == ["GCS", "PING"]:
            self.reply(request, "PING", f"ms={(_uint(data, 8)*2) & 0xffffffff}")
        elif cmd == ["GCS", "TIMES"]:
            ms = (_uint(data, 8)*2) & 0xffffffff
            self.reply(request, "TIMES", f"ms={ms}", "hil_valid=1", f"airspeed_ms={ms}",
                       "rotate_ms=0", "left_ms=0", "right_ms=0", "parent_ms=0")
        elif cmd == ["PARAM", "READ"]:
            rows = parameters(data, node)
            failed = _uint(data, 28) & (1 << node)
            self.reply(request, "BEGIN", "COFLY_PARAMS", len(rows), "PC",
                       "PC_FAILED" if failed else "LOADED" if rows[SWITCH][2] == "1" else "RAM_ONLY")
            for row in rows.values():
                self.reply(request, "VALUE", *row)
            self.reply(request, "END", len(rows))
        elif cmd == ["PARAM", "SET"] and len(fields) == 5:
            key, value = fields[3:]
            row = parameters(data, node).get(key)
            if not row or row[-1] == "READ_ONLY":
                self.reply(request, "ERROR", "READ_ONLY", key)
                return
            record = f"{key}:{row[1]}={value}".encode("ascii")
            status = change(view, sid, node, record, self.stopping) if len(record) < 64 else 4
            if status in (0, 9):
                self.reply(request, "OK", key, row[1], value,
                           "RAM_ONLY" if status == 9 or key == SWITCH else "SAVED")
            else:
                self.reply(request, "ERROR", {4: "RANGE", 6: "INVALID_GROUP", 7: "BUSY",
                                               8: "PC_SAVE_FAILED", 10: "UNCONFIRMED"}.get(status, "INVALID"), key)
        else:
            self.reply(request, "ERROR", "UNSUPPORTED", fields[1])

    def run(self):
        kind, letter = local_port(self.port).groups()
        node = ord(letter) - 65
        try:
            with channel(kind) as view:
                sid = _uint(snapshot(view, node), 0)
                self.emit("connected")
                last, seq, next_sample, heartbeat = -1, 0, 0, 0
                while not self.stopping.is_set() and _uint(view, 0) == sid:
                    now = time.monotonic()
                    if now >= next_sample:
                        data = snapshot(view, node)
                        next_sample = now + .1
                        step = _uint(data, 8)
                        if last != step:
                            state, config = frames(data, node)
                            messages = [("DATA", state), ("CONFIG", config)]
                            if now >= heartbeat:
                                beat = {"ms": state["ms"]}
                                if sync_enabled(data, node):
                                    beat["param_rev"] = _uint(data, SYNC + SYNC_ROW + node*SYNC_STRIDE + 276)
                                    beat["cal_rev"] = 0  # No physical sensors in the virtual session.
                                messages.insert(0, ("HEARTBEAT", beat))
                                heartbeat = now + 1
                            for name, values in messages:
                                seq = (seq + 1) & 0xffffffff
                                self.reply(0, name, f"seq={seq}", *(f"{k}={v}" for k,v in values.items()))
                            last = step
                    try:
                        raw = self.commands.get(timeout=.015)
                    except queue.Empty:
                        continue
                    self.command(view, node, sid, raw)
        except (OSError, ValueError, KeyError, struct.error) as error:
            if not self.stopping.is_set():
                self.emit("error", str(error))
        finally:
            self.emit("closed")
