"""X6 v2. Keep transport and parameter schemas independent of the Tk UI."""
from binascii import crc_hqx, crc32
import os
from pathlib import Path
import struct
import time

if __package__:
    from .protocol import parameter_from_fields
else:
    from protocol import parameter_from_fields

HEARTBEAT, DATA, CONFIG, LINK, PING, TUNING, DATA_REPLY, CONFIG_REPLY = range(1, 9)
READ, BEGIN, DEFINITION, BATCH, END, REPEAT, SET, ACK, STORAGE, RESPONSE = range(10, 20)
LOG_ERROR = 20
COMMANDS = {verb: 32 + i for i, verb in enumerate((
    "GCS CAPS", "GCS TIMES", "GCS CALIBRATE", "GCS CAL_STATUS", "GCS SENSOR_SET",
    "GCS RC_MAP", "GCS RC_SAVE", "GCS REBOOT", "PARAM RESET_SD", "PARAM HELP", "GCS SYNC"))}
COMMANDS.update({"GCS DATA": DATA, "GCS CONFIG": CONFIG})
CACHE = Path(os.getenv("LOCALAPPDATA", Path.home())) / "CoFly" / "parameter_cache" / "v2"
HEADER = struct.Struct("<BBHI")
BATCH_SIZE = 10
LEGACY_BATCH_SIZE = 15  # Earlier X6 v2 firmware, same schema and frame format.


def pack(kind, request, payload=b""):
    raw = HEADER.pack(2, kind, len(payload), request) + payload
    raw += struct.pack("<H", crc_hqx(raw, 0xffff))
    out = bytearray(1)
    code = 0
    for b in raw:
        if b:
            out.append(b)
        if not b or len(out) - code == 255:
            out[code] = len(out) - code
            code = len(out)
            out.append(0)
    out[code] = len(out) - code
    out.append(0)
    if len(out) > 768:
        raise ValueError("X6 命令过长")
    return bytes(out)


def unpack(frame):
    raw = bytearray()
    i = 0
    while i < len(frame):
        code = frame[i]
        if not code or i + code > len(frame):
            raise ValueError("COBS")
        raw.extend(frame[i + 1:i + code])
        i += code
        if code != 255 and i < len(frame):
            raw.append(0)
    version, kind, size, ident = HEADER.unpack_from(raw)
    if (version != 2 or len(raw) != size + 10
            or crc_hqx(raw[:-2], 0xffff) != int.from_bytes(raw[-2:], "little")):
        raise ValueError("帧长度、版本或 CRC 错误")
    return kind, ident, bytes(raw[8:-2])


def string(data, pos):
    end = pos + 1 + data[pos]
    if end > len(data):
        raise ValueError("字符串截断")
    return data[pos + 1:end].decode("utf8"), end


def definition(data, expected):
    index, flags = struct.unpack_from("<HB", data)
    if index != expected or flags & ~15:
        raise ValueError("参数编号或标志错误")
    dtype = "int" if flags & 1 else "float"
    fmt = "<i" if flags & 1 else "<f"
    low, high = struct.unpack_from(fmt + fmt[1], data, 3)
    name, pos = string(data, 11)
    group, pos = string(data, pos)
    desc, pos = string(data, pos)
    if pos != len(data):
        raise ValueError("参数定义长度错误")
    return [name, dtype, None, str(low), str(high), group, desc,
            "EEPROM" if flags & 2 else "SD", "REBOOT" if flags & 4 else "IMMEDIATE",
            "READ_ONLY" if flags & 8 else "EDITABLE"]


def load_cache(folder, schema):
    if schema is None:
        return []
    try:
        path = folder / f"{schema:08x}.txt"
        if path.stat().st_size > 1024 * 1024:
            return []
        rows = [bytes.fromhex(line) for line in path.read_text("ascii").splitlines()]
        if len(rows) <= 512 and crc32(b"".join(rows)) == schema:
            for i, row in enumerate(rows):
                definition(row, i)
            return rows
    except (OSError, ValueError, IndexError, struct.error):
        pass
    return []


class Snapshot:
    """Stage a complete, verified snapshot. Retry only missing blocks of this ID."""
    def __init__(self, ident, folder, schema):
        self.id, self.folder = ident, folder
        self.schema = schema
        self.defs = load_cache(folder, schema)
        self.want_cache = bool(self.defs)
        self.metadata, self.values, self.retries = {}, {}, {}
        self.header = self.end = None
        self.last = time.monotonic()
        self.cached = None
        self.batch_size = None
        self.count = 0
        self.started = False

    def request(self):
        return pack(READ, self.id, struct.pack("<I", self.schema) if self.want_cache else b"")

    def accept(self, kind, body):
        self.last = time.monotonic()
        if kind == BEGIN:
            schema, count, cached, ready, matched, defaults, skipped, limit = struct.unpack_from("<IHBBHHHB", body)
            state, pos = string(body, 15)
            if pos != len(body) or not 1 <= count <= 512 or cached > 1 or ready > 1:
                raise ValueError("参数表头无效")
            if cached and (schema != self.schema or len(self.defs) != count):
                raise ValueError("缓存版本不匹配")
            self.schema, self.count, self.cached = schema, count, bool(cached)
            self.header = ["COFLY_PARAMS", str(count), "SD_READY" if ready else "NO_SD",
                           state, str(matched), str(defaults), str(skipped), str(limit)]
        elif kind == DEFINITION:
            index, = struct.unpack_from("<H", body)
            if index >= 512 or self.cached:
                raise ValueError("定义编号错误")
            definition(body[:-4], index)
            self.metadata[index] = body[:-4]
            self.values[index] = body[-4:]
        elif kind == BATCH:
            index, = struct.unpack_from("<H", body)
            n = (len(body) - 2) // 4
            # BEGIN does not announce the batch size. Check both possible strides
            # until a frame identifies one, including when the first packet was lost.
            sizes = [size for size in (BATCH_SIZE, LEGACY_BATCH_SIZE)
                     if self.batch_size in (None, size) and index % size == 0
                     and n == min(size, len(self.defs) - index)]
            if (not self.want_cache or self.cached is False or n < 1
                    or len(body) != 2 + n * 4 or not sizes):
                raise ValueError("批量参数边界错误")
            if len(sizes) == 1:
                self.batch_size = sizes[0]
            for i in range(n):
                self.values[index + i] = body[2+4*i:6+4*i]
        elif kind == END:
            self.end = struct.unpack("<HI", body)

    def missing(self):
        if not self.header:
            return 0xfffe
        if not self.end:
            return 0xffff
        for i in range(0, self.count, (self.batch_size or 1) if self.cached else 1):
            if i not in self.values or (not self.cached and i not in self.metadata):
                return i
        return None

    def finish(self):
        rows = self.defs if self.cached else [self.metadata[i] for i in range(self.count)]
        if crc32(b"".join(rows)) != self.schema:
            raise ValueError("参数定义 CRC 不匹配")
        if self.end != (self.count, crc32(b"".join(self.values[i] for i in range(self.count)))):
            raise ValueError("整表数值 CRC 不匹配")
        parameters, replies = {}, []
        for i, row in enumerate(rows):
            fields = definition(row, i)
            fields[2] = str(struct.unpack("<i" if fields[1] == "int" else "<f", self.values[i])[0])
            p = parameter_from_fields(fields)
            if p.name in parameters:
                raise ValueError("参数名重复")
            parameters[p.name] = (i, p)
            replies.append((self.id, "VALUE", fields))
        if not self.cached:
            try:
                self.folder.mkdir(parents=True, exist_ok=True)
                path = self.folder / f"{self.schema:08x}.txt"
                temp = path.with_suffix(f".{os.getpid()}.tmp")
                temp.write_text("".join(row.hex()+"\n" for row in rows), "ascii")
                temp.replace(path)
            except OSError:
                pass  # A read-only cache directory doesn't invalidate a verified table.
        replies.append((self.id, "END", [str(self.count)]))
        return parameters, replies


def fields(**values):
    return [f"{k}={v}" for k, v in values.items()]


def sample(kind, body, tuning):
    if kind in (DATA, DATA_REPLY):
        stamp, *rest = struct.unpack("<I10f8HBB", body)
        keys = "roll pitch yaw gx gy gz ax ay az airspeed".split()
        mode, bits = rest[-2:]
        if mode > 1:
            raise ValueError("模式未知")
        return "DATA", (fields(ms=stamp, mode=("MANUAL", "STABILIZE")[mode], locked=bits & 1,
                               radio_valid=(bits>>1)&1, sd_param_save=(bits>>2)&1,
                               airspeed_valid=(bits>>3)&1, binary=2) +
                        fields(**dict(zip(keys, rest[:10]))) +
                        fields(**{f"rc{i+1}": v for i, v in enumerate(rest[10:18])}) + tuning)
    stamp, count, local, flags, valid = struct.unpack_from("<IBBBB", body)
    if count not in (1, 3, 5, 7) or local > count:
        raise ValueError("构型错误")
    result = fields(ms=stamp, count=count, aircraft_id=local, master=int(local == 1),
                    config_valid=flags&1, left_valid=(flags>>1)&1, right_valid=(flags>>2)&1, binary=2)
    pos = 8
    for i in range(2, count+1):
        if local > 1 and (i <= local or i % 2 != local % 2):
            continue
        roll, pitch = struct.unpack_from("<ff", body, pos)
        pos += 8
        key = chr(96+i)
        result.extend((f"r_{key}={roll}", f"p_{key}={pitch}", f"v_{key}={(valid>>(i-1))&1}"))
    if pos != len(body):
        raise ValueError("构型长度错误")
    return "CONFIG", result


def tuning_fields(body):
    result, pos = [], 2
    for ch in range(5, 9):
        state = body[pos]
        pos += 1
        levels = 0
        if state < 2:
            value = ("OFF", "INVALID")[state]
        elif state <= 3:
            name, pos = string(body, pos)
            low, high, current, levels = struct.unpack_from("<fffH", body, pos)
            pos += 14
            value = f"{name},{low},{high},{current},{state-2}"
        else:
            raise ValueError("映射状态错误")
        result.extend((f"tune{ch}={value}", f"levels{ch}={levels}"))
    if pos != len(body):
        raise ValueError("映射长度错误")
    return result
