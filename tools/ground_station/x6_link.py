"""One connection, passive detection of legacy text or X6 v2 frames."""
from collections import deque
import struct
import time

if __package__:
    from . import x6_protocol as x
    from .protocol import ReplyFramer, validate_edit
else:
    import x6_protocol as x
    from protocol import ReplyFramer, validate_edit


class RadioLink:
    def __init__(self, write, folder=x.CACHE, *, query_tuning=True):
        self.query_tuning = query_tuning
        self.write, self.folder = write, folder
        self.mode, self.schema = None, None
        self.text, self.buf = ReplyFramer(), bytearray()
        self.pending, self.errors = deque(), []
        self.started = time.monotonic()
        self.discard = False
        self.bad = 0
        self.tuning, self.revision = [], None
        self.read, self.last_read = None, None
        self.parameters = {}
        self.table_schema = None
        self.last_heartbeat = None
        self.boot_changed = False
        self.revision_heartbeat = False
        self.writes = {}

    def has_cached_definitions(self):
        return self.mode == "binary" and bool(x.load_cache(self.folder, self.schema))

    def send(self, command):
        if self.mode is None:
            # Only a read-only probe can wait for the first valid packet.
            # Never send an old write when the radio starts responding again.
            if command.startswith(b"GCS CAPS "):
                self.pending.clear()
                self.pending.append(command)
            else:
                tokens = command.split()
                ident = int(tokens[2]) if len(tokens) > 2 and tokens[2].isdigit() and len(tokens[2]) <= 10 else 0
                self.errors.append((ident, "ERROR", ["X6_OFFLINE", "等待飞控识别完成后重试"]))
            return
        if self.mode == "text":
            self.write(command)
            return
        ident = 0
        try:
            args = command.decode("ascii").split()
            verb = " ".join(args[:2])
            ident = int(args[2]) if len(args)>2 else 0xfffffffc
            if not 0 < ident < 2**32:
                raise ValueError("请求编号超出范围")
            if verb == "GCS PING":
                flags = int(args[3]) | (2 if self.revision_heartbeat else 0)
                packet = x.pack(x.PING, ident, bytes([flags]))
            elif verb == "PARAM READ":
                self.read = x.Snapshot(ident, self.folder, self.schema)
                packet = self.read.request()
            elif verb == "PARAM SET":
                if self.table_schema != self.schema or args[3] not in self.parameters:
                    raise ValueError("请先刷新当前固件参数表")
                index, p = self.parameters[args[3]]
                value = validate_edit(p, args[4])
                packet = x.pack(x.SET, ident, struct.pack("<IH" + ("i" if p.dtype == "int" else "f"),
                                                          self.table_schema, index, value))
                self.writes = {ident: (index, p)}
            else:
                payload = b"".join(bytes([len(s)]) + s.encode("ascii") for s in args[3:])
                packet = x.pack(x.COMMANDS[verb], ident, payload)
            self.write(packet)
        except (KeyError, ValueError, IndexError, OverflowError, struct.error) as exc:
            self.errors.append((ident, "ERROR", ["X6_COMMAND", str(exc)]))

    def select(self, mode):
        self.mode = mode
        if mode == "binary" and self.query_tuning:
            self.write(b"\0")  # discard any partial uplink command from an earlier connection
        while self.pending:
            self.send(self.pending.popleft())

    def tick(self):
        now = time.monotonic()
        if not self.mode and self.pending and now - self.started > 1.2:
            # Legacy non-streaming firmware requires a read-only CAPS probe.
            if self.pending[0].startswith(b"GCS CAPS "):
                self.write(self.pending.popleft())
            self.started = now
        r = self.read
        if r and now - r.last > (0.45 if r.end else 1.0):
            missing = r.missing()
            if missing is not None:
                tries = r.retries.get(missing, 0)
                if tries >= 3 or len(r.retries) >= 12:
                    self.read = None
                    self.errors.append((r.id, "ERROR", ["INCOMPLETE", "参数补包失败，请重新刷新"]))
                else:
                    r.retries[missing] = tries + 1
                    self.write(x.pack(x.REPEAT, r.id, struct.pack("<H", missing)))
                    r.last = now
        errors, self.errors = self.errors, []
        return errors

    def feed(self, data):
        if self.mode == "text":
            return self.text.feed(data)
        replies = []
        for b in data:
            if b:
                if len(self.buf) >= 1536:
                    self.discard = True
                elif not self.discard:
                    self.buf.append(b)
                continue
            frame, self.buf = self.buf, bytearray()
            if self.discard or not frame:
                self.discard = False
                continue
            try:
                kind, ident, body = x.unpack(frame)
                if self.mode is None:
                    self.select("binary")
                replies.extend(self.decode(kind, ident, body))
            except (ValueError, IndexError, KeyError, OverflowError, struct.error):
                if self.mode:
                    self.bad += 1
        if not self.mode:
            legacy = self.text.feed(data)
            if legacy:
                self.select("text")
                return legacy
        return replies

    def decode(self, kind, ident, body):
        stream = kind in (x.HEARTBEAT, x.LINK, x.DATA, x.CONFIG)
        if kind == x.HEARTBEAT:
            if len(body) not in (8, 16):
                raise ValueError("心跳长度无效")
            ms, node, locked, revision = struct.unpack_from("<IBBH", body)
            if self.last_heartbeat is not None and (ms - self.last_heartbeat) % 2**32 >= 2**31:
                self.schema = self.table_schema = self.revision = None
                self.read = None
                self.writes.clear()
                self.boot_changed = True
                self.revision_heartbeat = False
                self.parameters, self.tuning = {}, []
            self.last_heartbeat = ms
            if self.query_tuning and self.revision != revision:
                self.write(x.pack(x.TUNING, 0xfffffffd))
            label, values = "HEARTBEAT", x.fields(ms=ms, aircraft_id=node, locked=locked)
            if len(body) == 16:
                param_rev, cal_rev = struct.unpack_from("<II", body, 8)
                values.extend(x.fields(param_rev=param_rev, cal_rev=cal_rev))
        elif kind in (x.DATA, x.CONFIG, x.DATA_REPLY, x.CONFIG_REPLY):
            label, values = x.sample(kind, body, self.tuning)
        elif kind == x.LINK:
            ms, low, data, config, link, stalls, skipped = struct.unpack("<IBHHHII", body)
            if (low, data, config, link) not in ((0,100,100,200), (1,400,400,800)):
                raise ValueError("未知发布周期")
            label, values = "LINK", x.fields(ms=ms, low=low, data_hz=1000/data, config_hz=1000/config,
                                             link_hz=1000/link, stalls=stalls, skipped=skipped)
        elif kind == x.PING:
            label, values = "PING", x.fields(ms=struct.unpack("<I", body)[0])
        elif kind == x.TUNING:
            self.tuning = x.tuning_fields(body)
            self.revision, = struct.unpack_from("<H", body)
            return []
        elif kind == x.RESPONSE:
            schema, = struct.unpack_from("<I", body)
            label, pos = x.string(body, 4)
            values = []
            while pos < len(body):
                field, pos = x.string(body, pos)
                values.append(field)
            self.schema = schema
            if label == "CAPS":
                self.revision_heartbeat = "rev_heartbeat=1" in values
                values.extend(x.fields(wire=2, schema=f"{schema:08x}"))
            if label == "ERROR":
                if self.read and ident == self.read.id:
                    self.read = None
                self.writes.pop(ident, None)
        elif kind == x.STORAGE:
            medium, saved = struct.unpack("<BB", body)
            label, values = "STORAGE", [("SD","EEPROM")[medium], ("FAILED","SAVED")[saved]]
        elif kind == x.LOG_ERROR:
            node, number = struct.unpack("<BH", body)
            if ident or node > 7 or not 1 <= number <= 999:
                raise ValueError("日志告警字段无效")
            label, values = "LOG_ERROR", [str(node), str(number)]
        elif kind == x.ACK:
            if ident not in self.writes:
                return []
            index, p = self.writes.pop(ident)
            actual, value, state = struct.unpack("<H" + ("i" if p.dtype == "int" else "f") + "B", body)
            if index != actual or self.schema != self.table_schema:
                raise ValueError("参数写入确认编号错误")
            label, values = "OK", [p.name, p.dtype, str(value), ("PENDING","SAVED","RAM_ONLY")[state]]
        elif kind in (x.BEGIN, x.DEFINITION, x.BATCH, x.END):
            r = self.read
            if not r or r.id != ident:
                return []
            try:
                r.accept(kind, body)
                replies = []
                if r.header and not r.started:
                    r.started = True
                    replies.append((ident, "BEGIN", r.header))
                if r.missing() is None:
                    self.parameters, result = r.finish()
                    self.last_read, self.read = r, None
                    self.table_schema = self.schema = r.schema
                    replies.extend(result)
                else:
                    replies.append((ident, "PROGRESS", [str(len(r.values))]))
                return replies
            except (ValueError, KeyError, IndexError, struct.error) as exc:
                self.read = None
                return [(ident, "ERROR", ["INCOMPLETE", str(exc)])]
        else:
            return []
        if stream:
            values.extend(x.fields(seq=ident))
            ident = 0
        return [(ident, label, values)]
