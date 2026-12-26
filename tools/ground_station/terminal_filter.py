"""Hide successful automatic queries without changing protocol or raw recording."""
from collections import OrderedDict

from protocol import MAX_REPLY_LINE, parse_reply
from telemetry_monitor import STREAM_KINDS


class AutomaticQueryFilter:
    def __init__(self):
        self.requests = OrderedDict()
        self.line = bytearray()
        self.passthrough = False

    def register(self, request_id, verb):
        self.requests[request_id] = verb
        # Retain a few timed-out IDs for late replies, with a fixed memory bound.
        while len(self.requests) > 256:
            self.requests.popitem(last=False)

    def feed(self, kind, payload):
        if kind == "tx":
            parts = payload.split()
            if (len(parts) == 3 and parts[:2] == [b"PARAM", b"READ"] and parts[2].isdigit()
                    and len(parts[2]) <= 10 and self.requests.get(int(parts[2])) == "READ"):
                return b""
            if len(parts) >= 3 and parts[0] == b"SD" and parts[2].isdigit() and self.requests.get(int(parts[2])) == "SD":
                return b""
            if (len(parts) == 3 or (len(parts) == 4 and parts[1] == b"PING")) and parts[0] == b"GCS" and parts[2].isdigit():
                verb = self.requests.get(int(parts[2]))
                if verb and parts[1] == verb.encode("ascii"):
                    return b""
            return payload

        visible = bytearray()
        prefix = b"@COFLY\t"
        for byte in payload:
            if self.passthrough:
                visible.append(byte)
                if byte == 10:
                    self.passthrough = False
                continue
            self.line.append(byte)
            if byte == 10:
                reply = parse_reply(bytes(self.line).rstrip(b"\r\n"))
                if reply and reply[0] == 0 and reply[1] in STREAM_KINDS and any(
                        f.startswith("seq=") for f in reply[2]):
                    pass  # raw recording still receives these bytes
                elif reply and self.requests.get(reply[0]) == "READ" and reply[1] in ("BEGIN", "VALUE", "END"):
                    if reply[1] == "END":
                        del self.requests[reply[0]]
                elif reply and (self.requests.get(reply[0]) == reply[1] or
                              (self.requests.get(reply[0]) == "SD" and reply[1].startswith("SD_"))):
                    # Keep SD IDs briefly: retransmissions may have late duplicates.
                    if self.requests.get(reply[0]) != "SD":
                        del self.requests[reply[0]]
                else:
                    visible.extend(self.line)
                self.line.clear()
            elif ((len(self.line) <= len(prefix) and not prefix.startswith(self.line))
                  or len(self.line) > MAX_REPLY_LINE):
                # Ordinary debug bytes are displayed immediately, including
                # partial UTF-8 characters; only possible protocol lines wait.
                visible.extend(self.line)
                self.line.clear()
                self.passthrough = True
        return bytes(visible)
