"""Replay X6 wire bytes through the ground station. Add --ui for the Tk integration test."""
from collections import Counter
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "ground_station"))
from protocol import ReplyFramer, parameter_from_fields
from station_protocol import decode_fields
from telemetry_monitor import STREAM_KINDS, TelemetryMonitor
from terminal_filter import AutomaticQueryFilter


def check_telemetry(exe):
    wire = subprocess.check_output([exe])
    framer = ReplyFramer()
    replies = []
    for i in range(0, len(wire), 19):
        replies.extend(framer.feed(wire[i:i+19]))
    assert len(replies) == len(wire.splitlines())
    by_id = [(rid, kind) for rid, kind, _ in replies]
    for pair in [(1, "CAPS"), (2, "BEGIN"), (2, "END"), (3, "PING"), (4, "PING"),
                 (5, "OK"), (6, "CONFIG"), (7, "CAPS"), (8, "CAPS")]:
        assert by_id.count(pair) == 1, pair
    assert b"USB_REQUIRED" in wire and b"LINE_TOO_LONG" in wire and b"SD_KEEP" not in wire
    listing = replies[by_id.index((2, "BEGIN"))+1:by_id.index((2, "END"))]
    assert len({parameter_from_fields(fields).name for rid, kind, fields in listing
                if (rid, kind) == (2, "VALUE")}) == 122
    assert all((k in [kind for _, kind, _ in listing]) for k in (*STREAM_KINDS, "PING"))
    stream = [(kind, decode_fields(kind, fields)) for rid, kind, fields in replies
              if not rid and kind in STREAM_KINDS]
    assert [v["seq"] for _, v in stream] == list(range(len(stream)))
    stats = [v for kind, v in stream if kind == "LINK"]
    assert [v["config_hz"] for v in stats[:10]] == [2] + 5*[1] + 4*[2]
    assert stats[-1]["stalls"] == 1 and stats[-1]["skipped"] >= 1
    first = Counter(kind for kind, v in stream if v["seq"] < 9)
    assert first == {"DATA": 5, "CONFIG": 2, "HEARTBEAT": 1, "LINK": 1}
    assert sum(kind == "DATA" and v["ms"] < 10000 for kind, v in stream) == 50

    monitor = TelemetryMonitor()
    assert monitor.online(0) is None and monitor.online(3.01) is False
    monitor = TelemetryMonitor()
    for kind, v in stream:
        if v["seq"] not in (2, 5, 6):
            assert monitor.accept(kind, v, 0)
    assert (monitor.lost, monitor.max_gap) == (3, 2)
    assert monitor.online(3) and not monitor.online(3.01)
    assert monitor.start_ping(17, 0.1) == 1
    monitor.complete_ping(16, 0.2)
    assert monitor.rtt_ms is None
    monitor.complete_ping(17, 0.3)
    assert monitor.rtt_ms == 200
    assert monitor.start_ping(18, 4) == 0 and monitor.expire_ping(5.5)
    assert monitor.start_ping(19, 6) == 1
    monitor.seq = 0xffffffff
    assert monitor.accept("DATA", {"seq": 0}, 7) and monitor.lost == 3
    assert not monitor.accept("DATA", {"seq": 0}, 7)
    mask = AutomaticQueryFilter()
    visible = b"".join(mask.feed("rx", wire[i:i+73]) for i in range(0, len(wire), 73))
    assert b"seq=" not in visible and b"USB_REQUIRED" in visible and b"\t6\tCONFIG" in visible
    print("OK complete-line USB/X6, triggered parameters, storage deadlines and retries, 5/2/1 Hz streams, recovery")
    return replies


def check_ui(replies):
    import tempfile
    import time
    import tkinter as tk
    from unittest.mock import MagicMock, patch
    import main
    with tempfile.TemporaryDirectory() as tmp, patch("parameter_view.list_ports.comports", return_value=[]):
        root = tk.Tk()
        root.withdraw()
        station = main.GroundStation(root, Path(tmp) / "settings.json")
        station.worker = MagicMock()
        station.connected = True
        station.auto_probe = False
        # Neither visiting a page nor reconnecting on it downloads the parameter table.
        for page in ("参数", "遥控器", "飞行"):
            station.show_page(page)
            station._station_tick()
            assert station.pending is None
        assert not any(c.args[0].startswith(b"PARAM READ ") for c in station.worker.send.call_args_list)
        station._request("CAPS", automatic=True)
        dropped = False
        data_while_reading = 0
        for reply in replies:
            rid, kind, fields = reply
            if (rid, kind) == (2, "BEGIN"):
                station.show_page("参数")
                station.parameter_read.invoke()
                assert station.pending["kind"] == "READ"
                station.show_page("飞行")
            if (rid, kind) == (5, "OK"):
                assert not station.pending and len(station.parameters) == 122
                station.request_id = 4
                station._start_request("SET", "value_10", 2)
            if kind == "CONFIG" and not rid and not dropped:
                dropped = True
                continue
            station._handle_reply(reply)
            if kind == "DATA" and station.pending:
                data_while_reading += 1
        assert station.caps["stream"] == "1" and station.monitor.lost == 1
        assert data_while_reading > 15 and station.configuration["count"] == 3 and station.data
        assert not station.pending and station.parameters["value_10"].value == 2
        station._station_tick()
        assert station.link_summary.get() and "在线" in station.heartbeat_label.get()
        # Neither a timeout nor a later acknowledgement may retransmit a write.
        station._start_request("SET", "value_10", 3)
        unconfirmed = station.pending["id"]
        station.pending["deadline"] = time.monotonic() - 1
        station._poll()
        assert station.pending is None and "未确认" in station.status.get()
        station._handle_reply((unconfirmed, "OK", ["value_10", "float", "3", "RAM_ONLY"]))
        station._station_tick()
        sent = [call.args[0] for call in station.worker.send.call_args_list]
        assert sent.count(f"PARAM SET {unconfirmed} value_10 3\n".encode()) == 1
        assert station.parameters["value_10"].value == 2
        assert sum(command.startswith(b"PARAM READ ") for command in sent) == 1
        assert not any(command.startswith((b"GCS DATA ", b"GCS CONFIG ")) for command in sent)
        # Successful saves must not silently trigger a full read either.
        station.show_page("参数")
        station._start_request("RESET_SD")
        station._handle_reply((station.pending["id"], "RESET_SD", ["100", "SAVED"]))
        assert station.pending is None and not station.parameters
        station._request("RC_SAVE", *(["1000", "2000", "1500", "1"] * 4))
        with patch.object(main.messagebox, "showinfo") as saved:
            station._handle_reply((station.gcs_pending["id"], "RC_SAVE", ["status=SAVED"]))
            saved.assert_called_once()
        station._station_tick()
        assert station.pending is None and not station.parameters
        assert sum(c.args[0].startswith(b"PARAM READ ") for c in station.worker.send.call_args_list) == 1
        station.monitor.heartbeat -= 4
        station._monitor_tick(time.monotonic())
        assert "超时" in station.heartbeat_label.get() and station.connected and station.data
        station.events.put((station.connection_id, "error", "simulated port loss"))
        station._poll()
        assert not station.connected and not station.data and not station.monitor.received
        assert "serial_error" in station.event_path.read_text(encoding="utf-8")
        # The old request protocol must still be usable with non-stream firmware.
        station.worker = MagicMock()
        station.connected = True
        station.auto_probe = False
        station.caps = {"version": "1", "stream": "1"}
        for page in ("参数", "遥控器"):
            station.show_page(page)
            station._station_tick()
            assert station.pending is None and not station.parameters
        assert not any(c.args[0].startswith(b"PARAM READ ") for c in station.worker.send.call_args_list)
        station.show_page("飞行")
        station.caps = {"version": "1"}
        station._station_tick()
        assert station.gcs_pending["verb"] == "DATA"
        data = next(f for _, k, f in replies if k == "DATA")
        station._handle_reply((station.gcs_pending["id"], "DATA",
                               [f for f in data if not f.startswith("seq=")]))
        assert station.gcs_pending["verb"] == "CONFIG"
        station.close()
    print("OK Tk: manual-only parameter refresh, lost CONFIG, live data, heartbeat, reconnect and legacy polling")


if __name__ == "__main__":
    frames = check_telemetry(HERE.parents[1] / "build/rtos_replay/telemetry.exe")
    if "--ui" in sys.argv:
        check_ui(frames)
