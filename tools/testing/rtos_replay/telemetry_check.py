"""Replay X6 wire bytes through the ground station. Add --ui for the Tk integration test."""
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "ground_station"))
import tempfile
from protocol import parameter_from_fields
from x6_link import RadioLink
import x6_protocol as x6
from station_protocol import decode_fields
from telemetry_monitor import STREAM_KINDS, TelemetryMonitor
from terminal_filter import AutomaticQueryFilter


def check_telemetry(exe):
    wire = subprocess.check_output([exe])
    replies = []
    with tempfile.TemporaryDirectory() as cache:
        outbound = []
        radio = RadioLink(outbound.append, Path(cache), query_tuning=False)
        radio.select("binary")
        radio.send(b"GCS PING 90 0\n")
        assert x6.unpack(outbound[-1][:-1]) == (x6.PING, 90, b"\x00")
        radio.send(b"PARAM READ 2\n")
        for i in range(0, len(wire), 19):
            for message in radio.feed(wire[i:i+19]):
                if message[:2] == (2, "END"):
                    radio.send(b"PARAM SET 5 value_10 2\n")
                if message[1] != "PROGRESS":
                    replies.append(message)
        assert radio.bad == 0 and not radio.buf
        radio.send(b"GCS PING 91 1\n")
        assert x6.unpack(outbound[-1][:-1]) == (x6.PING, 91, b"\x03")
    by_id = [(rid, kind) for rid, kind, _ in replies]
    times = decode_fields("TIMES", replies[by_id.index((9, "TIMES"))][2])
    caps = decode_fields("CAPS", replies[by_id.index((1, "CAPS"))][2])
    assert caps["git_commit"] == "0123456789abcdef0123456789abcdef01234567"
    if caps.get("gps") == "M8N":
        assert caps["gps_module"] == "CUAV_NEO_V2"
        from sensor_panel import gps_diagnostics, sensor_states
        def state(**gps):
            return sensor_states(caps, dict(times, **gps), {}, {})["GPS"][0]
        assert state() == "等待数据"
        assert state(gps_frames=12) == "通讯中断"
        assert state(gps_online=1) == "等待定位"
        assert state(gps_online=1, gps_fix=3) == "质量不足"
        assert state(gps_online=1, gps_fix=3, gps_valid=1) == "定位有效"
        zero = gps_diagnostics(dict(times, gps_online=1, gps_frames=653, gps_cfg=1, gps_sv=0, gps_fix=0))
        assert "653 帧" in zero and "配置已确认" in zero and "没有卫星参与解算" in zero
        assert "纬度" not in zero and not gps_diagnostics({})
        assert "TX7" in gps_diagnostics(dict(times, gps_online=1, gps_cfg=0))
        assert "纬度" not in gps_diagnostics(dict(times, gps_valid=1, gps_online=0))
    for pair in [(1, "CAPS"), (2, "BEGIN"), (2, "END"), (3, "PING"), (4, "PING"),
                 (5, "OK"), (6, "CONFIG"), (7, "CAPS"), (8, "CAPS")]:
        assert by_id.count(pair) == 1, pair
    assert (77, "ERROR") in by_id and (55, "OK") not in by_id and b"SD_KEEP" not in wire
    listing = replies[by_id.index((2, "BEGIN"))+1:by_id.index((2, "END"))]
    assert len({parameter_from_fields(fields).name for rid, kind, fields in listing
                if (rid, kind) == (2, "VALUE")}) == 122
    assert all((k in [kind for _, kind, _ in listing]) for k in (*STREAM_KINDS, "PING"))
    stream = [(kind, decode_fields(kind, fields)) for rid, kind, fields in replies
              if not rid and kind in STREAM_KINDS]
    assert [v["seq"] for _, v in stream] == list(range(len(stream)))
    beats = [v for kind, v in stream if kind == "HEARTBEAT"]
    assert "param_rev" not in beats[0]  # before the negotiated PING
    extended = [v for v in beats if "param_rev" in v]
    assert {v["param_rev"] for v in extended} == {0, 1}
    assert {v["cal_rev"] for v in extended} == {0, 1, 2, 3}
    assert all(v["cal_rev"] == 1 for v in extended if 3100 <= v["ms"] < 5100)
    stats = [v for kind, v in stream if kind == "LINK"]
    assert {v["config_hz"] for v in stats} == {2.5, 10} and stats[-1]["config_hz"] == 10
    assert stats[-1]["stalls"] == 1 and stats[-1]["skipped"] >= 1
    # The congestion hint expires during the read. Both conditions share
    # one low-bandwidth mode, so it must stay active through the last VALUE.
    during = [(kind, decode_fields(kind, fields)) for rid, kind, fields in listing
              if not rid and kind in STREAM_KINDS]
    assert all(v["config_hz"] == 2.5 for kind, v in during if kind == "LINK")
    for kind, target in (("HEARTBEAT", 1000), ("DATA", 400), ("CONFIG", 400), ("LINK", 800)):
        stamps = [v["ms"] for k, v in during if k == kind]
        assert len(stamps) >= 4 and all(abs(b-a-target) < 100 for a,b in zip(stamps, stamps[1:]))
    for kind, target in (("DATA", 100), ("CONFIG", 100), ("LINK", 200)):
        normal = [v["ms"] for k, v in stream if k == kind and 12000 <= v["ms"] < 15500]
        assert len(normal) >= 6 and all(abs(b-a-target) < 35 for a,b in zip(normal, normal[1:]))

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
    wire = "".join("@COFLY\t%d\t%s\t%s\n" % (i, k, "\t".join(f))
                   for i, k, f in replies).encode()
    visible = b"".join(mask.feed("rx", wire[i:i+73]) for i in range(0, len(wire), 73))
    assert b"seq=" not in visible and b"SYNTAX" in visible and b"\t6\tCONFIG" in visible
    print("OK USB text / X6 binary, triggered parameters, storage deadlines and retries, 10/2.5 Hz X6 CONFIG, recovery")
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
        # A queried GPS snapshot is informational, never a calibration target.
        caps = decode_fields("CAPS", next(f for r, k, f in replies if r == 1 and k == "CAPS"))
        if caps.get("gps") == "M8N":
            times = decode_fields("TIMES", next(f for r, k, f in replies if r == 9 and k == "TIMES"))
            station.caps = caps
            station.sensors.tree.selection_set("GPS")
            assert station.sensors.tree.item("GPS", "values")[1:3] == ("CUAV NEO V2", "Serial7")
            station.sensors.receive(dict(times, gps_online=1, gps_valid=1, gps_fix=3,
                                         gps_sv=11, gps_lat_e7=345678912, gps_lon_e7=-1081234567))
            assert not station.sensors.available("GPS")
            assert "-108.1234567" in station.sensors.note.get()
            station.show_page("校准")
            station.monitor.next_ping = time.monotonic() + 30
            times_fields = next(f for r, k, f in replies if r == 9 and k == "TIMES")
            for i in range(2):
                if i:
                    assert not station.sensors.refresh_button.instate(("disabled",))
                    station.sensors.refresh_button.invoke()
                    station.sensors.refresh_button.invoke()
                assert station.sensors.pending and station.sensors.button.instate(("disabled",))
                station._station_tick()
                assert station.gcs_pending["verb"] == "TIMES"
                station._handle_reply((station.gcs_pending["id"], "TIMES", times_fields))
                assert not station.sensors.pending and not station.gcs_pending
            sent = [c.args[0] for c in station.worker.send.call_args_list]
            assert len(sent) == 2 and all(cmd.startswith(b"GCS TIMES ") for cmd in sent)
            # Idle heartbeats, wrap, coalescing and a change during an outstanding query.
            def revision(cal):
                station._observe_revisions(dict(param_rev=0, cal_rev=cal))
                station._station_tick()

            revision(0xffffffff)
            revision(0xffffffff)
            assert not station.gcs_pending and not station.sensors.pending
            revision(0)
            first = station.gcs_pending["id"]
            for value in (0, 1, 2, 2):
                revision(value)
            assert station.sensors.pending and station.gcs_pending["id"] == first
            station._handle_reply((first, "TIMES", times_fields))
            revision(2)
            second = station.gcs_pending["id"]
            assert second != first
            station._handle_reply((second, "TIMES", times_fields))
            revision(2)
            assert station.sensors.selected() == "GPS" and not station.gcs_pending
            assert station.worker.send.call_count == 4
            station.show_page("飞行")
            revision(3)
            assert not station.gcs_pending and not station.sensors.pending
            station.param_rev = station.cal_rev = None
            station.request_id = 0
            station.worker.send.reset_mock()
            station.sensors.receive(dict(times, gps_frames=12))
            assert "-108.1234567" not in station.sensors.note.get()
            station.sensors.tree.selection_set("IMU")
            station.caps = {}
        # Page changes alone never issue READ. The initial CAPS queues one refresh.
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
                assert station.refresh_pending
                station.monitor.next_ping = time.monotonic() + 5
                station._station_tick()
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
            if kind == "DATA" and station.pending and station.pending["kind"] == "READ":
                data_while_reading += 1
        assert station.caps["stream"] == "1" and station.monitor.lost == 1
        assert station.firmware_commit.get() == "0123456789abcdef0123456789abcdef01234567"
        assert data_while_reading >= 1 and station.configuration["count"] == 3 and station.data
        # Each confirmed change queues one read. Publish only at END.
        def complete_refresh():
            station._station_tick()
            assert station.pending["kind"] == "READ" and not station.refresh_pending
            rid = station.pending["id"]
            for previous_id, kind, fields in replies:
                if previous_id == 2 and kind in ("BEGIN", "VALUE", "END"):
                    if kind == "VALUE" and fields[0] == "value_10":
                        fields = list(fields)
                        fields[2] = "2"  # The earlier SET was accepted after the first listing.
                    station._handle_reply((rid, kind, fields))
            assert not station.pending and not station.parameters_stale
            assert len(station.parameters) == 122 and station.read_bar["value"] == 100

        assert not station.pending and station.parameters["value_10"].value == 2
        assert station.refresh_pending and station.param_rev == 1 and station.cal_rev == 3
        complete_refresh()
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
        assert sum(command.startswith(b"PARAM READ ") for command in sent) == 2
        assert not any(command.startswith((b"GCS DATA ", b"GCS CONFIG ")) for command in sent)
        station.show_page("参数")
        station._start_request("RESET_SD")
        station._handle_reply((station.pending["id"], "RESET_SD", ["100", "SAVED"]))
        assert station.pending is None and station.parameters_stale
        complete_refresh()
        station._request("RC_SAVE", *(["1000", "2000", "1500", "1"] * 4))
        with patch.object(main.messagebox, "showinfo") as saved:
            station._handle_reply((station.gcs_pending["id"], "RC_SAVE", ["status=SAVED"]))
            saved.assert_called_once()
        complete_refresh()
        station._calibration_result(dict(sensor="IMU", status="APPLIED", progress=100, storage="PENDING"))
        complete_refresh()
        assert sum(c.args[0].startswith(b"PARAM READ ") for c in station.worker.send.call_args_list) == 5
        station.monitor.heartbeat -= 4
        station._monitor_tick(time.monotonic())
        assert "超时" in station.heartbeat_label.get() and station.connected and station.data
        station.events.put((station.connection_id, "error", "simulated port loss"))
        station._poll()
        assert not station.connected and station.reconnecting and station.data
        assert len(station.parameters) == 122 and station.parameters_stale
        station.toggle_connection()
        assert not station.reconnecting and not station.parameters and not station.data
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
    print("OK Tk: automatic parameter refresh, lost CONFIG, heartbeat, retained snapshot and legacy polling")


if __name__ == "__main__":
    frames = check_telemetry(HERE.parents[2] / "build/rtos_replay/telemetry.exe")
    if "--ui" in sys.argv:
        check_ui(frames)
