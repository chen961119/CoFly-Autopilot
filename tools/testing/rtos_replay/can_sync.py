"""Real CSV loading, CAN clock alignment and preview/apply actions without hardware."""
from pathlib import Path
import sys
import tempfile
from unittest.mock import MagicMock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "flight_data_browser"))
from data import LogError, can_clock_corrections, load_log
from layouts import aligned
import layout_tools


def log(directory, name, start, delay, ids, drift=0, wrong_frame=False):
    path = directory / f"{name}.csv"
    with path.open("w", encoding="utf-8") as stream:
        print("current_time,linkTimes.canSync.id,linkTimes.canSync.localUs", file=stream)
        print(f"{start},0,0", file=stream)
        for n, key in enumerate(ids, 1):
            event = start + n * (1000000 + drift) - delay + (50000 if wrong_frame and n == 3 else 0)
            for lag in (20000, 40000, 60000):
                print((event + lag) % 2**32, key, event % 2**32, sep=",", file=stream)
    return load_log(path)


def test_alignment():
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)
        a = log(folder, "A", 12345, 0, (4095, 4096, 4097, 4098, 4099))
        b = log(folder, "B", 2**32 - 2000000, 10789, (4095, 4096, 0, 4098, 4099))
        c = log(folder, "C", 1234567, -11111, (4096, 4097, 4098, 4099))
        d = log(folder, "D", 10, 0, (4095, 4096, 4097, 4098, 4099), drift=50)
        corrections = can_clock_corrections({"A": a, "B": b, "C": c, "D": d}, "A")
        assert corrections["A"] == (0, 0)
        assert abs(corrections["B"][0] - .010789) < 1e-9
        assert abs(corrections["C"][0] - .988889) < 1e-9
        assert abs(aligned(b, *corrections["B"]).time[1] - a.time[1]) < 1e-9
        assert abs(corrections["D"][1] + 49.9975) < .0001
        fixed = aligned(d, *corrections["D"])
        assert abs(fixed.time[-1] - a.time[-1]) < .000004
        assert fixed.source_time[-1] == fixed.time[-1] and d.time[-1] != fixed.time[-1]
        for invalid in (log(folder, "X", 10, 0, (0, 0, 0)),
                        log(folder, "Y", 20, 0, (4095, 4096, 4097, 4095)),
                        log(folder, "Z", 30, 0, (4095, 4096, 4097, 4098), wrong_frame=True)):
            try:
                can_clock_corrections({"A": a, "X": invalid}, "A")
            except LogError:
                continue
            raise AssertionError("ambiguous or missing CAN events accepted")
        check_dialog(a, b, d)
    print("OK CAN sync: missed frames, late boot, wrap, drift, bad IDs, dialog preview/apply")


def check_dialog(*logs):
    class Var:
        def __init__(self, value):
            self.value = value

        def get(self):
            return self.value

        def set(self, value):
            self.value = value

    with patch.object(layout_tools, "tk") as tk, patch.object(layout_tools, "ttk") as ttk, \
            patch.object(layout_tools, "messagebox") as msg:
        tk.StringVar = Var
        browser = layout_tools.LayoutTools()
        browser.setup_layout_tools()
        browser.root = MagicMock()
        browser.logs = {log.path: log for log in logs}
        browser.file_order = list(browser.logs)
        browser.ready_for_layout = lambda: True
        browser.file_label = str
        browser.report_action = MagicMock()
        browser.plot = MagicMock()
        browser.align_logs()
        actions = {c.kwargs["text"]: c.kwargs["command"] for c in ttk.Button.call_args_list}
        actions["按 CAN 对时"]()
        assert not browser.time_offsets and not msg.showerror.called
        actions["应用"]()
        assert browser.time_offsets[logs[1].path] == .010789
        assert browser.time_ppm[logs[2].path] == -49.9975 and browser.plot.call_count == 1


if __name__ == "__main__":
    test_alignment()
