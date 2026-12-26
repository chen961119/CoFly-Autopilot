"""Append-only raw traffic and event index for a single bench run."""
import csv
import hashlib
import json
import platform
import subprocess
import sys
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
from uuid import uuid4

import serial
from serial.tools import list_ports

from . import __version__

ROOT = Path(__file__).resolve().parents[2]
FIRMWARE = ROOT / ".pio/build/teensy41/firmware.hex"


def ports():
    return {p.device: dict(description=p.description, vid=p.vid, pid=p.pid,
                           serial_number=p.serial_number, location=p.location)
            for p in sorted(list_ports.comports())}


def git(*args):
    result = subprocess.run(["git", *args], cwd=ROOT, capture_output=True, encoding="utf8",
                            errors="replace", check=False)
    return result.stdout.rstrip() if result.returncode == 0 else None


def save(path, obj):
    with path.open("x", encoding="utf8") as f:
        json.dump(obj, f, ensure_ascii=False, indent=2, allow_nan=False)
        f.write("\n")


def utc():
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


class Run:
    def __init__(self, source, settings, devices):
        status = git("-c", "core.quotePath=false", "status", "--porcelain", "-uall")
        fw = hashlib.sha256(FIRMWARE.read_bytes()).hexdigest() if FIRMWARE.is_file() else None
        self.start = time.monotonic_ns()
        self.live = source == "serial"
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        self.directory = ROOT / "build/board_bench" / f"{stamp}_{uuid4().hex[:8]}"
        self.directory.mkdir(parents=True)
        stage = ("P7" if settings.get("trace") else "P6" if settings.get("airspeed") else "P5" if settings.get("storage")
                 else "P4" if settings.get("ping") else "P3" if settings.get("links")
                 else "P1" if settings.get("timing") else "P0")
        save(self.directory / "manifest.json", {
            "schema": 1, "stage": stage,
            "source": source, "utc_start": utc(),
            "monotonic_start_ns": self.start if self.live else None,
            "version": __version__, "python": platform.python_version(), "pyserial": serial.VERSION,
            "branch": git("branch", "--show-current"), "head": git("rev-parse", "HEAD"),
            "worktree": status.splitlines() if status is not None else None,
            "settings": settings, "devices": devices, "argv": sys.argv[1:],
            "local_hex": FIRMWARE.relative_to(ROOT).as_posix(), "local_sha256": fw,
            "confirmed_flashed_sha256": settings.get("flashed_sha256"),
            "firmware_source": settings.get("firmware_source", "未确认"),
        })
        self.check_sd = settings.get("check_sd", False)
        self.ping = settings.get("ping", False)
        self.events = (self.directory / "events.jsonl").open("x", encoding="utf8", buffering=1)
        self.markers = (self.directory / "markers.csv").open("x", encoding="utf-8-sig", newline="")
        self.csv = csv.writer(self.markers)
        self.csv.writerow(["elapsed_ns", "utc", "type", "note"])
        self.markers.flush()
        self.line = 0
        self.lock = threading.Lock()
        print("记录目录", self.directory.relative_to(ROOT), flush=True)

    def event(self, label, port, session, direction, timestamp, **fields):
        event = dict(elapsed_ns=timestamp-self.start if self.live else None, port=port,
                     label=label, board=label.split("-")[0], session=session, direction=direction,
                     raw=None, offset=None, length=None)
        event.update(fields)
        with self.lock:
            self.line += 1
            self.events.write(json.dumps(event, ensure_ascii=False, allow_nan=False) + "\n")
            return self.line

    def mark(self, kind, note, timestamp=None):
        stamp = time.monotonic_ns() if timestamp is None else timestamp
        with self.lock:
            self.csv.writerow([stamp-self.start, utc(), kind, note])
            self.markers.flush()

    def close(self):
        self.events.close()
        self.markers.close()
