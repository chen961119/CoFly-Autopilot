"""P5 evidence from explicitly selected real board files. Never modify the source."""
from collections import Counter
import csv
import hashlib
import json
import math
from statistics import median

from tools.ground_station.parameter_file import decode_sd_file
from tools.ground_station.protocol import Parameter, format_value
from .live import EXPECTED
from .record import Run, save


def copy_source(source, dest):
    digest = hashlib.sha256()
    stat = source.stat()
    with source.open("rb") as f, dest.open("xb") as out:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            digest.update(chunk)
            out.write(chunk)
    final = source.stat()
    if ((stat.st_mtime_ns, stat.st_size) != (final.st_mtime_ns, final.st_size)
            or dest.stat().st_size != stat.st_size):
        raise IOError("归档时源文件发生变化")
    return dict(name=source.name, size=stat.st_size, sha256=digest.hexdigest())


def parameters(path, board):
    raw = json.loads(path.read_text(encoding="utf8"))
    table = {name: Parameter(**spec) for name, spec in raw["parameters"].items()}
    if table["aircraft_id"].value != EXPECTED[board] or len(table) != int(raw["begin"][1]):
        raise ValueError("参数快照板号或数量不符")
    return table


def check_parameters(args, dest, result):
    table = parameters(args.params, args.board)
    result["snapshot"] = copy_source(args.params, dest/"snapshot.json")
    if args.baseline:
        previous = parameters(args.baseline, args.board)
        result["baseline"] = copy_source(args.baseline, dest/"baseline.json")
        result["changed"] = {medium: sorted(k for k in table.keys() | previous.keys()
                             if table.get(k) != previous.get(k) and
                             (table.get(k) or previous[k]).storage == medium)
                             for medium in ("SD","EEPROM")}
    if args.config:
        cfg = dest/"card.cfg"
        result["config"] = copy_source(args.config, cfg)
        values = decode_sd_file(cfg.read_bytes(), table)
        result["config"].update(count=len(values), crc_ok=True, differences=sorted(
            k for k,v in values.items()
            if format_value(v,table[k].dtype) != format_value(table[k].value,table[k].dtype)))
    return [int(table[f"pwm_channel{i}_trim"].value) for i in range(1,6)]


def scan(path, trims):
    issues = Counter()
    examples = {}
    intervals = []
    gaps = []
    previous = first = None
    valid = dt_zero = wraps = 0
    ranges, modes = {}, Counter()
    trim_mismatch = 0

    def problem(kind, line):
        issues[kind] += 1
        examples.setdefault(kind, line)

    with path.open("rb") as f:
        header = next(f, b"").decode("ascii", errors="replace").rstrip("\r\n").split(",")
        pwm = [f"ActuatorOutput[{i}]" for i in range(5)]
        commands = [f"commands.local.{k}" for k in ("aileron1","aileron2","elevator","throttle","rudder")]
        if (header[:2] != ["current_time","dt"] or len(header) != len(set(header))
                or not all(k in header for k in pwm+commands+["currentFlightMode"])):
            return dict(columns=len(header), issues={"invalid_header":1}, first_issue={"invalid_header":1})
        indices = {k:header.index(k) for k in pwm+commands+["currentFlightMode"]}
        for line, raw in enumerate(f, 2):
            if not raw.endswith(b"\n"):
                problem("partial", line)
                continue
            try:
                row = next(csv.reader([raw.decode("ascii")], strict=True))
                if len(row) != len(header):
                    problem("width", line)
                    continue
                stamp = int(row[0])
                if not 0 <= stamp < 2**32:
                    raise ValueError
                nums = list(map(float, row))
            except (ValueError, csv.Error):
                problem("invalid_value", line)
                continue
            if not all(map(math.isfinite, nums)):
                problem("nonfinite", line)
                continue
            if previous is not None:
                delta = (stamp-previous) & 0xffffffff
                if delta == 0:
                    problem("duplicate_time", line)
                elif delta >= 2**31:
                    problem("reverse_time", line)
                else:
                    wraps += stamp < previous
                    intervals.append(delta)
                    if delta > 30000 and len(gaps) < 20:
                        gaps.append(dict(line=line, before=previous, after=stamp, us=delta))
            else:
                first = stamp
            previous = stamp
            valid += 1
            dt_zero += nums[1] == 0
            modes[str(int(nums[indices["currentFlightMode"]]))] += 1
            if trims and [nums[indices[k]] for k in pwm] != trims:
                trim_mismatch += 1
            for key in pwm+commands:
                v = nums[indices[key]]
                lo,hi = ranges.get(key,(v,v))
                ranges[key] = min(lo,v), max(hi,v)
    if not valid:
        problem("empty", 1)
    summary = dict(columns=len(header), valid_rows=valid, issues=dict(issues), first_issue=examples,
                   first_us=first, last_us=previous, wraps=wraps, dt_zero=dt_zero, modes=dict(modes),
                   ranges=ranges, trims=trims, different_from_trim=trim_mismatch if trims else None)
    if intervals:
        intervals.sort()
        summary.update(hz=len(intervals)*1e6/sum(intervals),
                       intervals_us=dict(min=min(intervals), median=median(intervals),
                                         p95=intervals[math.ceil(.95*len(intervals))-1], max=max(intervals)),
                       gaps_over_30ms=sum(v>30000 for v in intervals), first_gaps=gaps)
    return summary


def check_csv(args):
    settings = dict(storage=True, condition=args.condition, board=args.board, source=args.log.name)
    run = Run("card_copy", settings, {})
    root = run.directory
    info = dict(board=args.board, condition=args.condition)
    try:
        dest = root/args.log.name
        if dest.suffix.lower() != ".csv":
            raise ValueError("请指定实板 CSV 文件")
        info["log"] = copy_source(args.log, dest)
        if args.compare:
            proof = json.loads((args.compare/"storage.json").read_text(encoding="utf8"))
            usb = proof["download"]
            if (proof["board"] != args.board or not proof.get("size_stable") or
                    usb["name"] != dest.name or usb["name"] == proof["active"]):
                raise ValueError("板号、文件名或已关闭文件的证据不符")
            digest = hashlib.sha256()
            with (args.compare/usb["name"]).open("rb") as original:
                for chunk in iter(lambda: original.read(1024 * 1024), b""):
                    digest.update(chunk)
            info["usb_match"] = (usb["size"] == info["log"]["size"] and
                                 digest.hexdigest() == usb["sha256"] == info["log"]["sha256"])
        trims = check_parameters(args, root, info) if args.params else None
        info["csv"] = scan(dest, trims)
        save(root/"csv-check.json", info)
        print(json.dumps(info, ensure_ascii=False))
        if info["csv"]["issues"] or info.get("usb_match") is False:
            raise SystemExit("CSV 或文件比对存在异常")
    finally:
        run.close()
