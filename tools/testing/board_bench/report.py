"""P0 assertions derived only from the recorded traffic."""
import csv
import json
from collections import Counter, defaultdict
from pathlib import Path

from .live import EXPECTED, HANDSHAKE
from .frames import Parameters

HEADER = ("链路", "串口", "会话", "检查", "结论", "实际", "期望", "观察窗", "证据位置")


def location(event):
    result = f"events.jsonl#{event['line']}"
    if event.get("raw"):
        result += f" {event['raw']}@{event['offset']}"
    return result


def window(items):
    def timestamp(e):
        if e["elapsed_ns"] is not None:
            return f"{e['elapsed_ns']/1e9:.3f}s"
        return f"@{e['offset']}"
    return timestamp(items[0]) + " – " + timestamp(items[-1])


def checks(items, live, expect_no_sd=False):
    label = items[0]["label"]
    session = items[0]["session"]
    prefix = [label, items[0]["port"] or "未知", session or "未打开"]

    def result(name, status, actual, expected, events):
        evidence = events or items
        refs = location(evidence[0])
        if len(evidence) > 1:
            refs += " … " + location(evidence[-1])
        return [*prefix, name, status, actual, expected, window(evidence), refs]

    if not session:
        for e in items:
            yield result("打开串口", "证据不足", e["reason"], "指定端口可用", [e])
        yield result("实板身份与锁定", "未测", "无实板数据", "CONFIG、DATA", [])
        return
    probes = {e.get("id") for e in items if e["direction"] == "TX" and e["kind"] == "SD_BEGIN"}
    absent = [e for e in items if e["kind"] == "ERROR" and e.get("match") == "reply"
              and e.get("id") in probes and e.get("data", [])[:1] == ["NO_SD"]]
    issues = [e for e in items if not (expect_no_sd and e in absent) and (e.get("error") or e["kind"] in
              ("OVERFLOW", "PASSIVE", "DISCONNECT", "ERROR", "PING_TIMEOUT") or
              e.get("match") in ("late", "late_or_unmatched", "wrong_kind"))]
    for e in issues[:10]:
        detail = e.get("reason") or e.get("error") or e.get("match") or e.get("dropped", "")
        yield result("异常记录", "证据不足", f"{e['kind']} {detail}", "连续有效数据", [e])
    if len(issues) > 10:
        yield result("异常合计", "证据不足", str(Counter(e["kind"] for e in issues)), "0", issues)
    rx = [e for e in items if e["direction"] == "RX" and not e.get("error")
          and (not live or e.get("match") in ("reply", "stream", "storage"))]
    if live:
        replies = [e for e in rx if e.get("match") == "reply"][:4]
        kinds = [e["kind"] for e in replies]
        yield result("只读握手", "通过" if tuple(kinds) == HANDSHAKE else "证据不足",
                     " / ".join(kinds) or "无完整回复", " / ".join(HANDSHAKE), replies)
        streams = [e for e in rx if e.get("match") == "stream"]
        counts = Counter(e["kind"] for e in streams)
        yield result("主动流", "通过" if counts["CONFIG"] and counts["DATA"] else "证据不足",
                     str(dict(counts)), "收到 CONFIG 和 DATA", streams)
        sd = [e for e in items if e["kind"] in ("SD_BEGIN", "SD_CANCEL")]
        if expect_no_sd and "-" not in label:
            yield result("无卡状态", "通过" if absent else "证据不足",
                         "NO_SD" if absent else "未收到 NO_SD", "NO_SD", absent or sd)
        elif probes:
            confirmed = [e for e in rx if e["kind"] in ("SD_BEGIN", "SD_CANCEL", "ERROR")
                         and e.get("match") == "reply"]
            kinds = [e["kind"] for e in confirmed]
            detail = [e["data"] for e in confirmed if e["kind"] == "ERROR"]
            yield result("SD 根目录与退出", "通过" if kinds == ["SD_BEGIN", "SD_CANCEL"] else
                         "证据不足", str(kinds + detail), "SD_BEGIN、SD_CANCEL", [sd[0], *confirmed])
    else:
        times = [e for e in rx if isinstance(e.get("data"), dict) and "ms" in e["data"]]
        yield result("主机发包与往返时间", "未测", "纯 RX，缺少主机时间和 TX", "双向记录", [])
        if times:
            yield result("板载时间", "通过",
                         f"{times[0]['data']['ms']} 至 {times[-1]['data']['ms']} ms",
                         "保留原有顺序", times)

    expected = EXPECTED[label[0]]
    checks = [("CONFIG", ("count", "config_valid", "aircraft_id", "master"),
               (3, 1, expected, int(expected == 1))), ("DATA", ("locked",), (1,))]
    for kind, keys, target in checks:
        frames = [e for e in rx if e["kind"] == kind]
        values = [tuple(e["data"].get(k) for k in keys) for e in frames]
        wrong = [e for e, v in zip(frames, values) if None not in v and v != target]
        missing = not frames or any(None in v for v in values)
        status = "失败" if wrong else "证据不足" if missing else "通过"
        actual = ", ".join(f"{v} × {n}" for v, n in Counter(values).items()) or "无"
        yield result(kind + " " + "/".join(keys), status, actual, str(target), wrong or frames)

    reads = [e for e in items if e["direction"] == "TX" and e["kind"] == "READ"]
    if reads:
        for read in reads:
            replies = [e for e in rx if e.get("id") == read["id"] and e["line"] > read["line"]
                       and e["kind"] in ("BEGIN", "VALUE", "END")]
            table = Parameters()
            snapshot = None
            try:
                for e in replies:
                    snapshot = table.accept(e["kind"], e["data"])
                detail = (f"{len(snapshot['parameters'])} 项，{snapshot['begin'][3]}"
                          if snapshot else "未收齐")
            except ValueError as exc:
                snapshot, detail = None, str(exc)
            yield result("完整参数表", "通过" if snapshot else "证据不足", detail,
                         "BEGIN、唯一 VALUE 和 END 计数一致", [read, *replies])
    else:
        yield result("参数与标定状态", "未测", "本次无主动读表记录", "另核对已有备份", [])


def report(directory, suffix="", *, expect_no_sd=None):
    directory = Path(directory)
    manifest = json.loads((directory / "manifest.json").read_text(encoding="utf8"))
    live = manifest["source"] == "serial"
    groups = defaultdict(list)
    with (directory / "events.jsonl").open(encoding="utf8") as f:
        for line, text in enumerate(f, 1):
            item = json.loads(text)
            item["line"] = line
            groups[(item["label"], item["session"])].append(item)
    if expect_no_sd is None:
        expect_no_sd = manifest["settings"].get("expect_no_sd", False)
    rows = [r for items in groups.values() for r in checks(items, live, expect_no_sd)]
    if not groups:
        rows.append(["—", "—", "—", "采集", "未测", "没有事件", "收到实板数据", "无", "events.jsonl"])
    with (directory / f"metrics{suffix}.csv").open("x", encoding="utf-8-sig", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(HEADER)
        writer.writerows(rows)
    with (directory / f"report{suffix}.md").open("x", encoding="utf8") as f:
        print(f"# {manifest['stage']} 三板台架登记\n", file=f)
        print("实板串口。时间窗以本次采集开始为零点。" if live else
              "地面站纯 RX。窗口是原文件字节偏移，主机收发时间未知。", file=f)
        print("\n本地 HEX SHA-256", manifest["local_sha256"] or "未知", file=f)
        print("\n烧录说明", manifest.get("firmware_source", "未确认"), file=f)
        print("\n已确认烧录的 SHA-256", manifest.get("confirmed_flashed_sha256") or "未确认", file=f)
        print("\n证据索引从第 1 行开始。原文件字节偏移从 0 开始。各行只判定所列观测项。\n", file=f)
        for row in [HEADER, ["---"] * len(HEADER), *rows]:
            print("| " + " | ".join(str(s).replace("|", r"\|").replace("\n", " ") for s in row) + " |", file=f)
    for row in rows:
        if row[4] not in ("通过", "未测"):
            print(row[0], row[3], row[4], row[5])
    print("报告", directory.name + f"/report{suffix}.md")
