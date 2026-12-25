"""CLI for live hardware sessions."""
import argparse
import math
import re
import sys
from pathlib import Path

from .frames import Lines
from .live import capture
from .record import Run, ports
from .report import report


def import_rx(args):
    source = Path(args.log)
    meta = dict(log=source.name, label=args.label, condition=args.condition)
    run = Run("ground_station_rx", meta, {})
    lines = Lines()
    session = args.label + "-log"
    name = session + ".rx.bin"

    def record(frame):
        frame["match"] = "rx_only"
        data = frame.get("data")
        if isinstance(data, dict) and "ms" in data:
            frame["board_ms"] = int(data["ms"])
        run.event(args.label, None, session, "RX", None, raw=name, **frame)

    try:
        with source.open("rb") as src, (run.directory / name).open("xb") as raw:
            for chunk in iter(lambda: src.read(65536), b""):
                raw.write(chunk)
                for frame in lines.feed(chunk):
                    record(frame)
            partial = lines.finish()
            if partial:
                record(partial)
    finally:
        run.close()
    report(run.directory)


def main():
    cli = argparse.ArgumentParser(description="CoFly 三板实测记录器 · P0")
    commands = cli.add_subparsers(required=True, dest="action")
    probe = commands.add_parser("probe", help="只枚举设备，不打开串口")
    probe.add_argument("--list", required=True, action="store_true")
    live = commands.add_parser("capture", help="实板只读采集，Ctrl+C 提前结束")
    live.add_argument("--live", required=True, action="store_true", help="打开明确指定的实板串口")
    live.add_argument("--port", required=True, action="append", metavar="A=COM7",
                      help="可重复指定 A、B、C 或 A-X6")
    live.add_argument("--seconds", type=float, default=60)
    live.add_argument("--times-hz", type=float, default=1, help="0 只在握手读取，默认 1 Hz")
    live.add_argument("--read-params", action="store_true", help="每板首次握手通过后仅刷新一次参数")
    live.add_argument("--prompt", help="记录现场提示，实际操作完成时另行打标")
    live.add_argument("--condition", default="单板辨认")
    live.add_argument("--firmware-source", default="未确认", help="烧录来源或现场确认说明")
    live.add_argument("--flashed-sha256", help="仅登记有烧录记录佐证的 HEX 哈希")
    rx = commands.add_parser("import-rx", help="导入地面站实板纯 RX 原件，不连接设备")
    rx.add_argument("log", type=Path)
    rx.add_argument("--label", choices=("A", "B", "C", "A-X6"), required=True)
    rx.add_argument("--condition", default="地面站记录全部接收")
    args = cli.parse_args()
    if args.action == "import-rx":
        if not args.log.is_file():
            cli.error("找不到指定的实板记录")
        import_rx(args)
        return
    available = ports()
    if args.action == "probe":
        for port, info in available.items():
            print(port, info["description"], f"{info['vid']:04X}:{info['pid']:04X}"
                  if info["vid"] is not None and info["pid"] is not None else "-", info["location"] or "")
        if not available:
            print("没有发现串口")
        return
    if args.flashed_sha256 and not re.fullmatch("[0-9a-fA-F]{64}", args.flashed_sha256):
        cli.error("SHA-256 应为 64 位十六进制字符串")
    if not math.isfinite(args.seconds) or args.seconds <= 0 or not 0 <= args.times_hz <= 5:
        cli.error("时长必须大于 0，TIMES 查询频率范围 0～5 Hz")
    devices = {}
    for binding in args.port:
        label, _, port = binding.partition("=")
        if sys.platform == "win32":
            port = port.upper()
        if label not in ("A", "B", "C", "A-X6") or not port:
            cli.error("请指定 A、B、C 或 A-X6 对应的实际端口")
        if label in devices or any(port == d["port"] for d in devices.values()):
            cli.error(f"重复绑定 {binding}")
        if port not in available:
            cli.error(f"{port} 未枚举到，请确认端口后重试")
        devices[label] = dict(port=port, baud=57600 if label == "A-X6" else 921600,
                              format="8N1", device=available[port])
    run = Run("serial", vars(args), devices)
    capture(run, devices, args)
    report(run.directory)


if __name__ == "__main__":
    main()
