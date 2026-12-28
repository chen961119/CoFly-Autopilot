"""CLI for live hardware sessions."""
import argparse
import math
import re
import sys
from pathlib import Path

from .frames import Lines, RadioFrames
from .live import capture
from .record import Run, ports
from .report import report
from .timing import analyze


def import_rx(args):
    source = Path(args.log)
    meta = dict(log=source.name, label=args.label, condition=args.condition)
    run = Run("ground_station_rx", meta, {})
    lines = RadioFrames() if args.label.endswith("-X6") else Lines()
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
    cli = argparse.ArgumentParser(description="CoFly 三板实测记录器")
    commands = cli.add_subparsers(required=True, dest="action")
    probe = commands.add_parser("probe", help="只枚举设备，不打开串口")
    probe.add_argument("--list", required=True, action="store_true")
    live = commands.add_parser("capture", help="实板只读采集，Ctrl+C 提前结束")
    live.add_argument("--live", required=True, action="store_true", help="打开明确指定的实板串口")
    live.add_argument("--port", required=True, action="append", metavar="A=COM7",
                      help="可重复指定 A、B、C，数传口加 -X6 后缀")
    live.add_argument("--seconds", type=float, default=60)
    live.add_argument("--times-hz", type=float, default=1, help="稳态查询频率，默认 1 Hz，0 仅握手")
    live.add_argument("--ping", action="store_true", help="P4 稳态发送 PING 0 并记录往返时间")
    live.add_argument("--read-params", action="store_true", help="每板首次握手通过后仅刷新一次参数")
    live.add_argument("--check-sd", action="store_true", help="锁定后打开 SD 根目录并立即退出，日志会短暂停顿")
    live.add_argument("--storage", action="store_true", help="将本次实板记录标为 P5，不自动读表")
    live.add_argument("--airspeed", action="store_true", help="将本次实板记录标为 P6，不自动更改任何开关")
    live.add_argument("--expect-no-sd", action="store_true", help="P5 无卡工况，要求 SD LIST 返回 NO_SD")
    live.add_argument("--timing", action="store_true", help="采集 P1 时序，需事先开启 dt 诊断")
    topology = ("AB", "AC", "ABC")
    live.add_argument("--links", choices=topology, help="P3 实际接线，可只记录部分板的 USB")
    live.add_argument("--restart", choices="ABC", help="P3 记录人工重启目标，不下发重启命令")
    live.add_argument("--prompt", help="记录现场提示，实际操作完成时另行打标")
    live.add_argument("--condition", default="单板辨认")
    live.add_argument("--firmware-source", default="未确认", help="烧录来源或现场确认说明")
    live.add_argument("--flashed-sha256", help="仅登记有烧录记录佐证的 HEX 哈希")
    rx = commands.add_parser("import-rx", help="导入地面站实板纯 RX 原件，不连接设备")
    rx.add_argument("log", type=Path)
    rx.add_argument("--label", choices=("A", "B", "C", "A-X6"), required=True)
    rx.add_argument("--condition", default="地面站记录全部接收")
    timing = commands.add_parser("timing", help="分析 P1 已采集的实板目录")
    timing.add_argument("directory", type=Path)
    timing.add_argument("--tolerance", type=float, default=.05, help="频率相对容差，默认 0.05")
    # Keep existing command lines working. Timing checks no longer depend on topology.
    timing.add_argument("--linked", action="store_true", help=argparse.SUPPRESS)
    telemetry = commands.add_parser("telemetry", help="分析 P4 实板流量和 PING 往返时延")
    telemetry.add_argument("directory", type=Path)
    air = commands.add_parser("airspeed", help="P6 分析单次启动的空速状态、调度计数与油门")
    air.add_argument("directory", type=Path)
    air.add_argument("--session", default="A-001")
    air.add_argument("--flight-csv", type=Path, help="仅指定已确认属于同一板同一次启动的实板日志")
    storage = commands.add_parser("storage", help="P5 只读下载已关闭的日志，核对当前日志恢复")
    storage.add_argument("--live", action="store_true", required=True)
    storage.add_argument("--port", required=True, metavar="A=COM4")
    storage.add_argument("--reference", type=Path, required=True, help="本板已确认身份的 USB 台架目录")
    storage.add_argument("--active", required=True, type=int, help="屏幕显示的当前日志编号")
    storage.add_argument("--closed", type=int, help="同卡上已确认关闭的日志编号")
    storage.add_argument("--condition", required=True, help="板卡、卡号和启动记录")
    storage.add_argument("--seconds", type=int, default=62, help="退出文件会话后的观察时长")
    check = commands.add_parser("csv-check", help="P5 只读归档并核查指定的实板 CSV")
    check.add_argument("log", type=Path)
    check.add_argument("--board", choices="ABC", required=True)
    check.add_argument("--condition", required=True, help="卡号、启动记录和工况")
    check.add_argument("--compare", type=Path, help="同一已关闭日志的 storage 下载目录")
    check.add_argument("--params", type=Path, help="同板参数快照，提供配平参考")
    check.add_argument("--config", type=Path, help="同板同卡的 params.cfg，需指定 --params")
    check.add_argument("--baseline", type=Path, help="同一板的初始参数快照，需指定 --params")
    links = commands.add_parser("links", help="分析 P3 实板机间通讯")
    links.add_argument("directory", type=Path)
    links.add_argument("--topology", choices=topology, help="未在采集时记录的实际接线")
    links.add_argument("--restart", choices="ABC", help="现场人工重启的目标板")
    links.add_argument("--start", type=float, default=0, help="按主机采集秒数选取起点")
    links.add_argument("--end", type=float, help="按主机采集秒数选取终点")
    links.add_argument("--flight-csv", type=Path, help="单独分析同次启动的 A 板 SD 原始日志或日志前段")
    trace = commands.add_parser("trace-check", help="P7 分析实板 CFT1 或时间轴导出的激活 CSV")
    trace.add_argument("file", type=Path)
    trace.add_argument("--start", type=float, default=0, help="相对首个内核事件的秒数")
    trace.add_argument("--end", type=float, help="仅统计此秒数前结束的激活")
    trace.add_argument("--condition", default="全程")
    trace.add_argument("--out", type=Path, help="新建的结果目录")
    args = cli.parse_args()
    if args.action == "trace-check":
        from .trace_check import analyze_trace
        if not math.isfinite(args.start) or args.start < 0 or (args.end is not None and
                (not math.isfinite(args.end) or args.end <= args.start)):
            cli.error("时间窗需要满足 0 ≤ start < end")
        try:
            analyze_trace(args)
        except (OSError, ValueError) as exc:
            cli.error(str(exc))
        return
    if args.action == "airspeed":
        from .airspeed import analyze_airspeed
        analyze_airspeed(args.directory, args.session, args.flight_csv)
        return
    if args.action == "storage":
        from .storage import download
        if not 1 <= args.active <= 999 or args.closed is not None and not 1 <= args.closed < args.active:
            cli.error("当前日志编号须为 1～999，已关闭日志编号应更小")
        if args.seconds < 1:
            cli.error("观察时长至少 1 秒")
        download(args)
        return
    if args.action == "csv-check":
        from .csv_check import check_csv
        if (args.baseline or args.config) and not args.params:
            cli.error("参数比对需要 --params")
        check_csv(args)
        return
    if args.action == "telemetry":
        from .telemetry import analyze_telemetry
        analyze_telemetry(args.directory)
        return
    if args.action == "links":
        from .links import analyze_links
        if (not math.isfinite(args.start) or args.start < 0 or
                args.end is not None and (not math.isfinite(args.end) or args.end <= args.start)):
            cli.error("时间窗需要满足 0 ≤ start < end")
        analyze_links(args.directory, args.topology, args.restart, args.start, args.end,
                      args.flight_csv)
        return
    if args.action == "timing":
        if not 0 <= args.tolerance < 1:
            cli.error("频率容差应在 [0, 1) 内")
        analyze(args.directory, args.tolerance)
        return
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
    if args.expect_no_sd and not (args.check_sd and args.storage):
        cli.error("--expect-no-sd 需要 --storage --check-sd")
    if not math.isfinite(args.seconds) or args.seconds <= 0 or not 0 <= args.times_hz <= 5:
        cli.error("时长必须大于 0，TIMES 查询频率范围 0～5 Hz")
    devices = {}
    for binding in args.port:
        label, _, port = binding.partition("=")
        if sys.platform == "win32":
            port = port.upper()
        if label not in ("A", "B", "C", "A-X6", "B-X6", "C-X6") or not port:
            cli.error("请指定 A、B、C 或其 -X6 对应的实际端口")
        if label in devices or any(port == d["port"] for d in devices.values()):
            cli.error(f"重复绑定 {binding}")
        if port not in available:
            cli.error(f"{port} 未枚举到，请确认端口后重试")
        devices[label] = dict(port=port, baud=115200 if label.endswith("-X6") else 921600,
                              format="8N1", device=available[port])
    if args.restart and (not args.links or args.restart not in args.links):
        cli.error("--restart 需要 --links 和对应的目标板")
    if args.links:
        roles = [label[0] for label in devices]
        if len(set(roles)) != len(roles) or not set(roles).issubset(args.links):
            cli.error("P3 每板只记录一个端口，板号必须属于所选接线")
    run = Run("serial", vars(args), devices)
    capture(run, devices, args)
    report(run.directory)
    if args.timing:
        analyze(run.directory)
    if args.links:
        from .links import analyze_links
        analyze_links(run.directory)


if __name__ == "__main__":
    main()
