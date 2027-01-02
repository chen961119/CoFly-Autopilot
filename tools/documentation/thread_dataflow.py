"""Build a standalone Chinese data-flow index from the firmware and the reviewed task map."""
import argparse
import json
import re
from functools import lru_cache
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DOC = ROOT / "docs"
SRC = ROOT / "src"


def read(path):
    return path.read_text(encoding="utf-8-sig")


def require(condition, message):
    if not condition:
        raise ValueError(message)


def tables():
    sections = {}
    title = ""
    for line in read(DOC / "thread-dataflow.md").splitlines():
        if line.startswith("#"):
            title = line.lstrip("# ")
        if line.startswith("|") and not line.startswith("|---"):
            sections.setdefault(title, []).append(line.strip("|").split("|"))
    return sections


@lru_cache(maxsize=None)
def source(name):
    files = list(SRC.rglob(name)) or list((ROOT / "lib/freertos-teensy/src").rglob(name))
    require(len(files) == 1, f"Missing or ambiguous source: {name}")
    return files[0].relative_to(ROOT).as_posix()


def get_map():
    groups = tables()
    _, *tasks = groups.pop("线程总表")
    _, *ranges = groups.pop("一行实飞日志究竟记录了什么")
    rtos = read(SRC / "tasks/freertos.cpp")
    created = set(re.findall(r'(?:startTask|xTaskCreate)\(\w+, "([^"]+)"', rtos))
    require(created == {row[0] for row in tasks} - {"Tmr Svc", "EVENT", "YIELD", "IDLE"},
            "Review the task list in thread-dataflow.md")
    task_sources = {"Tmr Svc": "timers.c", "EVENT": "event_responder_support.cpp",
                    "YIELD": "teensy_4.cpp", "IDLE": "tasks.c"}
    for row in tasks:
        require(len(row) == 7, str(row))
        row.append(source(task_sources.get(row[0], "freertos.cpp")))
    data = []
    for title, (header, *rows) in groups.items():
        require(header[0] == "对象或成员", title)
        for name, shape, writer, reader, log, file, note in rows:
            if name.startswith("radio_channel1_"):
                suffix = name.split("_")[-1]
                name = "、".join(f"radio_channel{i}_{suffix}" for i in range(1, 9))
            if "…Handle" in name:
                note += " 资源名包括 " + "、".join(sorted(set(
                    re.findall(r"\b[a-z]\w+(?:Handle|Tcb|Stack)\b(?!\()", rtos)))) + "。"
            data.append([name, shape, writer, reader, log, note, title, source(file)])
    return tasks, data, ranges


def check_declarations(rows):
    """Check name coverage, not call-graph semantics. A header may list several objects."""
    names = set()
    for path in SRC.rglob("*.h"):
        src = re.sub(r"//.*", "", read(path))
        for decl in re.findall(r"^\s*extern\s+(?:unsigned\s+)?[\w:]+\s+([^;{(]+);", src, re.M):
            for var in decl.split(","):
                names.add(var.strip().split("[")[0])
    mapped = set(re.findall(r"\b[A-Za-z_]\w*", " ".join(" ".join(row[:2]) for row in rows)))
    require(not names - mapped, f"Unmapped extern declarations: {sorted(names - mapped)}")
    return len(names)


def parameter_users(group, name):
    """Direct operational consumers, in addition to the two registry services."""
    if group == "Radio":
        return "Radio、FlightMgr" if int(name[2]) > 4 else "Radio"
    if group == "RC tuning":
        return ""
    if group == "Actuator":
        users = ["Startup", "Mixer"]
        if "3_" in name:
            users.append("ImuBasedControl")
        return "、".join(users)
    if group == "Debug":
        return "Links" if "link_debug" in name else "Telemetry"
    if group == "IMU Calibration":
        return "Startup"
    if group == "Sensors":
        return "Startup、Logger、HMI"
    if group == "Aircraft":
        return ""  # activeId, not aircraftIdParameter, is consumed by the tasks.
    if group == "Storage":
        return "Startup"
    if group == "Airspeed":
        if name == "airspeed_control_enabled":
            return "Startup、IMUSensor、FlightMgr"
        if name == "airspeed_lpf_hz":
            return "AirspeedSensor"
        return "AirspeedBasedControl、ImuBasedControl" if name in ("airspeed_min", "airspeed_max") else "AirspeedBasedControl"
    if name in ("flight_mode", "roll_controller", "brake_enabled", "maxRoll",
                "Trim_pitch_angle", "maxPitch", "maxYawRate"):
        return "Startup、FlightMgr"
    if name == "pitch_controller":
        return "Startup、FlightMgr、IMUSensor、Links"
    if name in ("brake_aileron_offset", "elevator_aileron_gain"):
        return "Mixer"
    if name == "configurationAngle":
        return "Startup、FlightMgr、Logger"
    if name == "configurationControlScale":
        return "ImuBasedControl、Logger"
    if name in ("ibs_roll_up_deg", "ibs_roll_down_deg"):
        return "ImuBasedControl、Mixer"
    require(group in {"Control", "Attitude", "IBS", "INDI", "Configuration"}, group)
    return "ImuBasedControl"


def parameters():
    registry = read(SRC / "parameters/parameter_registry.cpp")
    getters = {}
    for file in ("links/interaircraft_comm.cpp", "telemetry/debug_print.cpp"):
        getters.update(re.findall(r"&(\w+Setting\(\))\s*\{\s*return (\w+);", read(SRC / file)))
    result = []
    for m in re.finditer(r'\{\s*"([^"]+)"\s*,\s*&?([^,]+),([^{}]+)\}', registry):
        name, addr, rest = m.groups()
        group = re.search(r'"([^"]+)"', rest)[1]
        addr = getters.get(addr, addr)
        if group in {"Control", "Attitude", "Airspeed", "Configuration", "INDI", "IBS"}:
            addr = "ControlParameters::" + addr
        require("(" not in addr, f"Check parameter binding: {addr}")
        users = parameter_users(group, name)
        readers = "Storage、Parameters" + ("、" + users if users else "")
        storage = "EEPROM" if "ParameterStorage::EEPROM" in rest else "SD"
        policy = ("启动锁存" if "ParameterEffect::Reboot" in rest else
                  "专用流程" if re.search(r",\s*true\s*$", rest) else "即时")
        sync = "可选" if storage == "SD" else "—"
        csv = {"configurationAngle": "有 · 转 rad", "configurationControlScale": "有"}.get(name, "无")
        result.append([name, addr, "Storage、Parameters", readers, csv, storage,
                       group, policy, sync, "src/parameters/parameter_registry.cpp"])
    require(len(result) == registry.count('{"') == 190, "Review registry bindings and counts")
    require(sum(r[5] == "EEPROM" for r in result) == 12, "Review storage split")
    return result


def log_path(col):
    root = re.split(r"[.\[]", col)[0]
    if root in {"current_time", "dt"}:
        return "Mixer、Logger", "混控时钟；无新输出时用 micros() 和 0"
    if root in {"quat", "att", "ang_vel", "ang_vel_filtered", "ang_acc", "acc"}:
        return "IMUSensor", f"mixedInput.imu.{col} 或实时 {col}"
    if root in {"airspeed", "relativeAngle_raw", "relativeAngle_ready", "rotateSensorValid()"}:
        return ("AirspeedSensor" if col == "airspeed" else "Rotate") + "、Logger", "published → active → 辅助测量"
    if root.startswith("radio_channel"):
        return "Radio、Parameters", "通道锁存或标定后重算"
    if root.startswith("wing"):
        i = int(col.split("[")[1].split("]")[0])
        node = "BCDEFG"[i]
        path = f"att_{node}[{col[-2]}]" if root == "wingAttitude" else f"ang_vel_{node}[0]"
        return "Links、Logger", f"{node} 槽 · mixedInput.peers 或 {path}"
    if root == "gps":
        return "GPS", "Gps::published → Gps::read()"
    if root == "linkTimes":
        if ".peer" in col:
            return "静态零值", "兼容保留，当前未写入对端时间"
        if ".canSync." in col:
            return "CAN 中断、Links", "CAN 对时捕获 → bus.timestamps.canSync"
        return "Links", "bus.timestamps → lastLinkLogTimes()"
    if root in {"configurationAngle", "configurationControlScale"}:
        return "Storage、Parameters", f"ControlParameters::{col}" + (" · 度转 rad" if col.endswith("Angle") else "")
    if root == "throttleControlOutput":
        return "FlightMgr、AirspeedBasedControl、Mixer", "throttleSnapshot → throttleControlOutput"
    if root.endswith("ControlOutput"):
        return "ImuBasedControl、Mixer", f"completed → {root}"
    if root in {"commands", "ActuatorOutput"}:
        return "Mixer", "本机混控逻辑量" if root == "commands" else "最终 PWM 命令（µs）"
    require(root in {"manual_input", "targets", "currentFlightMode", "previousFlightMode",
                     "controlModeChanged", "activePitchController", "previousPitchController",
                     "mixerStrategyCommand", "brakeEnabled"}, col)
    return "FlightMgr、IMUSensor、Mixer", "控制意图及切换版本 → latchControlIntent"


def log_columns(ranges):
    groups = {}
    for num, label, _ in ranges:
        lo, hi = map(int, num.split("～"))
        groups.update({i: label for i in range(lo, hi+1)})
    out = []
    for file in ("logger/flight_log_fields.inc", "storage/flight_log.cpp"):
        src = read(SRC / file)
        for m in re.finditer(r"^\s*LOG_(\w+)\((.*)\)", src, re.M):
            macro, args = m.groups()
            key, *args = [s.strip() for s in args.split(",")]
            key = key.strip('"')
            field = args[0] if macro == "NAMED" else key
            suffixes = [f"[{i}]" for i in range(int(args[0]))] if macro == "ARRAY" else [""]
            for suffix in suffixes:
                name = key + suffix
                producers, route = log_path(name)
                i = len(out) + 1
                out.append([str(i), name, field+suffix, producers, route, groups[i], "src/"+file])
    require(len(out) == len(groups) == len(set(row[1] for row in out)) == 239, "Check CSV layout")
    require(out[205][1] == "rollIbsControlOutput.estimatedRad[2]" and out[208][1] == "gps.online",
            "Review GPS and CAN time columns")
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="Check the committed copy without writing")
    opts = parser.parse_args()
    tasks, data, ranges = get_map()
    payload = dict(tasks=tasks, variables=data, params=parameters(), log=log_columns(ranges))
    externs = check_declarations(data + payload["params"])
    template = read(Path(__file__).with_name("thread_dataflow.template.html"))
    page = template.replace("__DATA__", json.dumps(payload, ensure_ascii=False, indent=0).replace("</", "<\\/"))
    output = DOC / "thread-dataflow.html"
    if opts.check:
        require(read(output) == page, "Regenerate docs/thread-dataflow.html")
    else:
        output.write_text(page, encoding="utf-8", newline="\n")
    print("OK", {name: len(rows) for name, rows in payload.items()}, "extern names:", externs)


if __name__ == "__main__":
    main()
