"""PC snapshots share the firmware's ASCII/LF container and float32 codec."""
from ctypes import c_float
from dataclasses import replace
import math
import re
import zlib

if __package__:
    from .protocol import format_value, parse_integer, validate_edit
else:
    from protocol import format_value, parse_integer, validate_edit

FILE_LIMIT = 103168
FILE_VERSION = "COFLY_PARAMS"
LEGACY_FILE_VERSION = "COFLY_PARAMS_V8"
SUPPORTED_FILE_VERSIONS = (FILE_VERSION, LEGACY_FILE_VERSION)
# Match ParameterText::migrateControlKey, including float32 conversion.
_DEG_PER_RAD = c_float(math.degrees(1.0)).value
_LEGACY_UNITS = {
    "indi_pitch_servo_delay_s": ("indi_pitch_servo_delay_ms", 1000.0),
    "indi_pitch_servo_tau_s": ("indi_pitch_servo_tau_ms", 1000.0),
    "indi_pitch_up_rad": ("indi_pitch_up_deg", _DEG_PER_RAD),
    "indi_pitch_down_rad": ("indi_pitch_down_deg", _DEG_PER_RAD),
    "ibs_roll_up_rad": ("ibs_roll_up_deg", _DEG_PER_RAD),
    "ibs_roll_down_rad": ("ibs_roll_down_deg", _DEG_PER_RAD),
}
RENAMED_CONTROLS = {
    "ibs_roll_max_accel": "ibs_roll_angle_jerk",
    "ibs_roll_max_jerk": "ibs_roll_rate_jerk",
}
LEGACY_IBS_EFF = {"ibs_roll_eff_a": 1, "ibs_roll_eff_b": 2, "ibs_roll_eff_c": 3}
# Restore constants from pre-tuning firmware on legacy profile import.
FORMERLY_FIXED = {
    "roll_pid_rate_limit_dps": "240",
    "pitch_pid_rate_limit_dps": "240",
    "indi_pitch_angle_gain": "5",
    "indi_pitch_ff_limit_dps": "10",
    "indi_pitch_q_limit_dps": "120",
    "ibs_roll_k1": "0.5",
    "ibs_roll_k2": "24",
    "ibs_roll_angle_jerk": "6",
    "ibs_roll_angle_h_s": "0.14",
    "ibs_roll_rate_jerk": "130",
    "ibs_roll_rate_h_s": "0",
}
# Older SD files omitted this entire model. Match the firmware defaults on import.
_IBS_MODEL_DEFAULTS = {
    "ibs_roll_eff": "-233.68124",
    "ibs_roll_eff_ref_mps": "15",
    "ibs_roll_up_deg": "12",
    "ibs_roll_down_deg": "24",
    "ibs_roll_servo_delay_ms": "10",
    "ibs_roll_servo_tau_ms": "15",
    "ibs_roll_rate_limit_rad_s": "13.962634",
}
# Match ParameterText::LegacyIntegralMigration. Ki_yaw was never gated.
_LEGACY_INTEGRAL_GAINS = ("Ki_roll_angle", "Ki_roll_rate", "Ki_pitch_angle",
                          "Ki_pitch_rate", "Ki_FLAP_RATE", "Ki_airspeed")


class CrcMismatchError(ValueError):
    """A well-formed CRC trailer does not match the file body."""


def _validate_aircraft_metadata(total, identity):
    if total not in (1, 3, 5, 7) or not 0 <= identity <= total or identity != int(identity):
        raise ValueError("飞机总数或编号无效（编号 0 表示未配置）")


def encode_sd_file(parameters, name_limit=27):
    if not 1 <= name_limit <= 128:
        raise ValueError("参数名称上限无效")
    rows = [p for p in parameters.values() if p.storage == "SD"]
    if not rows or len(rows) > 512:
        raise ValueError("没有可保存的 SD 参数")
    identity = parameters.get("aircraft_id")
    if identity is None or identity.dtype != "int":
        raise ValueError("缺少飞机编号信息，请重新读取完整参数")
    _validate_aircraft_metadata(identity.maximum, identity.value)
    text = (f"{FILE_VERSION} AIRCRAFT_COUNT={int(identity.maximum)} "
            f"AIRCRAFT_ID={int(identity.value)}\nCOUNT={len(rows)}\n")
    names = set()
    for p in rows:
        if p.dtype not in ("float", "int") or p.name in names:
            raise ValueError("参数类型无效或名称重复")
        names.add(p.name)
        if not re.fullmatch(r"[A-Za-z0-9_]{1,128}", p.name) or len(p.name) > name_limit:
            raise ValueError("参数名称无效")
        value = validate_edit(replace(p, read_only=False), format_value(p.value, p.dtype))
        text += f"{p.name}:{p.dtype}={format_value(value, p.dtype)}\n"
    body = text.encode("ascii")
    data = body + f"CRC32={zlib.crc32(body):08x}\n".encode("ascii")
    if len(data) >= FILE_LIMIT:
        raise ValueError("参数文件超过固件容量限制")
    return data


def decode_sd_file(data, parameters, *, allow_crc_mismatch=False):
    if not data or len(data) >= FILE_LIMIT:
        raise ValueError("文件为空或超过固件容量限制")
    try:
        lines = data.decode("ascii").splitlines(keepends=True)
    except UnicodeDecodeError as exc:
        raise ValueError("参数文件必须为 ASCII COFLY_PARAMS 格式") from exc
    if len(lines) < 4 or any(not line.endswith("\n") or "\r" in line or "\0" in line for line in lines):
        raise ValueError("参数文件必须使用 LF 换行，不含 BOM")
    if not re.fullmatch(r"CRC32=[0-9a-fA-F]{8}\n", lines[-1]):
        raise ValueError("CRC32 文件尾无效")
    if not allow_crc_mismatch and zlib.crc32("".join(lines[:-1]).encode("ascii")) != int(lines[-1][6:14], 16):
        raise CrcMismatchError("参数文件 CRC32 校验失败")
    metadata = re.fullmatch(rf"{FILE_VERSION} AIRCRAFT_COUNT=([0-9]+) AIRCRAFT_ID=([0-9]+)\n", lines[0])
    if metadata:
        _validate_aircraft_metadata(int(metadata[1]), int(metadata[2]))
        count_line = 1
    elif lines[0] == FILE_VERSION + "\n":
        if (len(lines) < 6 or not re.fullmatch(r"AIRCRAFT_COUNT=[0-9]+\n", lines[1]) or
                not re.fullmatch(r"AIRCRAFT_ID=[0-9]+\n", lines[2])):
            raise ValueError("飞机总数或编号文件头无效")
        _validate_aircraft_metadata(int(lines[1][15:]), int(lines[2][12:]))
        count_line = 3
    elif lines[0] == LEGACY_FILE_VERSION + "\n":
        count_line = 1
    else:
        raise ValueError("参数文件格式不支持；请重新导出 COFLY_PARAMS 文本文件")
    if not re.fullmatch(r"COUNT=[0-9]+\n", lines[count_line]):
        raise ValueError("参数数量无效")
    declared = int(lines[count_line][6:])
    sd_names = {name for name, p in parameters.items() if p.storage == "SD"}
    if not 0 < declared <= 512 or declared != len(lines) - count_line - 2:
        raise ValueError("参数文件缺行或数量不匹配")
    values = {}
    legacy_integral = None
    legacy_eff = LEGACY_IBS_EFF.copy()
    identity = parameters.get("aircraft_id")
    local_id = identity.value if identity else 0
    retired_slopes = {"indi_pitch_pwm_to_rad_k", "ibs_roll_pwm_to_rad_k"} - sd_names
    # Header identity describes the source snapshot; it never changes the target
    # aircraft's identity or compiled aircraft count during an SD import.
    for line in lines[count_line + 1:-1]:
        match = re.fullmatch(r"([A-Za-z0-9_]{1,128}):(float|int)=([^\n]+)\n", line)
        if not match:
            raise ValueError("参数记录格式无效")
        name, dtype, text = match.groups()
        if len(text) >= 64 or (dtype == "float" and not re.fullmatch(r"[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?:[eE][+-]?[0-9]+)?", text)):
            raise ValueError("参数数值格式或长度无效")
        if name == "integralControlEnabled" and name not in sd_names:
            if dtype != "int" or legacy_integral is not None:
                raise ValueError("旧积分开关重复或类型无效")
            legacy_integral = parse_integer(text)
            if legacy_integral not in (0, 1):
                raise ValueError("旧积分开关只接受 0 或 1")
            continue
        # Old snapshots may carry unused PWM slopes. Keep validating duplicate rows.
        if name in retired_slopes and dtype == "float":
            retired_slopes.remove(name)
            continue
        if "ibs_roll_eff" in sd_names and name in legacy_eff and dtype == "float":
            if legacy_eff.pop(name) != local_id:
                continue
            name = "ibs_roll_eff"
        if name not in sd_names and RENAMED_CONTROLS.get(name) in sd_names:
            name = RENAMED_CONTROLS[name]
        original_text = text
        new_key, scale = _LEGACY_UNITS.get(name, (None, None))
        if name not in sd_names and new_key in sd_names and dtype == "float":
            name = new_key
            text = str(c_float(float(text)).value * scale)
        if name in values or name not in sd_names or parameters[name].dtype != dtype:
            raise ValueError(f"重复、未知、EEPROM 或类型不匹配的参数：{name}")
        p = parameters[name]
        editable = replace(p, read_only=False)
        value = validate_edit(editable, text)
        if dtype == "float" and value == 0 and any(c in "123456789" for c in original_text.lower().split("e", 1)[0]):
            raise ValueError("参数数值小于 float32 可表示范围")
        if p.read_only and format_value(value, dtype) != format_value(p.value, dtype):
            raise ValueError(f"不能导入不同的只读参数：{name}")
        values[name] = value
    for name, text in FORMERLY_FIXED.items():
        if name in sd_names and name not in values:
            values[name] = validate_edit(parameters[name], text)
    # Prior INDI profiles used 15 m/s, even if the connected aircraft now uses a different speed.
    ref = "indi_pitch_eff_ref_mps"
    if ref in sd_names and ref not in values and "indi_pitch_effectiveness" in values:
        values[ref] = validate_edit(parameters[ref], "15")
    # The earlier controller used a fixed 1.5 m spacing even with custom IBS calibration.
    length = "ibs_roll_segment_length_m"
    if length in sd_names and length not in values and "ibs_roll_increment_gain" in values:
        values[length] = validate_edit(parameters[length], "1.5")
    if _IBS_MODEL_DEFAULTS.keys() <= sd_names and _IBS_MODEL_DEFAULTS.keys().isdisjoint(values):
        for name, text in _IBS_MODEL_DEFAULTS.items():
            values[name] = validate_edit(parameters[name], text)
    # Accept complete older schemas without changing new fields or mappings.
    mapping_names = {name for name in sd_names if parameters[name].group == "RC tuning"}
    missing = sd_names - set(values)
    ch5 = {name for name in mapping_names if name.startswith("RC5_")} | ({"flight_mode"} & sd_names)
    legacy_missing = mapping_names | ({"brake_enabled", "flight_mode"} & sd_names)
    level_names = {name for name in mapping_names if name.endswith("_LEVELS")}
    if missing - mapping_names and (not mapping_names or missing not in (legacy_missing, ch5, ch5 | level_names)):
        raise ValueError("文件与当前 SD 参数表不完整匹配；请读取当前飞控参数后重试")
    if legacy_integral == 0:
        for name in _LEGACY_INTEGRAL_GAINS:
            if name in values:
                values[name] = validate_edit(parameters[name], "0")
    return values
