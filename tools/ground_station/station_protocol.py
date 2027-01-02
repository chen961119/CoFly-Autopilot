"""Versioned USB ground station replies. Parameter framing is shared."""
import math
import re

MODES = {"MANUAL": "手动", "STABILIZE": "增稳"}
NUMERIC = ("ms", "roll", "pitch", "yaw", "gx", "gy", "gz", "ax", "ay", "az",
           "airspeed", "locked", "rc1", "rc2", "rc3", "rc4", "rc5", "rc6")


def imu_sampled(caps):
    # 新固件直接声明是否采样，兼容此前只上报驱动名的实飞固件。
    if "imu_sampled" in caps:
        return caps["imu_sampled"] == "1"
    return caps.get("imu") == "BMI088_SPI"


def _uint32(result, key):
    value = result.get(key, "")
    if not re.fullmatch(r"[0-9]{1,10}", value) or int(value) > 0xffffffff:
        raise ValueError("数传整数字段无效")
    result[key] = int(value)


def decode_fields(kind, fields):
    result = {}
    for field in fields:
        key, separator, value = field.partition("=")
        if not separator or not key or key in result:
            raise ValueError("地面站响应字段无效或重复")
        result[key] = value
    if "seq" in result or kind in ("HEARTBEAT", "LINK"):
        _uint32(result, "seq")
    if kind in ("HEARTBEAT", "LINK", "PING"):
        _uint32(result, "ms")
        if kind == "HEARTBEAT":
            for key in ("param_rev", "cal_rev"):
                if key in result:
                    _uint32(result, key)
        if kind == "LINK":
            for key in ("stalls", "skipped"):
                _uint32(result, key)
            hz = {"0.5": 0.5, "1": 1, "2": 2, "2.5": 2.5, "10.0": 10, "10": 10}.get(result.get("config_hz"))
            if "low" in result:
                result["low"] = int(result["low"])
                result["link_hz"] = float(result["link_hz"])
                result["data_hz"] = float(result["data_hz"])
            if hz is None:
                raise ValueError("构型上报频率无效")
            result["config_hz"] = hz
    elif kind == "CAPS":
        # An old or non-Git build can still provide all other capabilities.
        if not re.fullmatch(r"[0-9a-f]{40}", result.get("git_commit", "")):
            result.pop("git_commit", None)
        required = ("version", "imu", "airspeed", "rotate", "radio", "calibration", "flight_modes")
        if any(key not in result for key in required) or result["version"] != "1":
            raise ValueError("不支持的地面站协议版本")
    elif kind == "TIMES":
        keys = ("ms", "airspeed_ms", "rotate_ms", "left_ms", "right_ms", "parent_ms")
        if "sbus_lost_frames" in result:
            keys += ("sbus_lost_frames",)
        if "gps_online" in result:
            keys += ("gps_online", "gps_valid", "gps_fix", "gps_sv", "gps_frames", "gps_baud",
                     "gps_cfg", "gps_ck", "gps_uart", "gps_order", "gps_cfg_err")
            for key in ("gps_lat_e7", "gps_lon_e7"):
                result[key] = int(result.get(key, ""))
            for key in ("gps_msl", "gps_speed"):
                result[key] = float(result.get(key, "nan"))
                if not math.isfinite(result[key]):
                    raise ValueError("GPS 数据无效")
        extra = ("gyro_ms", "accel_ms", "airspeed_rx_ms", "pressure_ms", "airspeed_zeroed", "imu_calibrated")
        if any(key in result for key in (*extra, "mt_zero")):
            keys += extra
            zero = float(result.get("mt_zero", "nan"))
            if not 0 <= zero < 360:
                raise ValueError("转角零点无效")
            result["mt_zero"] = zero
        for key in keys:
            _uint32(result, key)
        if any(result.get(key, 0) > 1 for key in ("airspeed_zeroed", "imu_calibrated", "gps_online", "gps_valid", "gps_cfg")):
            raise ValueError("传感器校准状态无效")
    elif kind == "DATA":
        numeric = NUMERIC if result.get("binary") == "2" else (*NUMERIC, "angle", "angle_valid")
        if any(key not in result for key in (*numeric, "mode")) or result["mode"] not in MODES:
            raise ValueError("数据帧不完整或模式无效")
        for key in numeric:
            result[key] = float(result[key])
            if not math.isfinite(result[key]):
                raise ValueError("数据包含非有限数值")
        for key in ("angle_valid", "locked", "airspeed_valid"):
            if key not in result:
                continue
            result[key] = float(result[key])
            if result[key] not in (0, 1):
                raise ValueError("状态字段无效")
        if not 0 <= result["ms"] <= 0xffffffff or not result["ms"].is_integer():
            raise ValueError("时间戳无效")
        for key in ("rc7", "rc8", "n1", "n2", "n3", "n4", "n5", "n6", "n7", "n8", "radio_valid"):
            if key in result:
                result[key] = float(result[key])
                if not math.isfinite(result[key]):
                    raise ValueError("遥控数据包含非有限数值")
        if "radio_valid" in result and result["radio_valid"] not in (0, 1):
            raise ValueError("遥控接收状态无效")
        if "sd_param_save" in result:
            if result["sd_param_save"] not in ("0", "1"):
                raise ValueError("SD 参数保存状态无效")
            result["sd_param_save"] = int(result["sd_param_save"])
        for ch in range(5, 9):
            levels = f"levels{ch}"
            if levels in result:
                if not re.fullmatch(r"[0-9]{1,5}", result[levels]) or not 0 <= int(result[levels]) <= 65535:
                    raise ValueError("遥控映射档数无效")
                result[levels] = int(result[levels])
            key = f"tune{ch}"
            if key not in result or result[key] in ("OFF", "INVALID"):
                continue
            parts = result[key].split(",")
            if (len(parts) != 5 or not re.fullmatch(r"[A-Za-z0-9_]{1,128}", parts[0])
                    or parts[4] not in ("0", "1")):
                raise ValueError("遥控映射格式无效")
            numbers = tuple(map(float, parts[1:4]))
            if not all(math.isfinite(x) and abs(x) <= 3.40282347e38 for x in numbers):
                raise ValueError("遥控映射数值无效")
            result[key] = (parts[0], *numbers, parts[4] == "1")
    elif kind == "CONFIG":
        binary = result.get("binary") == "2"
        required = ("count", "master", "left_valid", "right_valid")
        if binary:
            _uint32(result, "ms")
        else:
            required += ("roll_a", "ab", "ac", "bd", "ce", "df", "eg")
        if any(key not in result for key in required):
            raise ValueError("构型数据不完整")
        for key in required:
            result[key] = float(result[key])
            if not math.isfinite(result[key]):
                raise ValueError("构型包含非有限数值")
        if result["count"] not in (1, 3, 5, 7):
            raise ValueError("不支持的机数")
        result["count"] = int(result["count"])
        for key in ("master", "left_valid", "right_valid"):
            if result[key] not in (0, 1):
                raise ValueError("构型状态无效")
        if "aircraft_id" in result or "config_valid" in result:
            if "aircraft_id" not in result or "config_valid" not in result:
                raise ValueError("飞机身份字段不完整")
            identity = float(result["aircraft_id"])
            valid = float(result["config_valid"])
            if not math.isfinite(identity) or not identity.is_integer() or not 0 <= identity <= result["count"] or valid not in (0, 1):
                raise ValueError("飞机身份无效")
            if bool(identity) != bool(valid) or bool(result["master"]) != (identity == 1):
                raise ValueError("飞机身份与构型状态不一致")
            result["aircraft_id"], result["config_valid"] = int(identity), int(valid)
        if any(key.startswith(("r_", "p_", "v_")) for key in result):
            for node in range(result["count"]):
                suffix = chr(97 + node)
                if binary and f"v_{suffix}" not in result:
                    continue
                for prefix in ("r", "p", "v"):
                    key = f"{prefix}_{suffix}"
                    if key not in result:
                        raise ValueError("多机姿态字段不完整")
                    result[key] = float(result[key])
                    if not math.isfinite(result[key]):
                        raise ValueError("多机姿态包含非有限数值")
                if result[f"v_{suffix}"] not in (0, 1):
                    raise ValueError("多机姿态有效标志错误")
    elif kind in ("CALIBRATE", "CAL_STATUS"):
        if set(result) != {"sensor", "status", "progress", "error", "storage"}:
            raise ValueError("传感器校准响应字段不完整")
        if result["sensor"] not in ("NONE", "IMU", "AIRSPEED", "ROTATE") or result["status"] not in ("IDLE", "RUNNING", "APPLIED", "FAILED"):
            raise ValueError("传感器校准状态无效")
        progress = float(result["progress"])
        if not math.isfinite(progress) or not progress.is_integer() or not 0 <= progress <= 100:
            raise ValueError("传感器校准进度无效")
        result["progress"] = int(progress)
        if result["storage"] not in ("NONE", "PENDING", "SAVED", "VOLATILE"):
            raise ValueError("传感器校准存储状态无效")
        if result["status"] == "APPLIED" and (progress != 100 or result["error"] != "NONE" or result["storage"] == "NONE"):
            raise ValueError("传感器校准完成状态无效")
        if result["status"] == "FAILED" and result["error"] == "NONE":
            raise ValueError("传感器校准缺少失败原因")
    elif kind == "SYNC":
        _uint32(result, "names")
        _uint32(result, "limit")
        if not 1 <= result["limit"] <= 512:
            raise ValueError("同步上限无效")
        if (result.get("storage") not in ("RAM_ONLY", "PENDING", "SAVED")
                or ("name" in result) != ("value" in result)
                or any(not re.fullmatch(r"[0-9a-f]{1,128}", result.get(k, "")) for k in ("allowed", "checked"))):
            raise ValueError("本机同步列表格式无效")
    elif kind == "RC_MAP":
        if result not in ({"status": "SAVED"}, {"status": "RAM_ONLY"}, {"status": "PENDING"}):
            raise ValueError("遥控映射保存响应无效")
    elif kind == "RC_SAVE":
        if result != {"status": "SAVED"}:
            raise ValueError("遥控校准保存响应无效")
    elif kind == "REBOOT":
        if result != {"status": "REBOOTING"}:
            raise ValueError("重启响应无效")
    else:
        raise ValueError("未知地面站响应")
    return result
