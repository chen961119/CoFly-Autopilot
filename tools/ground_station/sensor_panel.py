"""Read-only sensor snapshots and calibration controls."""
import tkinter as tk
from tkinter import ttk


GPS_MODEL = "CUAV NEO V2"
GPS_RECEIVER = "M8N"  # CAPS reports the receiver family, not the module brand.

SENSORS = {
    "IMU": ("陀螺仪/加速度计", "BMI088", "SPI",
            "保持飞机水平静止约 3 秒，同时校准陀螺仪和加速度计。"),
    "AIRSPEED": ("空速计", "MS4525", "Wire2",
                 "保持空速管两端无压差，避开气流约 2 秒。零点仅本次上电有效，开机时会自动校零。"),
    "ROTATE": ("转角传感器", "MT6701", "Wire1",
               "把关节放在机械零位并保持不动。校准会把当前位置保存为零点。"),
    "GPS": ("卫星定位", GPS_MODEL, "Serial7",
            "CUAV NEO V2 使用 u-blox M8N，接 5GTR7。星数是参与定位解算的数量。GPS 无需校准。"),
}


def sensor_states(caps, times, data, parameters):
    """All timestamps use the flight controller clock, including its uint32 wrap."""
    if caps.get("hil_usb") == "1" or caps.get("imu") == "SIM":
        current = times.get("hil_valid") == "1"
        return {
            "IMU": ("姿态和角速度已注入" if current else "等待仿真", "—"),
            "AIRSPEED": ("空速已注入" if current else "等待仿真", "—"),
            "ROTATE": ("未注入", "—"),
            "GPS": ("未注入", "—"),
        }

    def recent(key):
        stamp = times.get(key, 0)
        return bool(stamp) and (times["ms"] - stamp) % (1 << 32) <= 250

    def connected(key):
        if not times.get(key):
            return "未接线"
        return "正常" if recent(key) else "通讯中断"

    def parameter(name):
        return parameters[name].value if name in parameters else None

    if caps.get("imu") != "BMI088_SPI" or caps.get("imu_sampled") == "0":
        imu = "未启用"
    elif "gyro_ms" in times:
        imu = "正常" if recent("gyro_ms") and recent("accel_ms") else "采样异常"
    else:
        # Older boards don't report FIFO times. Don't present CAPS alone as a live reading.
        imu = "有数据" if "gx" in data and "ax" in data else "未知"
    valid = times.get("imu_calibrated", parameter("imu_calibration_valid"))
    imu_cal = {1: "已校准", 0: "未校准"}.get(valid, "未知")

    if "airspeed_rx_ms" in times:
        air = connected("airspeed_rx_ms")
        if air == "正常" and not recent("pressure_ms"):
            air = "数据异常"
    elif data.get("airspeed_valid") == 1:
        air = "有数据"
    else:
        air = connected("airspeed_ms")
    zeroed = times.get("airspeed_zeroed", int(bool(times["airspeed_ms"])))
    if caps.get("airspeed") != "MS4525":
        air = "未启用"
    rotate = connected("rotate_ms") if caps.get("rotate") == "MT6701" else "未启用"
    zero = times.get("mt_zero", parameter("mt6701_zero"))
    gps = ("未启用", "—")
    if caps.get("gps") == GPS_RECEIVER and "gps_online" in times:
        if not times["gps_online"]:
            gps = ("通讯中断" if times["gps_frames"] else "等待数据", "—")
        else:
            state = "定位有效" if times["gps_valid"] else "质量不足" if times["gps_fix"] in (3, 4) else "等待定位"
            gps = (state, f'{times["gps_sv"]} 星 · {times["gps_baud"]} bps')
    # Like myw, the device stores an angle, not a separate calibration marker.
    return {
        "IMU": (imu, imu_cal if imu != "未启用" else "—"),
        "AIRSPEED": (air, ("已校零" if zeroed else "未校零") if air not in ("未接线", "未启用") else "—"),
        "ROTATE": (rotate, f"零点 {zero:.2f}°" if zero is not None and rotate == "正常" else "—"),
        "GPS": gps,
    }


def gps_diagnostics(times):
    """Use only the current TIMES reply; never show coordinates from an old fix."""
    if "gps_online" not in times:
        return ""
    lines = [f'M8N 有效报文 {times["gps_frames"]} 帧    校验错误 {times["gps_ck"]}    '
             f'串口错误 {times["gps_uart"]}    配置失败 {times["gps_cfg_err"]}']
    if not times["gps_online"]:
        lines.append("定位报文已中断，请检查供电和串口接线。" if times["gps_frames"] else
                     "等待定位报文。请检查供电、共地及 GPS TX 到飞控 RX7 的连线。")
    else:
        fix = {0: "尚未定位", 1: "航位推算", 2: "二维定位", 3: "三维定位", 4: "组合定位",
               5: "仅授时"}.get(times["gps_fix"], "未知定位类型")
        ack = "配置已确认" if times["gps_cfg"] else "配置未完全确认，请检查飞控 TX7 到 GPS RX 的连线"
        lines.append(f"{fix} · {ack}")
        if times["gps_valid"]:
            lines.append(f'纬度 {times["gps_lat_e7"] / 1e7:.7f}°    经度 {times["gps_lon_e7"] / 1e7:.7f}°    '
                         f'海拔 {times["gps_msl"]:.2f} m    地速 {times["gps_speed"]:.2f} m/s')
        elif times["gps_sv"] == 0:
            lines.append("当前没有卫星参与解算。请将天线朝上，放在室外开阔处。")
    return "\n".join(lines) + "\n"


class SensorPanel:
    def __init__(self, page, station):
        self.station = station
        self.pending = False
        self.states = {}
        self.results = {}
        self.gps_detail = ""
        columns = ("传感器类型", "配置型号", "接口", "可用性", "校准 / 状态")
        self.tree = ttk.Treeview(page, columns=columns, show="headings", height=len(SENSORS), selectmode="browse")
        for name, width in zip(columns, (155, 185, 100, 120, 190)):
            self.tree.heading(name, text=name)
            self.tree.column(name, width=width, anchor="center")
        for key, (name, model, bus, _) in SENSORS.items():
            self.tree.insert("", "end", iid=key, values=(name, model, bus, "等待连接", "—"))
        self.tree.pack(fill="x", pady=(0, 18))
        self.tree.selection_set("IMU")
        self.tree.bind("<<TreeviewSelect>>", self.select)
        self.note = tk.StringVar()
        self.progress = tk.DoubleVar()
        ttk.Label(page, textvariable=self.note, wraplength=760, justify="left").pack(anchor="w", pady=(0, 12))
        actions = ttk.Frame(page)
        actions.pack(anchor="w")
        self.button = ttk.Button(actions, text="校准所选传感器", command=station._sensor_action,
                                 style="Primary.TButton", state="disabled")
        self.button.pack(side="left")
        self.refresh_button = ttk.Button(actions, text="刷新状态", command=self.refresh, state="disabled")
        self.refresh_button.pack(side="left", padx=10)
        ttk.Progressbar(page, variable=self.progress, maximum=100).pack(fill="x", pady=16)
        self.describe()

    def selected(self):
        rows = self.tree.selection()
        return rows[0] if rows else None

    def select(self, event):
        self.describe()
        self.station._update_controls()

    def reset(self, state):
        self.gps_detail = ""
        self.states = {key: (state, "—") for key in SENSORS}
        self.results.clear()
        self.draw()

    def enter(self):
        s = self.station
        self.pending = not s.hitl or s._streaming()
        self.reset("仿真模式" if not self.pending else "查询中" if s.connected and not s.reconnecting else "等待连接")

    def refresh(self):
        s = self.station
        if (s.hitl or s.page != "校准" or not s.connected or s.reconnecting or self.pending
                or s.sensor_calibration or s.gcs_pending or s.pending):
            return
        self.pending = True  # The existing request scheduler sends exactly one GCS TIMES.
        self.gps_detail = ""
        self.states = {key: ("查询中", "—") for key in SENSORS}
        self.draw()
        s._update_controls()

    def receive(self, times):
        s = self.station
        self.states = sensor_states(s.caps, times, s.data, {} if s.parameters_stale else s.parameters)
        # A completed job's message remains below the table. Its old label must
        # not hide a newer zero offset or calibration flag from another station.
        if not s.sensor_calibration:
            self.results = {key: (None, progress, note) for key, (_, progress, note) in self.results.items()}
        self.gps_detail = gps_diagnostics(times) if s.caps.get("gps") == GPS_RECEIVER else ""
        self.draw()

    def available(self, key):
        return key != "GPS" and self.states.get(key, ("",))[0] in ("正常", "有数据")

    def result(self, key, status, progress, text):
        if key in SENSORS:
            self.results[key] = (status, progress, text)
            self.draw()

    def draw(self):
        for key, (state, calibration) in self.states.items():
            if key in self.results and self.results[key][0]:
                calibration = self.results[key][0]
            self.tree.item(key, values=(*SENSORS[key][:3], state, calibration))
        self.describe()

    def describe(self):
        key = self.selected()
        if not key:
            self.note.set("请选择传感器。")
            self.progress.set(0)
            return
        note = SENSORS[key][3]
        if key == "GPS":
            note = self.gps_detail + note
        state = self.states.get(key, ("",))[0]
        if state == "未接线":
            note = "启动时未检测到传感器，请断电接好后重新上电。\n" + note
        elif key != "GPS" and state in ("通讯中断", "数据异常", "采样异常"):
            note = "请检查供电和接线，状态变化时自动刷新。\n" + note
        elif state in ("查询失败", "数据过期"):
            note = "请在连接恢复后点击“刷新状态”重新检测。\n" + note
        _, progress, result = self.results.get(key, ("", 0, ""))
        self.note.set(note + ("\n" + result if result else ""))
        self.progress.set(progress)
