"""One hardware snapshot per visit to the calibration page."""
import tkinter as tk
from tkinter import ttk


SENSORS = {
    "IMU": ("陀螺仪/加速度计", "BMI088", "SPI",
            "保持飞机水平静止约 3 秒，同时校准陀螺仪和加速度计。"),
    "AIRSPEED": ("空速计", "MS4525", "Wire2",
                 "保持空速管两端无压差，避开气流约 2 秒。零点仅本次上电有效，开机时会自动校零。"),
    "ROTATE": ("转角传感器", "MT6701", "Wire1",
               "把关节放在机械零位并保持不动。校准会把当前位置保存为零点。"),
}


def sensor_states(caps, times, data, parameters):
    """All timestamps use the flight controller clock, including its uint32 wrap."""
    if caps.get("hil_usb") == "1":
        current = times.get("hil_valid") == "1"
        return {
            "IMU": ("姿态和角速度已注入" if current else "等待仿真", "—"),
            "AIRSPEED": ("空速已注入" if current else "等待仿真", "—"),
            "ROTATE": ("未注入", "—"),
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
    # Like myw, the device stores an angle, not a separate calibration marker.
    return {
        "IMU": (imu, imu_cal if imu != "未启用" else "—"),
        "AIRSPEED": (air, ("已校零" if zeroed else "未校零") if air not in ("未接线", "未启用") else "—"),
        "ROTATE": (rotate, f"零点 {zero:.2f}°" if zero is not None and rotate == "正常" else "—"),
    }


class SensorPanel:
    def __init__(self, page, station):
        self.station = station
        self.pending = False
        self.states = {}
        self.results = {}
        columns = ("传感器类型", "型号", "接口", "可用性", "校准状态")
        self.tree = ttk.Treeview(page, columns=columns, show="headings", height=3, selectmode="browse")
        for name, width in zip(columns, (190, 110, 85, 120, 150)):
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
        self.button = ttk.Button(page, text="校准所选传感器", command=station._sensor_action,
                                 style="Primary.TButton", state="disabled")
        self.button.pack(anchor="w")
        ttk.Progressbar(page, variable=self.progress, maximum=100).pack(fill="x", pady=16)
        self.describe()

    def selected(self):
        rows = self.tree.selection()
        return rows[0] if rows else None

    def select(self, event):
        self.describe()
        self.station._update_controls()

    def reset(self, state):
        self.states = {key: (state, "—") for key in SENSORS}
        self.results.clear()
        self.draw()

    def enter(self):
        s = self.station
        self.pending = not s.hitl
        self.reset("仿真模式" if s.hitl else "查询中" if s.connected and not s.reconnecting else "等待连接")

    def receive(self, times):
        s = self.station
        self.states = sensor_states(s.caps, times, s.data, {} if s.parameters_stale else s.parameters)
        self.draw()

    def available(self, key):
        return self.states.get(key, ("",))[0] in ("正常", "有数据")

    def result(self, key, status, progress, text):
        if key in SENSORS:
            self.results[key] = (status, progress, text)
            self.draw()

    def draw(self):
        for key, (state, calibration) in self.states.items():
            if key in self.results:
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
        state = self.states.get(key, ("",))[0]
        if state == "未接线":
            note = "启动时未检测到传感器，请断电接好后重新上电。\n" + note
        elif state in ("通讯中断", "数据异常", "采样异常"):
            note = "请检查供电和接线，重新进入本页可再次检测。\n" + note
        elif state in ("查询失败", "数据过期"):
            note = "请在连接恢复后重新进入本页获取传感器状态。\n" + note
        _, progress, result = self.results.get(key, ("", 0, ""))
        self.note.set(note + ("\n" + result if result else ""))
        self.progress.set(progress)
