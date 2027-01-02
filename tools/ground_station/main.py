"""CoFly Ground Station: USB or 3DR X6 connection for parameters and live data."""
import json
import math
import os
from pathlib import Path
import sys
import time
import tkinter as tk
from tkinter import ttk, messagebox
from serial.tools import list_ports

from simulation import local_port, ports as simulation_ports
from parameter_view import PARAMETER_WIDTHS, ParameterConsole
from parameter_file import SUPPORTED_FILE_VERSIONS
from station_protocol import MODES, decode_fields, imu_sampled
from wing_geometry import ORDERS, configuration_ready, aircraft_attitudes, wing_surfaces, project_wing
from auto_connect import FlightControllerDetector, USB_BAUD, X6_BAUD, flight_controller_port
from radio_calibration import RadioCalibrationDialog
from radio_tuning import RadioTuningPanel
from sensor_panel import SENSORS, SensorPanel
from terminal_filter import AutomaticQueryFilter
from telemetry_monitor import STREAM_KINDS, TelemetryMonitor, record_event
from sd_files import SdFileDialog
from station_style import apply_theme, draw_logo

SETTINGS_PATH = Path(os.environ.get("LOCALAPPDATA", str(Path.home()))) / "CoFly" / "ground_station.json"


class GroundStation(ParameterConsole):
    hitl = False
    def __init__(self, root, settings_path=None):
        self.settings_path = Path(settings_path) if settings_path else SETTINGS_PATH
        self.event_path = self.settings_path.with_name("telemetry.jsonl")
        self.monitor = TelemetryMonitor()
        self.was_online = None
        try:
            settings = json.loads(self.settings_path.read_text(encoding="utf-8"))
            if not isinstance(settings, dict):
                settings = {}
        except (OSError, ValueError):
            settings = {}
        self.theme = tk.StringVar(root, value=settings.get("theme") if settings.get("theme") in ("室内", "室外") else "室内")
        size = settings.get("font_size", 11)
        self.font_size = tk.IntVar(root, value=size if type(size) is int and 9 <= size <= 18 else 11)
        self.auto_connect = tk.BooleanVar(root, value=settings.get("auto_connect") is True)
        self.auto_detector = None
        self.next_link_check = 0
        # Old connection presets are baud hints only. They never select the parser.
        legacy = "radio_baud" if settings.get("link_type") == "3DR X6" else "usb_baud"
        if "baud" in settings:
            settings.setdefault(legacy, settings["baud"])
        self.usb_baud = self._valid_baud(settings.get("usb_baud"), USB_BAUD)
        self.radio_baud = self._valid_baud(settings.get("radio_baud"), X6_BAUD)
        if "radio_baud_default" not in settings and self.radio_baud == 57600:
            self.radio_baud = X6_BAUD
        saved_ports = settings.get("port_bauds", {})
        self.port_bauds = {name: baud for name, baud in saved_ports.items()
                           if type(baud) is int and baud > 0} if isinstance(saved_ports, dict) else {}
        self.auto_next_scan = 0
        self.auto_paused = False
        self.port_identity = None
        self.refresh_pending = False
        self.local_aircraft = "本机"
        self.attitude_cards = {}
        self.attitude_columns = 0
        self.pages = {}
        self.nav = {}
        self.caps = {}
        self.log_error = None
        self.last_heartbeat_ms = None
        self.param_rev = self.cal_rev = None
        self.terminal_filter = AutomaticQueryFilter()
        self.gcs_pending = None
        self.deferred_action = None
        self.reset_confirmation = False
        self.radio_calibration = None
        self.sensor_calibration = None
        self.sd_browser = None
        self.last_data = 0
        self.data = {}
        self.configuration = {}
        self.last_configuration = 0
        self.config_supported = True
        self.auto_probe = True
        self.page = "飞行"
        self._resize_id = self._paint_id = None
        self.metric_vars = {}
        self.action_buttons = []
        super().__init__(root)
        if root == root.winfo_toplevel():
            root.title("CoFly 地面站")
            root.geometry("1280x850")
            root.minsize(1000, 720)
        self.port.set(str(settings.get("port", self.port.get())))
        self.port_box.bind("<<ComboboxSelected>>", self._select_port)
        self._select_port()
        self.apply_appearance(save=False)
        self.show_page("飞行")
        self.station_timer = root.after(200, self._station_tick)

    def _build_widgets(self):
        style = ttk.Style(self.root)
        style.theme_use("clam")
        shell = ttk.Frame(self.root)
        shell.pack(fill="both", expand=True)
        top = ttk.Frame(shell, style="Rail.TFrame", padding=(18, 9))
        top.pack(fill="x")
        self.logo = tk.Canvas(top, width=41, height=30, highlightthickness=0)
        self.logo.pack(side="left", padx=(0, 8))
        ttk.Label(top, text="CoFly", style="Brand.Rail.TLabel").pack(side="left")
        ttk.Label(top, text="HITL / USB · 虚拟输出" if self.hitl else "飞控地面站", style="Muted.Rail.TLabel").pack(side="left", padx=14)
        self.link_label = tk.StringVar(value="● 未连接")
        self.link_badge = ttk.Label(top, textvariable=self.link_label, style="Accent.Rail.TLabel")
        self.link_badge.pack(side="right")
        self.heartbeat_label = tk.StringVar()
        ttk.Label(top, textvariable=self.heartbeat_label, style="Muted.Rail.TLabel").pack(side="right", padx=20)
        footer = ttk.Label(shell, textvariable=self.status, padding=(20, 8), style="Muted.Rail.TLabel")
        footer.pack(side="bottom", fill="x")
        footer.bind("<Configure>", lambda e: footer.configure(wraplength=max(480, e.width-44)))
        body = ttk.Frame(shell)
        body.pack(fill="both", expand=True)
        sidebar = ttk.Frame(body, style="Rail.TFrame", padding=(12, 6))
        sidebar.pack(side="left", fill="y")
        # The shell follows the window immediately. Limit reflow of dense pages
        # during a drag, always applying the most recent viewport size.
        self._viewport = ttk.Frame(body)
        self._viewport.pack(side="left", fill="both", expand=True)
        content = self._content = ttk.Frame(self._viewport, padding=(18, 10))
        self._viewport.bind("<Configure>", self._queue_resize)
        for section, names in (("实时监控", ("飞行",)), ("飞机设置", ("参数", "校准", "遥控器", "串口助手")),
                               ("系统", ("通讯连接", "应用设置"))):
            ttk.Label(sidebar, text=section, style="Section.Rail.TLabel").pack(anchor="w", padx=5, pady=(16, 6))
            ttk.Separator(sidebar, orient="horizontal").pack(fill="x", padx=5, pady=(0, 6))
            for name in names:
                self.nav[name] = ttk.Button(sidebar, text=name, width=11, command=lambda n=name: self.show_page(n))
                self.nav[name].pack(fill="x", pady=2)
                self.pages[name] = ttk.Frame(content)
        content.columnconfigure(0, weight=1)
        content.rowconfigure(0, weight=1)
        self.parameter_parent = self.pages["参数"]
        self._heading(self.pages["串口助手"], "串口助手", "共用通讯连接页的串口 · 接收日志、发送命令与导出记录")
        self.terminal_parent = self.pages["串口助手"]
        self.connection_parent = ttk.Frame(self.pages["通讯连接"], padding=12)
        self._heading(self.pages["通讯连接"], "通讯连接",
                      "选择飞控的 USB 串口和波特率。" if self.hitl else
                      f"每个标签保持一条连接。USB 默认 {USB_BAUD}，X6 默认 {X6_BAUD}。仿真运行后刷新端口，选择对应机号。")
        self.connection_parent.pack(fill="x", pady=12)
        self.connection_parent.columnconfigure(0, weight=1)
        super()._build_widgets()
        self.connect_button.configure(style="Primary.TButton")
        self.sd_download_button = ttk.Button(self.terminal_tools, text="下载 SD 卡内容…", command=self._open_sd_files)
        self.sd_download_button.pack(side="right")
        parameter_actions = ttk.Frame(self.parameter_parent)
        parameter_actions.pack(before=self.parameter_parent.winfo_children()[0], fill="x", pady=(8, 0))
        ttk.Label(parameter_actions, text="飞控参数", style="Title.TLabel").pack(side="left", padx=(0, 20))
        self.parameter_read = self.read_button = ttk.Button(parameter_actions, text="刷新参数", command=self.read_parameters, style="Primary.TButton")
        self.parameter_read.pack(side="left")
        self.parameter_load_file = ttk.Button(parameter_actions, text="从文件读取", command=self.load_parameters_from_file)
        self.parameter_load_file.pack(side="left", padx=8)
        self.parameter_save_file = ttk.Button(parameter_actions, text="保存到文件", command=self.save_parameters_to_file)
        self.parameter_save_file.pack(side="left")
        self.parameter_reset_sd = ttk.Button(parameter_actions, text="恢复 SD 默认参数…", command=self.reset_sd_parameters, style="Caution.TButton")
        self.parameter_reset_sd.pack(side="right")
        self.link_summary = tk.StringVar()
        self.link_details = tk.StringVar()
        self._build_flight()
        self._build_calibration()
        self._build_radio()
        self._build_settings()
        self.device_label = tk.StringVar(value="固件能力尚未识别")
        ttk.Label(self.pages["通讯连接"], textvariable=self.device_label, wraplength=740).pack(anchor="w", padx=12, pady=12)
        version_row = ttk.Frame(self.pages["通讯连接"])
        version_row.pack(fill="x", padx=12, pady=(0, 8))
        ttk.Label(version_row, text="飞控版本（Git）").pack(side="left", padx=(0, 10))
        self.firmware_commit = tk.StringVar(value="等待识别")
        self.version_entry = ttk.Entry(version_row, textvariable=self.firmware_commit, state="readonly",
                                       width=44, font=("Consolas", 11))
        self.version_entry.pack(side="left", fill="x", expand=True)
        actions = ttk.Frame(self.pages["通讯连接"])
        actions.pack(fill="x", padx=12, pady=6)
        self.probe_button = ttk.Button(actions, text="识别固件 / 重试", command=lambda: self._request("CAPS"))
        self.reboot_button = ttk.Button(actions, text="重启飞控", command=lambda: self._request("REBOOT"), state="disabled", style="Caution.TButton")
        self.probe_button.pack(side="left")
        self.reboot_button.pack(side="left", padx=12)
        ttk.Label(actions, text="请先锁定飞机。重启后自动恢复原连接。", style="Muted.TLabel").pack(side="left")
        if not self.hitl:
            panel = ttk.LabelFrame(self.pages["通讯连接"], text="数传质量", padding=12)
            panel.pack(fill="x", padx=12, pady=12)
            ttk.Label(panel, textvariable=self.link_summary, wraplength=760).pack(anchor="w")
            details = ttk.Label(panel, textvariable=self.link_details, anchor="w", justify="left")
            details.pack(fill="x", pady=6)
            details.bind("<Configure>", lambda e: details.configure(wraplength=max(1, e.width - 6)))
            self.log_note = tk.StringVar(value=f"连接事件记录在 {self.event_path}")
            ttk.Label(panel, textvariable=self.log_note, style="Muted.TLabel", wraplength=760).pack(anchor="w")

    @staticmethod
    def _valid_baud(value, default):
        try:
            baud = int(value)
            return baud if baud > 0 else default
        except (ValueError, TypeError, OverflowError):
            return default

    def _select_port(self, _=None):
        if self.auto_detector:
            self.auto_detector.stop()
        default = self.usb_baud if self.hitl or flight_controller_port(self._port_info()) else self.radio_baud
        self.baud.set(str(self.port_bauds.get(self.port.get().strip(), default)))
        if not self.worker and not self.reconnecting:
            self.baud_box.configure(state="disabled" if local_port(self.port.get().strip()) else "normal")

    @property
    def link_name(self):
        if local_port(self.port.get().strip()):
            return "本地"
        if self.direct_usb:
            return "USB"
        return "3DR X6" if getattr(self.framer, "mode", None) == "binary" else "串口"

    def _heading(self, page, title, subtitle):
        ttk.Label(page, text=title, style="Title.TLabel").pack(anchor="w", pady=(12, 6))
        ttk.Label(page, text=subtitle, style="Muted.TLabel", wraplength=740).pack(anchor="w", pady=(0, 18))

    def _build_flight(self):
        outer = self.pages["飞行"]
        self.flight_scroll = tk.Canvas(outer, highlightthickness=0)
        scrollbar = ttk.Scrollbar(outer, orient="vertical", command=self.flight_scroll.yview)
        scrollbar.pack(side="right", fill="y")
        self.flight_scroll.pack(side="left", fill="both", expand=True)
        self.flight_scroll.configure(yscrollcommand=scrollbar.set)
        page = ttk.Frame(self.flight_scroll)
        window = self.flight_scroll.create_window(0, 0, window=page, anchor="nw")
        self.flight_scroll.bind("<Configure>", lambda event: (self.flight_scroll.itemconfigure(window, width=event.width), self._layout_attitude_cards(event.width)))
        page.bind("<Configure>", lambda _: self.flight_scroll.configure(scrollregion=self.flight_scroll.bbox("all")))
        header = ttk.Frame(page)
        header.pack(fill="x", padx=4, pady=(2, 5))
        ttk.Label(header, text="飞行数据", style="Title.TLabel").pack(side="left")
        self.freshness = tk.StringVar(value="等待连接")
        self.fresh_badge = ttk.Label(header, textvariable=self.freshness, style="Accent.TLabel")
        self.fresh_badge.pack(side="right", padx=8)
        if not self.hitl:
            ttk.Label(header, textvariable=self.link_summary, style="Muted.TLabel", wraplength=640).pack(side="left", padx=20)
        self.attitude_grid = ttk.Frame(page)
        self.attitude_grid.pack(fill="x")
        self._sync_attitude_cards(("本机",))
        dashboard = ttk.Frame(page)
        dashboard.pack(fill="x", pady=7)
        groups = (("本机角速度 · °/s", (("gx", "X"), ("gy", "Y"), ("gz", "Z"))),
                  ("本机加速度 · g", (("ax", "X"), ("ay", "Y"), ("az", "Z"))),
                  ("本机速度 / 位置", (("airspeed", "空速 m/s"), ("groundspeed", "地速 m/s"), ("altitude", "高度 m"))),
                  ("飞机状态", (("mode", "模式"), ("locked", "锁定"))))
        for index, (title, metrics) in enumerate(groups):
            card = ttk.Frame(dashboard, style="Card.TFrame", padding=(14, 9))
            ttk.Label(card, text=title, style="Card.TLabel").pack(anchor="w", pady=(0, 4))
            card.grid(row=0, column=index, sticky="nsew", padx=4)
            dashboard.columnconfigure(index, weight=1, uniform="metrics")
            for key, label in metrics:
                row = ttk.Frame(card, style="Card.TFrame")
                row.pack(fill="x", pady=1)
                ttk.Label(row, text=label, style="Muted.Card.TLabel").pack(side="left")
                var = self.metric_vars[key] = tk.StringVar(value="—")
                ttk.Label(row, textvariable=var, style="Value.Card.TLabel").pack(side="right", padx=(4, 0))
        formation = ttk.Frame(page, style="Card.TFrame", padding=(14, 10))
        formation.pack(fill="x", padx=4, pady=4)
        caption = ttk.Frame(formation, style="Card.TFrame")
        caption.pack(fill="x")
        ttk.Label(caption, text="实时构型", style="Card.TLabel").pack(side="left")
        self.configuration_label = tk.StringVar(value="等待多机姿态")
        ttk.Label(caption, textvariable=self.configuration_label, style="Muted.Card.TLabel", wraplength=750).pack(side="left", padx=16)
        self.wings = tk.Canvas(formation, height=195, highlightthickness=0)
        self.wings.pack(fill="x", expand=True)
        self.wings.bind("<Configure>", self._queue_flight_paint)
        ttk.Label(page, text="翼面倾斜表示滚转；机头箭头与虚线零俯仰参考线的偏差表示俯仰。等翼展示意，不代表位置或航向。",
                  style="Muted.TLabel", wraplength=1050).pack(anchor="w", pady=6)

    def _sync_attitude_cards(self, order):
        if tuple(self.attitude_cards) == tuple(order):
            return
        for card in self.attitude_cards.values():
            card["frame"].destroy()
        self.attitude_cards.clear()
        self.attitude_columns = 0
        for column in range(4):
            self.attitude_grid.columnconfigure(column, weight=0)
        columns = min(4, len(order))
        for index, name in enumerate(order):
            frame = ttk.Frame(self.attitude_grid, style="Card.TFrame", padding=12)
            frame.grid(row=index // columns, column=index % columns, sticky="nsew", padx=4, pady=4)
            self.attitude_grid.columnconfigure(index % columns, weight=1, uniform="attitude")
            state = tk.StringVar(value="等待姿态数据")
            caption = ttk.Frame(frame, style="Card.TFrame")
            caption.pack(fill="x", pady=(0, 8))
            ttk.Label(caption, text=name if name == "本机" else f"{name} 机", style="Card.TLabel").pack(side="left")
            ttk.Label(caption, textvariable=state, style="Muted.Card.TLabel").pack(side="right")
            canvas = tk.Canvas(frame, width=190, height=146, highlightthickness=0)
            canvas.pack(fill="x", expand=True)
            text = tk.StringVar(value="滚转 —   俯仰 —\n偏航 —")
            ttk.Label(frame, textvariable=text, anchor="center", justify="center", style="Card.TLabel").pack(fill="x", pady=(8, 0))
            self.attitude_cards[name] = {"frame": frame, "canvas": canvas, "text": text, "state": state}
            canvas.bind("<Configure>", self._queue_flight_paint)
        self._layout_attitude_cards(max(700, self.flight_scroll.winfo_width()))

    def _layout_attitude_cards(self, width):
        if not self.attitude_cards:
            return
        columns = max(1, min(4, len(self.attitude_cards), width // max(230, self.font_size.get() * 24)))
        if columns == self.attitude_columns:
            return
        self.attitude_columns = columns
        for column in range(4):
            self.attitude_grid.columnconfigure(column, weight=1 if column < columns else 0, uniform="attitude" if column < columns else "")
        for index, card in enumerate(self.attitude_cards.values()):
            card["frame"].grid_configure(row=index // columns, column=index % columns)


    def _build_calibration(self):
        page = self.pages["校准"]
        self._heading(page, "传感器校准", "进入本页时读取状态，飞控通知状态变化后自动刷新。校准传感器前请先锁定飞机。")
        self.sensors = SensorPanel(page, self)
        self.action_buttons.append(self.sensors.button)

    def _build_radio(self):
        outer = self.pages["遥控器"]
        self.radio_scroll = tk.Canvas(outer, highlightthickness=0)
        scrollbar = ttk.Scrollbar(outer, orient="vertical", command=self.radio_scroll.yview)
        scrollbar.pack(side="right", fill="y")
        self.radio_scroll.pack(side="left", fill="both", expand=True)
        self.radio_scroll.configure(yscrollcommand=scrollbar.set)
        page = ttk.Frame(self.radio_scroll)
        window = self.radio_scroll.create_window(0, 0, window=page, anchor="nw")
        self.radio_scroll.bind("<Configure>", lambda e: self.radio_scroll.itemconfigure(window, width=e.width))
        page.bind("<Configure>", lambda _: self.radio_scroll.configure(scrollregion=self.radio_scroll.bbox("all")))
        self._heading(page, "遥控器", "CH5–8 可自由映射。主机飞行模式由 flight_mode 决定，0 手动，1 增稳。")
        head = ttk.Frame(page)
        head.pack(fill="x", pady=(0, 6))
        self.radio_label = tk.StringVar(value="接收机：未识别")
        ttk.Label(head, textvariable=self.radio_label).pack(side="left")
        self.radio_calibrate_button = ttk.Button(head, text="校准遥控器", command=self._calibrate_radio, state="disabled")
        self.radio_calibrate_button.pack(side="right")
        self.rc_bars = []
        self.rc_normalized = []
        for index, name in enumerate(("滚转", "俯仰", "油门", "偏航", "辅助1", "辅助2", "辅助3", "辅助4"), 1):
            row = ttk.Frame(page)
            row.pack(fill="x", pady=2)
            ttk.Label(row, text=f"CH{index}  {name}", width=16).pack(side="left")
            bar = ttk.Progressbar(row, maximum=1000)
            bar.pack(side="left", fill="x", expand=True, padx=16)
            var = self.metric_vars[f"rc{index}"] = tk.StringVar(value="— μs")
            ttk.Label(row, textvariable=var, width=12).pack(side="right")
            normalized = tk.StringVar(value="—")
            ttk.Label(row, textvariable=normalized, width=9).pack(side="right")
            self.rc_normalized.append(normalized)
            self.rc_bars.append(bar)
        self.radio_tuning = RadioTuningPanel(page, self)

    def _build_settings(self):
        page = self.pages["应用设置"]
        self._heading(page, "应用设置", "配色、字体大小与自动连接选项，设置自动保存到本机。")
        row = ttk.Frame(page)
        row.pack(fill="x", pady=12)
        ttk.Label(row, text="配色", width=16).pack(side="left")
        for value in ("室内", "室外"):
            ttk.Radiobutton(row, text=value, variable=self.theme, value=value, command=self.apply_appearance).pack(side="left", padx=12)
        row = ttk.Frame(page)
        row.pack(fill="x", pady=12)
        ttk.Label(row, text="字体大小", width=16).pack(side="left")
        box = ttk.Combobox(row, textvariable=self.font_size, values=tuple(range(9, 19)), state="readonly", width=8)
        box.pack(side="left", padx=12)
        box.bind("<<ComboboxSelected>>", lambda _: self.apply_appearance())
        row = ttk.Frame(page)
        row.pack(fill="x", pady=12)
        ttk.Label(row, text="自动连接飞控", width=16).pack(side="left")
        for label, value in (("是", True), ("否", False)):
            ttk.Radiobutton(row, text=label, variable=self.auto_connect, value=value,
                            command=self._change_auto_connect).pack(side="left", padx=12)
        ttk.Label(page, text="开启后自动识别飞控，首次连接优先 USB。意外断线会保留上次读数并重试原端口。手动断开后暂停自动连接，可重新选择“是”恢复。",
                  style="Muted.TLabel", wraplength=850).pack(anchor="w", pady=8)


    def _change_auto_connect(self):
        self.auto_paused = False
        self.auto_next_scan = 0
        if not self.auto_connect.get() and self.auto_detector:
            self.auto_detector.stop()
        self._save_settings()
        self.status.set("自动连接已开启，正在检测 USB / X6" if self.auto_connect.get() else "自动连接已关闭")

    def _auto_connect_tick(self, now):
        if local_port(self.port.get().strip()):
            if self.worker or not (self.reconnecting or (self.auto_connect.get() and not self.auto_paused)):
                return
            if now >= self.auto_next_scan:
                self.auto_next_scan = now + 1
                if self.port.get() in simulation_ports() and not (getattr(self, "fleet", None) and self.fleet.occupied(self)):
                    self._open_worker(int(self.baud.get()))
            return
        if self.reconnecting:
            if not self.worker and now >= self.auto_next_scan:
                self.auto_next_scan = now + 1
                if self.port_identity is None or self._identity(self._port_info()) == self.port_identity:
                    self._open_worker(int(self.baud.get()))
            return
        enabled = self.auto_connect.get() and not self.auto_paused
        if self.auto_detector and not self.auto_detector.is_alive():
            link = self.auto_detector.result
            stopped = self.auto_detector.stopping.is_set()
            self.auto_detector = None
            self.auto_next_scan = now + 2
            if enabled and not stopped and link and not self.worker:
                if getattr(self, "fleet", None) and link.port in self.fleet.busy_ports(self):
                    return
                self.port.set(link.port)
                self.baud.set(str(link.baudrate))
                self._save_settings()
                super().toggle_connection()
                return
        if not enabled or self.worker:
            if self.auto_detector:
                self.auto_detector.stop()
            return
        if not self.auto_detector and now >= self.auto_next_scan:
            self.auto_detector = FlightControllerDetector(self.port.get(), self.usb_baud, self.radio_baud,
                                                          port_bauds=self.port_bauds,
                                                          excluded=self.fleet.busy_ports(self) if hasattr(self, "fleet") else ())
            self.auto_detector.start()
            self._update_controls()

    def toggle_connection(self):
        manual_disconnect = self.worker is not None or self.reconnecting
        if self.auto_detector:
            self.auto_detector.stop()
        if not manual_disconnect and getattr(self, "fleet", None):
            if self.fleet.occupied(self):
                self.status.set("这个端口已在另一个标签连接，请直接切换标签。")
                return
        if manual_disconnect:
            self.auto_paused = True
            self.disconnect()
        else:
            self._save_settings()
            super().toggle_connection()
        if manual_disconnect and self.auto_connect.get():
            self.status.set("已手动断开，自动连接暂停；在应用设置重新选择“是”恢复")

    def _queue_resize(self, event):
        if not self._content.winfo_manager():
            self._fit_content()
            return
        if self._resize_id is not None:
            self.root.after_cancel(self._resize_id)
        self._resize_id = self.root.after(110, self._fit_content)

    def _fit_content(self):
        self._resize_id = None
        self._content.place(x=0, y=0, width=self._viewport.winfo_width(),
                            height=self._viewport.winfo_height())

    def show_page(self, name):
        self._cancel_edit()
        if self.page != name:
            self.pages[self.page].grid_remove()
            if name == "校准":
                self.sensors.enter()
            else:
                self.sensors.pending = False
        self.page = name
        self.sync_due = 0
        self.pages[name].grid(row=0, column=0, sticky="nsew")
        if name in ("飞行", "遥控器"):
            self._render_data()
        elif name == "校准":
            self._update_controls()
        for key, button in self.nav.items():
            button.configure(style="Selected.TButton" if key == name else "Nav.TButton")

    def _queue_flight_paint(self, event=None):
        # DATA, CONFIG and several canvas size changes can arrive in one tick.
        if self.page == "飞行" and self._paint_id is None:
            self._paint_id = self.root.after(16, self._paint_flight)

    def _paint_flight(self):
        self._paint_id = None
        if self.page == "飞行":
            self._draw_horizon()
            self._draw_configuration()

    def apply_appearance(self, save=True):
        dark = self.theme.get() == "室内"
        size = self.font_size.get()
        self.root.winfo_toplevel().minsize(max(1000, size * 90), max(740, size * 57))
        self.colors, rail, stripe = apply_theme(self.root, dark, size)
        bg, panel, fg, muted, accent = self.colors
        draw_logo(self.logo, rail, accent, fg)
        self.tree.tag_configure("alternate", background=stripe)
        if size != getattr(self, "_table_font_size", None):
            self._table_font_size = size
            self._size_group_columns()
            for column, width in zip(self.tree["columns"], PARAMETER_WIDTHS):
                # Let the horizontal scrollbar carry long descriptions at large sizes.
                self.tree.column(column, width=round(width * size / 11),
                                 minwidth=round(210 * size / 11) if column == "description" else
                                 44 if column == "sync" else 70)
        self.terminal.configure(background=panel, foreground=fg, insertbackground=fg, font=("Consolas", size))
        self.flight_scroll.configure(background=bg)
        self.radio_scroll.configure(background=bg)
        self.attitude_columns = 0
        self._layout_attitude_cards(self.flight_scroll.winfo_width())
        self._queue_flight_paint()
        if save:
            if hasattr(self, "fleet"):
                self.fleet.sync_appearance(self)
            self._save_settings()

    def _save_settings(self):
        port = self.port.get().strip()
        baud = self._valid_baud(self.baud.get(), None)
        if port and baud:
            self.port_bauds[port] = baud
        try:
            self.settings_path.parent.mkdir(parents=True, exist_ok=True)
            temporary = self.settings_path.with_suffix(".tmp")
            settings = {
                "theme": self.theme.get(), "font_size": self.font_size.get(),
                "port": port, "port_bauds": self.port_bauds,
                "auto_connect": self.auto_connect.get(),
                "usb_baud": self.usb_baud, "radio_baud": self.radio_baud,
                "radio_baud_default": X6_BAUD,
            }
            temporary.write_text(json.dumps(settings, ensure_ascii=False), encoding="utf-8")
            temporary.replace(self.settings_path)
        except OSError as exc:
            self.status.set(f"设置保存失败：{exc}")

    def _background_poll_pending(self):
        request = self.gcs_pending
        if request is None:
            return False
        if request["verb"] == "SYNC":
            return request.get("automatic", False)
        if request["verb"] == "CAPS":
            # Only periodic checks of an already identified link are transparent.
            return bool(request.get("automatic") and self.caps and not self.reconnecting)
        return request["verb"] in ("DATA", "CONFIG", "TIMES")

    def _update_controls(self):
        super()._update_controls()
        if local_port(self.port.get().strip()):
            self.baud_box.configure(state="disabled")
        if hasattr(self, "parameter_read"):
            idle = (self.connected and not self.reconnecting and self.pending is None
                    and (self.gcs_pending is None or self._background_poll_pending())
                    and self.file_import is None and self.radio_calibration is None
                    and self.sensor_calibration is None and self.deferred_action is None
                    and self.sd_browser is None and not self.reset_confirmation)
            mapping = self.gcs_pending is not None and self.gcs_pending["verb"] == "RC_MAP"
            self.radio_tuning.refresh((idle or mapping) and not self.parameters_stale)
            self.radio_calibrate_button.configure(state="normal" if idle and self.caps.get("radio_calibration") == "SUPPORTED" and self.caps.get("radio") != "DISABLED" else "disabled")
            self._set_button_enabled(self.parameter_read, idle)
            files_ready = idle and not self.parameters_stale and bool(self.parameters) and self.parameter_file_version in SUPPORTED_FILE_VERSIONS
            self._set_button_enabled(self.parameter_load_file, files_ready)
            self._set_button_enabled(self.parameter_save_file, files_ready)
            self._set_button_enabled(self.parameter_reset_sd, idle and self.caps.get("param_reset_sd") == "1")
            self.probe_button.configure(state="normal" if idle else "disabled")
            self.reboot_button.configure(state="normal" if idle and self.caps.get("reboot") == "SUPPORTED" else "disabled")
            sd_ready = (idle and self.direct_usb and self.caps.get("sd_files") == "USB_V1"
                        and self.data.get("locked") == 1 and time.monotonic() - self.last_data <= 2)
            self.sd_download_button.configure(state="normal" if sd_ready else "disabled")
            calibrate = (idle and not self.hitl and self.caps.get("calibration") == "SUPPORTED"
                         and self.sensors.available(self.sensors.selected()) and self.data.get("locked") == 1
                         and time.monotonic() - self.last_data <= 2)
            self.sensors.button.configure(state="normal" if calibrate else "disabled")
            refreshable = idle and not self.hitl and bool(self.caps) and not self.sensors.pending and not self.gcs_pending
            self.sensors.refresh_button.configure(state="normal" if refreshable else "disabled")
        if (self.sd_browser or self.sensor_calibration or self.reset_confirmation
                or (self.pending and self.pending["kind"] == "RESET_SD")):
            self.send_button.configure(state="disabled")
            self.command_box.configure(state="disabled")
            self._cancel_edit()
        badge = ("Warning" if self.reconnecting else "Accent" if self.connected else "Muted") + ".Rail.TLabel"
        if self.link_badge.cget("style") != badge:
            self.link_badge.configure(style=badge)
        self.link_label.set(f"● {self.port.get()}  连接中断 · 正在恢复" if self.reconnecting else
                            f"● {self.link_name}  ·  {self.port.get()}  已连接" if self.connected else
                            "● 自动检测飞控" if self.auto_connect.get() and not self.auto_paused else "● 未连接")

    def reset_sd_parameters(self):
        if self.reset_confirmation:
            return
        if self._defer_for_poll(self.reset_sd_parameters):
            return
        if (not self.connected or self.pending or self.gcs_pending or self.file_import is not None
                or self.radio_calibration or self.sensor_calibration or self.sd_browser):
            return
        if self.data.get("sd_param_save") == 0:
            self.status.set("SD 参数保存已关闭，请先将 sd_param_save_enabled 设为 1 再恢复默认值")
            return
        if self.caps.get("param_reset_sd") != "1":
            self.status.set("当前固件不支持恢复 SD 默认参数，请更新飞控固件后重新识别")
            return
        self._cancel_edit()
        connection_id = self.connection_id
        self.reset_confirmation = True
        self._update_controls()
        try:
            confirmed = messagebox.askyesno(
                "恢复 SD 默认参数 — 风险提示",
                "将使用飞控内置的默认值覆盖全部 SD 参数，并立即写入 SD 卡。\n\n"
                "当前控制增益、舵机方向/行程/中位、遥控器校准等 SD 设置将被覆盖，"
                "未保存的 SD 修改也会丢失。EEPROM 中的机号和传感器校准参数不变。\n\n"
                "本机勾选的参数若有变化，会广播到其他飞机。\n"
                "请先保存参数文件备份，并确保飞机已锁定、电机停转。操作期间请勿断电。\n"
                "默认值不保证适合当前飞机；恢复后须检查控制方向、PWM 范围和遥控器校准，确认安全后再飞行。\n\n"
                "确定恢复全部 SD 默认参数？",
                parent=self.root, icon=messagebox.WARNING, default=messagebox.NO)
        finally:
            self.reset_confirmation = False
            self._update_controls()
        # Native dialogs run the Tk event loop, including disconnect/reconnect events.
        if not self.connected or self.connection_id != connection_id:
            self.status.set("连接已变化，已取消恢复；请重新确认目标飞控")
            return
        if not confirmed:
            self.status.set("已取消恢复，未发送恢复命令")
            return
        if self.file_import is not None or self.caps.get("param_reset_sd") != "1":
            self.status.set("操作状态已变化，请重新确认恢复")
            return
        self._start_request("RESET_SD")

    def _start_request(self, *args):
        if self.reset_confirmation or self.reconnecting:
            return
        if self._defer_for_poll(self._start_request, *args):
            return
        if self.gcs_pending or self.radio_calibration or self.sensor_calibration or self.sd_browser:
            self.status.set("正在接收串口数据，请稍后再试")
            return
        super()._start_request(*args)
        if args[0] == "READ" and self.pending and self.pending["kind"] == "READ":
            self.refresh_pending = False

    def _refresh_after_change(self):
        self.refresh_pending = not self.hitl

    def load_parameters_from_file(self):
        if not self._defer_for_poll(self.load_parameters_from_file):
            super().load_parameters_from_file()

    def save_parameters_to_file(self):
        if not self._defer_for_poll(self.save_parameters_to_file):
            super().save_parameters_to_file()

    def _defer_for_poll(self, callback, *args):
        if self.deferred_action is not None:
            return True
        if self._background_poll_pending():
            self.deferred_action = (callback, args)
            self._update_controls()
            return True
        return False

    def _run_deferred_action(self):
        if self.deferred_action is None or self.gcs_pending is not None:
            return False
        callback, args = self.deferred_action
        self.deferred_action = None
        if self.connected:
            callback(*args)
        self._update_controls()
        return True

    def _calibrate_radio(self):
        if self._defer_for_poll(self._calibrate_radio):
            return
        if self.sd_browser or self.radio_calibration or not self.connected or self.pending or self.gcs_pending or self.file_import:
            return
        if self.data.get("sd_param_save") == 0:
            self.status.set("遥控器校准需要写入 SD 卡，请先将 sd_param_save_enabled 设为 1")
            return
        if time.monotonic() - self.last_data > 0.5 or self.data.get("locked") != 1 or self.data.get("radio_valid") != 1:
            self.status.set("请先锁定飞机并打开遥控器，等待有效实时数据后再校准")
            return
        if messagebox.askokcancel("遥控器校准", "在校准之前，你应该把所有的微调和辅助微调量设为零。\n单击“确定开始校准”。", parent=self.root):
            # Modal dialogs run Tk's event loop; recheck connection/state afterwards.
            if not self.connected or self.data.get("locked") != 1 or self.data.get("radio_valid") != 1:
                self.status.set("连接或遥控状态已变化，请重新开始校准")
                return
            self.radio_calibration = RadioCalibrationDialog(self)
            self._update_controls()

    def _terminal_payload(self, kind, payload):
        if self.hex_display.get() and getattr(self.framer, "mode", None) == "binary":
            return payload
        return self.terminal_filter.feed(kind, payload)

    def _open_sd_files(self):
        if self._defer_for_poll(self._open_sd_files):
            return
        if (self.sd_browser or not self.connected or self.pending or self.gcs_pending or self.file_import
                or self.radio_calibration):
            return
        if not self.direct_usb or self.caps.get("sd_files") != "USB_V1":
            self.status.set("请通过 USB 连接，并更新支持 SD 文件下载的飞控固件")
            return
        if self.data.get("locked") != 1 or time.monotonic() - self.last_data > 2:
            self.status.set("请先锁定飞机，等待锁定状态更新后再打开 SD 文件窗口")
            return
        self._cancel_edit()
        self.sd_browser = SdFileDialog(self)
        self._update_controls()
        self.sd_browser.load("/")

    def send_command(self):
        if (not self.reconnecting and not self.sd_browser and not self.sensor_calibration and not self.reset_confirmation
                and not (self.pending and self.pending["kind"] == "RESET_SD")):
            super().send_command()

    def _request(self, verb, *args, automatic=False):
        if self.reset_confirmation or (self.reconnecting and verb != "CAPS"):
            return
        if self.sensor_calibration and verb not in ("CAL_STATUS", "DATA"):
            return
        if not automatic and verb not in ("DATA", "CONFIG") and self._defer_for_poll(self._request, verb, *args):
            return
        if self.sd_browser or not self.connected or self.pending or self.gcs_pending or self.file_import is not None:
            return
        self.request_id = self.request_id % 0xffffffff + 1
        self.gcs_pending = {"id": self.request_id, "verb": verb, "automatic": automatic,
                            "deadline": time.monotonic() + (10 if verb in ("RC_SAVE", "RC_MAP") else 3)}
        if automatic:
            self.terminal_filter.register(self.request_id, verb)
        self.worker.send((f"GCS {verb} {self.request_id}" + (" " + " ".join(args) if args else "") + "\n").encode("ascii"))
        self._update_controls()

    def save_radio_calibration(self, values):
        self.status.set("正在将已确认的遥控校准参数写入 SD 卡…")
        self._request("RC_SAVE", *values)

    def _sensor_action(self, key=None):
        key = key or self.sensors.selected()
        if self._defer_for_poll(self._sensor_action, key):
            return
        if (self.hitl or self.page != "校准" or self.sensor_calibration or self.radio_calibration
                or self.reconnecting or not self.connected or self.sensors.selected() != key):
            return
        if self.caps.get("calibration") != "SUPPORTED" or not self.sensors.available(key):
            self.status.set("请选择可用的传感器")
            return
        if self.data.get("locked") != 1 or time.monotonic() - self.last_data > 2:
            self.status.set("请先锁定飞机，等待有效实时数据后再校准")
            return
        self._request("CALIBRATE", key)
        if self.gcs_pending and self.gcs_pending["verb"] == "CALIBRATE":
            self.gcs_pending["sensor"] = key
            self.sensors.result(key, "等待确认", 0, "正在请求校准，请保持当前姿态。")

    def _calibration_result(self, values):
        key = values["sensor"]
        progress = values["progress"]
        if key not in SENSORS:
            self.sensor_calibration = None
            return
        sensor = SENSORS[key][0]
        if values["status"] == "RUNNING":
            if self.sensor_calibration is None:
                self.sensor_calibration = {"sensor": key, "deadline": time.monotonic() + 25}
            state = f"校准中 {progress}%"
            text = f"{sensor}正在校准，已完成 {progress}%"
        else:
            self.sensor_calibration = None
            if values["status"] == "APPLIED":
                self._mark_parameters_stale("校准已生效，等待刷新")
                self._refresh_after_change()
                state = {"IMU": "已校准", "AIRSPEED": "已校零", "ROTATE": "已归零"}[key]
                text = (f"{sensor}校准已生效，请等待存储确认后断电" if values["storage"] == "PENDING" else
                        f"{sensor}校准已生效，参数已保存" if values["storage"] == "SAVED" else
                        f"{sensor}已校零，本次上电有效")
            else:
                state = "校准失败"
                reasons = {"KEEP_LEVEL": "请保持飞机水平", "KEEP_STILL": "请保持飞机静止", "KEEP_NO_WIND": "请保持空速管无风",
                           "SENSOR_TIMEOUT": "未采集到足够有效数据，请检查传感器连接", "SENSOR_INVALID": "传感器读数无效，请检查连接",
                           "SAVE_FAILED": "校准参数未被接受，请检查参数服务", "CANCELLED": "状态发生变化，校准已取消"}
                text = f"{sensor}校准未完成，{reasons.get(values['error'], values['error'])}。原校准参数保留。"
        self.sensors.result(key, state, progress, text)
        self.status.set(text)

    def _sensor_request_failed(self, pending):
        if pending["verb"] == "TIMES" and self.page == "校准" and not self.sensors.pending:
            self.sensors.reset("查询失败")
        elif pending["verb"] == "CALIBRATE":
            self.sensors.result(pending.get("sensor"), "未确认", 0, "未取得校准确认，请查看下方提示。")

    def _streaming(self):
        return (not self.hitl or self.caps.get("hil_usb") == "1") and (
            self.caps.get("stream") == "1" or self.monitor.seq is not None)

    def _sync_hil_session(self, values):
        # USB stays open across Run/Stop. The board and the simulation have
        # different tables even though the serial device has not changed.
        if self.caps.get("hil_usb") != "1" or "hil_session" not in values:
            return
        session = int(values["hil_session"])
        tuning = values.get("hil_tuning", "0")
        changed = self.caps.get("hil_tuning") != tuning
        self.caps.update(hil_session=str(session), hil_tuning=tuning)
        if values.get("hil_valid") == "0" and self.data:
            self.data.clear()
            self.last_data = 0
            self._render_data()
        if self.parameter_session is not None and (session != self.parameter_session or changed):
            self.refresh_pending = True
            if not self.parameters_stale:
                self._mark_parameters_stale("仿真会话已切换，正在更新参数")

    def _link_event(self, event, detail=""):
        if self.hitl:
            return
        if not record_event(self.event_path, self.port.get(), self.link_name, event, detail):
            self.log_note.set(f"无法写入连接记录，请检查 {self.event_path}")

    def _apply_sample(self, kind, values):
        if kind == "DATA":
            if not self.parameters_stale and values.get("binary") == "2" and values.get("radio_valid") == 1:
                for ch in range(1, 9):
                    keys = [f"RC{ch}_{s}" for s in ("MIN", "MAX", "TRIM", "REV", "DZ")]
                    if all(k in self.parameters for k in keys):
                        lo, hi, trim, reverse, dz = (self.parameters[k].value for k in keys)
                        dv = values[f"rc{ch}"] - trim
                        span = (hi - trim if dv > 0 else trim - lo) - dz
                        amp = max(0, abs(dv) - dz) / span if span > 0 else 0
                        values[f"n{ch}"] = max(-1, min(1, math.copysign(amp, dv) * reverse))
            if not self.parameters_stale:
                self.radio_tuning.sync_values(values)
            self.data = values
            self.last_data = time.monotonic()
            self._render_data()
            if self.radio_calibration:
                self.radio_calibration.feed(values, self.last_data)
        elif kind == "CONFIG":
            self.configuration = values
            self.last_configuration = time.monotonic()
            if "aircraft_id" in values:
                identity = chr(64 + values["aircraft_id"]) if values["config_valid"] else "未配置"
                wire = "X6 二进制 v2" if values.get("binary") == "2" else "串口协议 v1"
                self.device_label.set(f"当前生效身份：{identity} · {values['count']} 机 · {wire}")
            identity = values.get("aircraft_id", 1 if values["master"] else 0)
            self.local_aircraft = chr(64 + identity) if identity else "本机"
            self._sync_attitude_cards(ORDERS[values["count"]] if identity else ("本机", *ORDERS[values["count"]]))
            self._queue_flight_paint()

    def _observe_revisions(self, values):
        # Coalesce updates while a read, edit, import or calibration is in progress.
        # An old heartbeat need not include either field. Compare by inequality for wrap.
        if "param_rev" in values:
            revision = values["param_rev"]
            if self.param_rev is not None and revision != self.param_rev:
                self.refresh_pending = True
            self.param_rev = revision
        if "cal_rev" in values:
            revision = values["cal_rev"]
            if self.cal_rev is not None and revision != self.cal_rev and self.page == "校准":
                self.sensors.pending = True
            self.cal_rev = revision

    def _receive_stream(self, kind, fields):
        now = time.monotonic()
        if kind == "HEARTBEAT" and getattr(self.framer, "boot_changed", False):
            self.framer.boot_changed = False
            self._suspend_session("飞控已重新启动，正在重新识别", keep_open=True)
        try:
            values = decode_fields(kind, fields)
            if "seq" not in values or not self.monitor.accept(kind, values, now):
                return
            self._sync_hil_session(values)
            if kind == "HEARTBEAT":
                stamp = values["ms"]
                if (self.last_heartbeat_ms is not None and
                        (stamp - self.last_heartbeat_ms) % 2**32 >= 2**31):
                    self.log_error = None
                    self.param_rev = self.cal_rev = None
                self.last_heartbeat_ms = stamp
                self._observe_revisions(values)
            if kind in ("DATA", "CONFIG"):
                self._apply_sample(kind, values)
                if kind == "DATA":
                    self._update_controls()
                    if not self.gcs_pending or self.gcs_pending["verb"] != "RC_MAP":
                        self.radio_tuning.check_echo()
        except (ValueError, IndexError, KeyError, OverflowError) as exc:
            self._link_event("invalid_frame", f"{kind} {exc}")

    def _monitor_tick(self, now):
        if self.hitl and self.caps.get("hil_usb") != "1":
            return
        if self.reconnecting:
            self.heartbeat_label.set("数据已过期")
            return
        if not self.connected or not self._streaming():
            self.heartbeat_label.set("等待心跳" if self.connected and not self.caps else "")
            self.link_summary.set("旧版固件 · 请求模式" if self.connected and self.caps else "")
            self.link_details.set("")
            return
        monitor = self.monitor
        online = monitor.online(now)
        if online is not None and online != self.was_online:
            if online:
                self._link_event("heartbeat_restored" if self.was_online is False else "heartbeat")
            else:
                self._link_event("heartbeat_timeout")
            self.was_online = online
        if online is False and now - self.last_data > 3:
            self._suspend_session("遥测中断，等待飞控恢复", keep_open=True)
            return
        self.heartbeat_label.set("● 飞控在线" if online else
                                 "● 心跳超时" if online is False else "等待心跳")
        if monitor.expire_ping(now):
            self._link_event("timeout", "PING")
        if not monitor.ping and now >= monitor.next_ping and not self.sd_browser:
            self.request_id = self.request_id % 0xffffffff + 1
            slow = monitor.start_ping(self.request_id, now)
            self.terminal_filter.register(self.request_id, "PING")
            self.worker.send(f"GCS PING {self.request_id} {slow}\n".encode("ascii"))
        self.link_summary.set(monitor.summary(now))
        self.link_details.set(monitor.details(now, direct_usb=self.direct_usb))

    def _handle_reply(self, reply):
        request_id, kind, fields = reply
        if not self.hitl and request_id == 0 and kind == "LOG_ERROR":
            if len(fields) != 2 or not all(1 <= len(s) <= 3 and s.isascii() and s.isdigit()
                                           for s in fields):
                return
            node, number = map(int, fields)
            if node > 7 or not 1 <= number <= 999 or self.log_error == (node, number):
                return
            self.log_error = (node, number)
            aircraft = f"{chr(64+node)} 机" if node else "当前飞控"
            message = (f"{aircraft}的飞行日志已停止记录。\n\n"
                       f"datalog{number:03d}.csv 写入失败，重试后仍无法继续记录。\n"
                       "请在断电后检查 SD 卡和剩余空间。")
            self._link_event("log_error", message)
            return
        if request_id == 0 and kind in STREAM_KINDS and (not self.hitl or self._streaming()):
            self._receive_stream(kind, fields)
            return
        if kind == "PING":
            try:
                decode_fields(kind, fields)
            except ValueError:
                return
            self.monitor.complete_ping(request_id, time.monotonic())
            return
        if self.sd_browser and self.sd_browser.transport.handle(reply):
            return
        pending = self.gcs_pending
        if not pending or request_id != pending["id"]:
            return super()._handle_reply(reply)
        self.gcs_pending = None
        if pending["verb"] == "SYNC":
            self.sync_status.set("本机勾选状态未确认")
        try:
            if kind == "ERROR":
                self._sensor_request_failed(pending)
                self.next_link_check = time.monotonic() + 3
                code = fields[0] if fields else "UNKNOWN"
                if pending["verb"] == "RC_SAVE":
                    messagebox.showerror("遥控器校准保存失败", f"飞控拒绝保存校准参数（{code}）。", parent=self.root)
                self.status.set("本机勾选已满，请先取消一项再勾选。" if code == "SYNC_FULL" else
                                "SD 参数保存已关闭，请先将 sd_param_save_enabled 设为 1" if code == "SD_DISABLED" else
                                f"遥控映射未保存，请检查锁定状态、参数范围和 SD 卡（{code}）" if pending["verb"] == "RC_MAP" else
                                f"遥控校准保存失败：{code}；原遥控参数保持不变" if pending["verb"] == "RC_SAVE" else
                                "该接口暂未实现，待下一版本开放；飞控状态未修改。" if code == "NOT_IMPLEMENTED" else
                                "请先锁定飞机，再执行此操作" if code == "LOCK_REQUIRED" else
                                "校准正在进行，请等待完成" if code == "BUSY" else
                                "该传感器不支持校准" if code == "UNSUPPORTED_SENSOR" else
                                "启动时未检测到该传感器，请断电接好后重新上电" if code == "SENSOR_NOT_CONNECTED" else
                                "请先重启飞控使配置生效，再校准" if code == "REBOOT_REQUIRED" else
                                "待保存参数写入失败，已取消重启；请检查存储介质" if code == "SAVE_FAILED" else f"固件拒绝地面站请求：{code}")
                if pending["verb"] == "RC_MAP":
                    self.radio_tuning.cancel_changes()
                if pending["verb"] == "CAPS":
                    if self.reconnecting:
                        self.auto_probe = True
                    self.firmware_commit.set("固件未提供版本号")
                    self.device_label.set("固件不支持地面站协议；参数页仍可使用。请更新固件后重试识别。")
                elif pending["verb"] == "CONFIG":
                    self.config_supported = False
                    self.configuration_label.set("固件不支持构型接口，请更新固件")
            else:
                if kind != pending["verb"]:
                    raise ValueError("回复类型与请求不匹配")
                values = decode_fields(kind, fields)
                self.next_link_check = time.monotonic() + 3
                if kind == "SYNC":
                    self._apply_sync(values, not pending.get("automatic"))
                if kind == "TIMES" and self.page == "校准":
                    self.sensors.receive(values)
                if kind in ("CALIBRATE", "CAL_STATUS"):
                    self._calibration_result(values)
                if kind == "RC_MAP":
                    self.status.set({"SAVED": "映射已保存到飞控 SD 卡",
                                     "PENDING": "映射已在内存生效，等待 SD 保存确认",
                                     "RAM_ONLY": "映射仅在内存生效，SD 参数保存已关闭"}[values["status"]])
                    if not self._streaming():
                        self._request("DATA", automatic=True)
                if kind == "RC_SAVE":
                    self._mark_parameters_stale("遥控器校准已保存，等待刷新")
                    self._refresh_after_change()
                    messagebox.showinfo("遥控器校准", "新参数已写入 SD 卡并生效，地面站将自动刷新参数。", parent=self.root)
                if kind == "REBOOT":
                    self._suspend_session("飞控已接受重启指令，等待原端口恢复")
                    return
                if kind == "CAPS":
                    commit = values.get("git_commit")
                    self.firmware_commit.set(commit if commit and commit != "unknown" else "固件未提供版本号")
                if kind == "CAPS" and (self.reconnecting or not pending.get("automatic") or not self.caps):
                    first = not self.caps
                    self.caps = values
                    if self.page == "校准" and (first or self.reconnecting):
                        self.sensors.enter()
                    wire = "X6 二进制 v2" if values.get("wire") == "2" else ("本地仿真" if self.link_name == "本地" else "串口协议 v1")
                    self.device_label.set(f"CoFly {wire} · {values['imu']} · {values['radio']}")
                    self.radio_label.set(f"接收机：{values['radio']} · 原始 PWM 输入与归一化指令")
                    self.status.set("固件已识别，数据面板已启用")
                    if self.reconnecting:
                        self.reconnecting = False
                        self._link_event("restored")
                        self.refresh_pending = (bool(self.parameters) if self.direct_usb
                                                else self.framer.has_cached_definitions())
                        if not self.refresh_pending:
                            self._mark_parameters_stale("无可用定义缓存，请点击刷新参数")
                    elif first and (not self.hitl or values.get("hil_usb") == "1") and not self.parameters:
                        self.refresh_pending = True
                elif kind in ("DATA", "CONFIG"):
                    self._apply_sample(kind, values)
        except (ValueError, IndexError, KeyError) as exc:
            self._sensor_request_failed(pending)
            if pending["verb"] == "CAPS" and self.reconnecting:
                self.auto_probe = True
            if pending["verb"] == "RC_MAP":
                self.radio_tuning.cancel_changes()
                self.data.clear()
                self._render_data()
            self.status.set(f"地面站响应错误：{exc}")
        self._update_controls()
        if kind == "DATA":
            self.radio_tuning.check_echo()
        if self._run_deferred_action() or self.radio_tuning.submit():
            return
        if kind == "DATA" and not self._streaming() and self.page == "飞行" and self.config_supported:
            self._request("CONFIG", automatic=True)

    def _render_data(self):
        if self.page not in ("飞行", "遥控器"):
            return
        radio = self.page == "遥控器"
        for key, var in self.metric_vars.items():
            if key.startswith("rc") != radio:
                continue
            value = self.data.get(key)
            if key == "mode":
                text = MODES.get(value, "—")
            elif key == "locked":
                text = ("虚拟输出" if self.caps.get("virtual") == "1" else
                        "已锁定" if value == 1 else "未锁定" if value == 0 else "—")
            elif (key in ("ax", "ay", "az") and self.data.get("hil_acc_valid") == "0") or (
                    key.startswith("rc") and self.data.get("hil_raw_rc_valid") == "0"):
                text = "未注入"
            elif key.startswith("rc"):
                text = f"{value:.0f} μs" if value is not None else "— μs"
            elif key in ("gx", "gy", "gz", "ax", "ay", "az") and not imu_sampled(self.caps):
                text = "—"
            else:
                text = f"{value:.2f}" if value is not None else "—"
            if var.get() != text:
                var.set(text)
        if not radio:
            self._queue_flight_paint()
            return
        for index, var in enumerate(self.rc_normalized, 1):
            value = None if self.data.get("hil_normalized_rc_valid") == "0" else self.data.get(f"n{index}")
            var.set(f"{value:+.3f}" if value is not None else "—")
        for index, bar in enumerate(self.rc_bars, 1):
            raw = 1000 if self.data.get("hil_raw_rc_valid") == "0" else self.data.get(f"rc{index}", 1000)
            bar["value"] = max(0, min(1000, raw - 1000))

    def _draw_horizon(self, name=None):
        attitudes = aircraft_attitudes(self.configuration, self.data, self.local_aircraft)
        names = (name,) if name else tuple(self.attitude_cards)
        for aircraft in names:
            card = self.attitude_cards.get(aircraft)
            if not card:
                continue
            values = attitudes.get(aircraft, {})
            def value(key):
                v = values.get(key)
                return f"{v:+.1f}°" if v is not None else "—"
            line = "    " if card["canvas"].winfo_width() > self.font_size.get() * 29 else "\n"
            card["text"].set(f"滚转 {value('roll')}    俯仰 {value('pitch')}{line}偏航 {value('yaw')}")
            valid = values.get("roll") is not None and values.get("pitch") is not None
            card["state"].set(("本机 IMU" if aircraft == self.local_aircraft else "机间姿态 · 偏航未传输") if valid else "未收到有效姿态 / 已过期")
            canvas = card["canvas"]
            canvas.delete("all")
            w, h = max(canvas.winfo_width(), 100), max(canvas.winfo_height(), 100)
            canvas.configure(background="#263442")
            if not valid:
                canvas.create_text(w/2, h/2, text="等待姿态数据", fill="#d1deea")
                continue
            cx, cy = w/2, h/2
            angle = math.radians(values["roll"])
            pitch = max(-60, min(60, values["pitch"])) * h / 120
            extent = max(w, h) * 3
            def point(x, y):
                return (cx + x * math.cos(angle) - (y + pitch) * math.sin(angle),
                        cy + x * math.sin(angle) + (y + pitch) * math.cos(angle))
            for bounds, color in (((-extent,-extent,extent,0),"#236d99"), ((-extent,0,extent,extent),"#825e43")):
                x0,y0,x1,y1=bounds
                canvas.create_polygon(*sum((point(x,y) for x,y in ((x0,y0),(x1,y0),(x1,y1),(x0,y1))),()), fill=color, outline="")
            canvas.create_line(*point(-extent,0), *point(extent,0), fill="white", width=2)
            for tick in (-30,-20,-10,10,20,30):
                y=-tick*h/120
                span = 24 if abs(tick)==20 else 12
                canvas.create_line(*point(-span,y), *point(span,y), fill="#ecf5ff")
                canvas.create_text(*point(40,y), text=str(tick), fill="white", font=("Segoe UI",8))
            for width, color in ((5, "#383532"), (3, "#ffdc66")):
                canvas.create_line(cx-56,cy,cx-14,cy,cx,cy+6,cx+14,cy,cx+56,cy,fill=color,width=width)

    def _draw_configuration(self):
        if not hasattr(self, "wings"):
            return
        canvas = self.wings
        canvas.delete("all")
        bg, panel, fg, muted, accent = self.colors
        canvas.configure(background=panel)
        w, h = max(200, canvas.winfo_width()), max(120, canvas.winfo_height())
        if not configuration_ready(self.configuration):
            if not self.config_supported:
                message = "请更新支持构型接口的固件"
            elif self.configuration and self.configuration.get("config_valid") == 0:
                message = "请在参数页设置飞机编号和数量，然后重启"
            elif self.configuration and not self.configuration["master"]:
                message = "完整构型需连接 A 主机"
            else:
                message = "等待有效的相邻飞机姿态"
            canvas.create_text(w / 2, h / 2, text=message, fill=muted, font=("Microsoft YaHei UI", self.font_size.get()))
            self.configuration_label.set(message)
            return
        surfaces = wing_surfaces(self.configuration, self.data, self.local_aircraft)
        if not surfaces:
            has_pitch = "p_a" in self.configuration or self.configuration.get("binary") == "2"
            message = "等待各机有效姿态，完整构型暂不可用" if has_pitch else "当前固件只有滚转构型，请更新固件以显示俯仰"
            canvas.create_text(w/2,h/2,text=message,fill=muted)
            self.configuration_label.set(message)
            return
        points = [project_wing(p) for surface in surfaces for p in (*surface["corners"], surface["nose"])]
        xmin,xmax=min(p[0] for p in points),max(p[0] for p in points)
        ymin,ymax=min(p[1] for p in points),max(p[1] for p in points)
        scale=min((w-100)/max(.6,xmax-xmin),(h-75)/max(.8,ymax-ymin))
        def screen(point):
            x,y=project_wing(point)
            return w/2+(x-(xmin+xmax)/2)*scale,h/2+(y-(ymin+ymax)/2)*scale
        canvas.create_line(25,h/2,w-25,h/2,fill=muted,dash=(3,6))
        palette={"A":"#ffda64","B":"#75c8f4","C":"#92d9b3","D":"#baa4f2","E":"#f3ab82","F":"#8bc5e6","G":"#e4a5d2"}
        for surface in sorted(surfaces,key=lambda item:item["center"][1],reverse=True):
            name=surface["name"]
            color=palette[name]
            corners=[screen(p) for p in surface["corners"]]
            canvas.create_polygon(*sum(corners,()),fill=color,outline=fg,width=1,tags=("wing",name))
            canvas.create_line(*screen(surface["left"]),*screen(surface["right"]),fill=fg,width=2)
            center = surface["center"]
            level_nose = (center[0], center[1] + .45, center[2])
            canvas.create_line(*screen(center), *screen(level_nose), fill=muted, dash=(3, 3), tags=("pitch_zero", name))
            canvas.create_line(*screen(center),*screen(surface["nose"]),fill=fg,width=2,arrow="last",tags=("nose",name))
            x,_=screen(surface["center"])
            label_y = max(y for _, y in corners) + self.font_size.get() + 5
            canvas.create_text(x,label_y,text=f"{name}  P{surface['pitch']:+.1f}°",fill=fg,
                               font=("Microsoft YaHei UI",max(8,self.font_size.get()-1)),tags=("wing_label",name))
        self.configuration_label.set(f"{self.configuration['count']} 机 · " + "—".join(ORDERS[self.configuration["count"]]) +
                                     " · IMU 滚转 / 俯仰 · 箭头指向机头")

    def _station_tick(self):
        now = time.monotonic()
        if self.sd_browser:
            self.sd_browser.tick()
        self._auto_connect_tick(now)
        self._monitor_tick(now)
        if self.gcs_pending and now > self.gcs_pending["deadline"]:
            self._sensor_request_failed(self.gcs_pending)
            verb = self.gcs_pending["verb"]
            if verb == "SYNC":
                self.sync_status.set("本机勾选状态未确认")
                self.sync_due = now + 1
            self._link_event("timeout", "GCS " + verb)
            self.gcs_pending = None
            if verb == "CAPS" and (self.reconnecting or not self.caps) and not self.hitl:
                self.auto_probe = True
                self.next_link_check = now + 1
            if verb == "RC_MAP":
                self.radio_tuning.cancel_changes()
                self.data.clear()  # Reconcile with telemetry, never repeat an unconfirmed write.
                self._render_data()
            self.status.set("地面站请求超时；请检查固件或重试识别" if verb == "CAPS" else "串口请求超时，结果未确认")
            self._update_controls()
        self._run_deferred_action()
        self.radio_tuning.submit()
        if self.sensor_calibration and now >= self.sensor_calibration["deadline"]:
            key = self.sensor_calibration["sensor"]
            self.sensor_calibration = None
            text = "校准结果未确认，请检查连接。飞控不会自动重复校准。"
            self.sensors.result(key, "未确认", 0, text)
            self.status.set(text)
            self._update_controls()
        if self.radio_calibration and not self.radio_calibration.closed and now - self.last_data > 2:
            self.radio_calibration.cancel("数传数据中断，校准已取消，原参数保持不变")
        if (self.connected and not self.pending and not self.gcs_pending and self.file_import is None
                and self.sd_browser is None and not self.reset_confirmation
                and not (self.radio_calibration and self.radio_calibration.closed)):
            if self.sensor_calibration:
                poll_data = not self._streaming() and now - self.last_data > 0.8
                self._request("DATA" if poll_data else "CAL_STATUS", automatic=True)
            elif self.auto_probe and now >= self.next_link_check:
                self.auto_probe = False
                self._request("CAPS", automatic=True)
            elif self.reconnecting:
                pass  # Wait for the current link's CAPS before allowing new operations.
            elif self.page == "校准" and self.sensors.pending and self.caps and not self.radio_calibration:
                self._request("TIMES", automatic=True)
                if self.gcs_pending and self.gcs_pending["verb"] == "TIMES":
                    self.sensors.pending = False
            elif (self.refresh_pending and not self.radio_calibration and not self.edit_box
                  and (not self.hitl or self._streaming())):
                self.read_parameters()
                if self.pending and self.pending["kind"] == "READ":
                    self.terminal_filter.register(self.pending["id"], "READ")
            elif (self.page == "参数" and self.caps.get("param_sync") == "2" and self.parameters
                  and not self.parameters_stale and not self.radio_calibration and not self.edit_box
                  and not self.hitl and now >= self.sync_due):
                self.sync_due = float("inf")  # One request per refresh or pending local save.
                self._request("SYNC", automatic=True)
            elif self._streaming():
                pass  # Live frames do not consume a request slot.
            elif self.caps and (self.page in ("飞行", "遥控器") or (self.page == "校准" and self.hitl)
                               or (self.page == "参数" and self.caps.get("rc_map") in ("1", "2", "3"))
                               or (self.page == "串口助手" and self.direct_usb and self.caps.get("sd_files") == "USB_V1")
                               or self.radio_calibration):
                self._request("DATA", automatic=True)
            elif self.auto_connect.get() and not self.auto_paused and now >= self.next_link_check:
                self._request("CAPS", automatic=True)
        age = now - self.last_data if self.last_data else float("inf")
        # Allow jitter around a 2 s stream interval for display only. Operations
        # such as reboot and calibration still check their own sample age.
        display_timeout = 3 if self.monitor.low_bandwidth else 2
        fresh = self.connected and not self.reconnecting and age <= display_timeout
        self.freshness.set(f"● 实时  ·  {age:.1f} 秒前" if fresh else
                           "● 数据已过期" if self.data else "等待飞控数据")
        badge = "Accent.TLabel" if fresh else "Warning.TLabel" if self.data else "Muted.TLabel"
        if self.fresh_badge.cget("style") != badge:
            self.fresh_badge.configure(style=badge)
        if self.hitl and not fresh and self.data:
            self.data.clear()
            self._render_data()
            self._update_controls()
        if (self.hitl or fresh) and self.configuration and now - self.last_configuration > display_timeout:
            self.configuration.clear()
            self._queue_flight_paint()
        self.station_timer = self.root.after(200, self._station_tick)

    def _port_info(self):
        try:
            for port in list_ports.comports():
                if port.device.lower() == self.port.get().strip().lower():
                    return port
        except OSError:
            pass
        return None

    @staticmethod
    def _identity(port):
        return (port.vid, port.pid, port.serial_number) if port is not None else None

    def _open_worker(self, baud):
        if not self.reconnecting:
            port = self._port_info()
            self.port_identity = self._identity(port)
            self.direct_usb = self.hitl or bool(local_port(self.port.get().strip())) or flight_controller_port(port)
        super()._open_worker(baud)

    def _transport_lost(self, reason):
        if self.hitl or not (self.connected or self.reconnecting):
            return super()._transport_lost(reason)
        self._suspend_session(reason)

    def _suspend_session(self, reason, *, keep_open=False):
        # Keep only the last verified display. Never resume an operation or
        # let a late acknowledgement complete a request from another worker.
        self.reconnecting = True
        if ((self.pending and self.pending["kind"] in ("SET", "RESET_SD"))
                or (self.gcs_pending and self.gcs_pending["verb"] in ("RC_MAP", "RC_SAVE", "CALIBRATE", "REBOOT"))):
            reason += "。操作结果未确认，请核对，未自动重发"
        if not self.parameters_stale or (self.pending and self.pending["kind"] == "READ"):
            self._mark_parameters_stale("连接中断，数据已过期")
        if keep_open:
            self.file_import = self.pending = None
            self.received_parameters.clear()
            if hasattr(self.framer, "read"):
                self.framer.read = None
                self.framer.writes.clear()
        else:
            self._stop_worker()
        self._reset_transactions()
        if self.page == "校准":
            self.sensors.reset("数据过期")
        self.auto_next_scan = time.monotonic() + 1
        self.freshness.set("数据已过期，等待恢复")
        self.status.set(reason)
        self._update_controls()

    def _reset_transactions(self):
        self.param_rev = self.cal_rev = None
        self.firmware_commit.set("等待识别")
        self.gcs_pending = None
        self.refresh_pending = False
        self.radio_tuning.cancel_changes()
        self.monitor = TelemetryMonitor()
        self.was_online = None
        self.heartbeat_label.set("")
        self.link_summary.set("")
        self.link_details.set("")
        if self.sd_browser:
            self.sd_browser.destroy()
        self.terminal_filter = AutomaticQueryFilter()
        self.next_link_check = 0
        self.sensor_calibration = None
        self.deferred_action = None
        if self.radio_calibration:
            self.radio_calibration.cancel("串口已断开，校准已取消")
        self.auto_probe = True
        self.last_data = self.last_configuration = 0

    def disconnect(self):
        self.log_error = None
        self.last_heartbeat_ms = None
        if self.connected or self.reconnecting:
            self._link_event("disconnected")
        self._reset_transactions()
        self.port_identity = None
        self.auto_next_scan = time.monotonic() + 2
        self.caps.clear()
        self.data.clear()
        self.configuration.clear()
        self.config_supported = True
        super().disconnect()
        self.freshness.set("等待飞控数据")
        self._render_data()
        self.device_label.set("固件能力尚未识别")
        self.radio_label.set("接收机：未识别")
        self.sensors.reset("等待连接")

    def close(self):
        if self.connected:
            self._link_event("closed")
        if self.sd_browser:
            if self.connected and self.worker:
                self.request_id = self.request_id % 0xffffffff + 1
                self.worker.send(f"SD CANCEL {self.request_id}\n".encode("ascii"))
            self.sd_browser.destroy()
        if self.auto_detector:
            self.auto_detector.stop()
            self.auto_detector.join(timeout=0.5)
        self.root.after_cancel(self.station_timer)
        for handle in (self._resize_id, self._paint_id):
            if handle is not None:
                self.root.after_cancel(handle)
        self._save_settings()
        super().close()


def main():
    root = tk.Tk()
    if "--self-test" in sys.argv:
        root.withdraw()
    if "--hitl" in sys.argv:
        from hil_station import HilGroundStation
        station = HilGroundStation(root)
    else:
        from connections import Connections
        station = Connections(root, GroundStation)
    if "--self-test" in sys.argv:
        for view, _ in getattr(station, "sessions", [(station, None)]):
            view.auto_paused = True
        root.after(300, station.close)
    root.mainloop()


if __name__ == "__main__":
    main()
