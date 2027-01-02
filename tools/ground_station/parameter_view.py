"""CoFly Autopilot USB parameter editor and serial terminal. Run: python main.py"""
import codecs
from collections import Counter, deque
import re
from dataclasses import replace
from pathlib import Path
import queue
import sys
import zlib
import time
import tkinter as tk
from tkinter import filedialog, font, messagebox, ttk

try:
    from serial.tools import list_ports
    from serial_worker import SerialWorker
except ImportError as exc:
    raise SystemExit("缺少 pySerial。请运行：python -m pip install -r requirements.txt") from exc
from simulation import LocalWorker, local_port, ports as simulation_ports
from protocol import ReplyFramer, parameter_from_fields, validate_edit, format_value
from parameter_file import FILE_LIMIT, SUPPORTED_FILE_VERSIONS, CrcMismatchError, encode_sd_file, decode_sd_file

MAX_PARAMETERS = 512
PARAMETER_WIDTHS = (100, 222, 52, 76, 108, 156, 86, 300)
OVERVIEW_COLUMNS = ("name", "sync", "dtype", "value", "bounds", "storage", "group", "description")
GROUP_COLUMNS = tuple(key for key in OVERVIEW_COLUMNS if key != "group")

# Navigation is independent of the firmware categories used by RC_MAP and old SD profiles.
DISPLAY_GROUPS = {
    "Attitude": "PID控制", "Configuration": "PID控制",
    "INDI": "增量式控制", "IBS": "增量式控制",
    "Storage": "Aircraft", "IMU Calibration": "Sensor", "Sensors": "Sensor",
    "RC tuning": "Radio",
}
PARAMETER_GROUPS = {
    "airspeed_control_enabled": "Control",
    "roll_pid_lpf_fc": "PID控制", "roll_pid_dot_lpf_fc": "PID控制",
    "V_cruise": "PID控制",
    "pitch_des_local_rate_lpf_fc": "增量式控制",
    "airspeed_lpf_hz": "Sensor",
}
# Localized units and model stages for the live parameter table.
CONTROL_DESCRIPTIONS = {
    "roll_pid_rate_limit_dps": "滚转 PID 目标角速度限幅 (°/s)，等效与分段共用",
    "pitch_pid_rate_limit_dps": "俯仰 PID 目标角速度 q 限幅 (°/s)",
    "indi_pitch_angle_gain": "INDI 俯仰角外环 P (1/s)",
    "indi_pitch_ff_limit_dps": "INDI 目标角导数前馈限幅 (°/s)，低通前",
    "indi_pitch_q_limit_dps": "INDI 目标俯仰角速度 q 限幅 (°/s)",
    "ibs_roll_k1": "IBS 角度误差增益 k1 (1/s)，修正角速度指令",
    "ibs_roll_k2": "IBS 角速度误差增益 k2 (1/s)，修正角加速度指令",
    "ibs_roll_angle_jerk": "IBS 角度指令模型的角加速度上限 (rad/s²)",
    "ibs_roll_angle_h_s": "IBS 角度模型预测步长 (s)，0 跟随实测周期",
    "ibs_roll_rate_jerk": "IBS 角速度模型的角加速度变化率上限 (rad/s³)",
    "ibs_roll_rate_h_s": "IBS 角速度模型预测步长 (s)，0 跟随实测周期",
    "ibs_roll_eff": "IBS 本机同向副翼舵效 ((m/s²)/rad)，三位置共用",
}
GROUP_ORDER = ("Control", "PID控制", "增量式控制", "Airspeed",
               "Radio", "Actuator", "Aircraft", "Sensor", "Debug")


def display_group(p):
    return PARAMETER_GROUPS.get(p.name, DISPLAY_GROUPS.get(p.group, p.group))


def sync_snapshot(parameters, fields):
    # Use the original registry order even if the user sorts or filters the table.
    names = list(parameters)
    signature = zlib.crc32(b"".join(k.encode("ascii") + b"\0" for k in names))
    if signature != fields["names"]:
        raise ValueError("参数表已变化，请重新读取")

    def expand(mask):
        if len(mask) != (len(names) + 3)//4:
            raise ValueError("同步列表长度无效")
        return {name for i, name in enumerate(names) if int(mask[i//4], 16) & (1 << (i%4))}

    allowed, checked = expand(fields["allowed"]), expand(fields["checked"])
    if not checked <= allowed:
        raise ValueError("同步列表包含不支持的参数")
    if len(checked) > fields["limit"]:
        raise ValueError("勾选数量超过本机上限")
    return allowed, checked


class ParameterConsole:
    direct_usb = True

    def __init__(self, root):
        self.root = root
        if root == root.winfo_toplevel():
            root.title("CoFly Autopilot 参数配置与串口助手")
            root.geometry("1160x780")
            root.minsize(760, 520)
        self.events = queue.Queue()
        self.worker = None
        self.connection_id = 0
        self.connected = False
        self.reconnecting = False
        self.parameters_stale = False
        self.request_id = 0
        self.pending = None
        self.parameters = {}
        self.active_group = None
        self._group_counts = None
        self.sync_allowed = set()
        self.sync_checked = set()
        self.sync_limit = None
        self.sync_due = 0
        self.sync_status = tk.StringVar(value="")
        self.parameter_storage = None
        self.parameter_session = None
        self.parameter_file_version = None
        self.parameter_name_limit = 27
        self.file_import = None
        self.received_parameters = {}
        self.framer = ReplyFramer()
        self.decoder = codecs.getincrementaldecoder("utf-8")("replace")
        self.log_file = None
        self.port = tk.StringVar()
        self.baud = tk.StringVar(value="921600")
        self.status = tk.StringVar(value="未连接")
        self.selected_name = tk.StringVar(value="未选择参数")
        self.new_value = tk.StringVar()
        self.edit_box = None
        self.editing_name = None
        self.command = tk.StringVar()
        self.hex_display = tk.BooleanVar(value=False)
        self.sort_column = None
        self.sort_reverse = False
        self.history = deque()
        self.history_size = 0
        self.terminal_chars = 0
        self.display_pending = []
        self.last_display = 0
        self.follow = tk.BooleanVar(value=True)
        self.filter_text = tk.StringVar()
        self._build_widgets()
        self.refresh_ports()
        self._update_controls()
        if root == root.winfo_toplevel():
            root.protocol("WM_DELETE_WINDOW", self.close)
        self.poll_timer = root.after(30, self._poll)

    def _build_widgets(self):
        style = ttk.Style()
        style.theme_use("clam")
        style.configure("Treeview", rowheight=27)
        outer = ttk.Frame(getattr(self, "parameter_parent", self.root),
                          padding=(0, 14, 0, 0) if hasattr(self, "parameter_parent") else 12)
        outer.pack(fill="both", expand=True)
        connection = ttk.Frame(getattr(self, "connection_parent", outer))
        outer.columnconfigure(0, weight=1)
        outer.rowconfigure(2, weight=3)
        connection.grid(row=0, column=0, sticky="ew", pady=(0, 8))
        ttk.Label(connection, text="串口").pack(side="left")
        self.port_box = ttk.Combobox(connection, textvariable=self.port, width=19)
        self.port_box.pack(side="left", padx=8)
        self.refresh_button = ttk.Button(connection, text="刷新", command=self.refresh_ports)
        self.refresh_button.pack(side="left")
        ttk.Label(connection, text="波特率").pack(side="left", padx=(18, 8))
        self.baud_box = ttk.Combobox(connection, textvariable=self.baud, width=10,
                                     values=(57600, 115200, 230400, 500000, 921600))
        self.baud_box.pack(side="left")
        self.connect_button = ttk.Button(connection, text="连接", command=self.toggle_connection)
        self.connect_button.pack(side="left", padx=10)
        self.read_button = self.help_button = None
        if not hasattr(self, "connection_parent"):
            self.read_button = ttk.Button(connection, text="刷新参数", command=self.read_parameters)
            self.read_button.pack(side="left")
            self.help_button = ttk.Button(connection, text="命令说明", command=self.send_help)
            self.help_button.pack(side="left", padx=8)

        if not hasattr(self, "parameter_parent"):
            ttk.Label(outer, textvariable=self.status, wraplength=710).grid(row=1, column=0, sticky="w", pady=(0, 8))
        parameter_area = ttk.Frame(outer)
        parameter_area.grid(row=2, column=0, sticky="nsew")
        self.read_progress = ttk.Frame(parameter_area)
        self.read_progress_text = tk.StringVar()
        self.read_caption = ttk.Label(self.read_progress, textvariable=self.read_progress_text, style="Accent.TLabel")
        self.read_caption.pack(side="left", padx=(0, 16))
        self.read_bar = ttk.Progressbar(self.read_progress, mode="determinate", maximum=100)
        self.read_bar.pack(side="left", fill="x", expand=True)
        search = ttk.Frame(parameter_area)
        self.parameter_search = search
        search.pack(fill="x", pady=(0, 12))
        ttk.Label(search, text="筛选").pack(side="left")
        ttk.Entry(search, textvariable=self.filter_text, width=30).pack(side="left", padx=8)
        ttk.Label(search, textvariable=self.sync_status, style="Muted.TLabel").pack(side="left", padx=6)
        ttk.Label(search, text="双击当前值编辑    Enter 保存    Esc 取消", style="Muted.TLabel").pack(side="right")
        self.filter_text.trace_add("write", lambda *_: self._render_table())
        grid = ttk.Frame(parameter_area)
        grid.pack(fill="both", expand=True)
        self.group_list = ttk.Treeview(grid, columns=("label", "count"), show="headings",
                                       selectmode="browse", height=10)
        self.group_list.heading("label", text="参数分组", anchor="w")
        self.group_list.heading("count", text="项数")
        self.group_list.column("label", stretch=False)
        self.group_list.column("count", stretch=False, anchor="center")
        self.group_list.grid(row=0, column=0, sticky="ns")
        group_scroll = ttk.Scrollbar(grid, orient="vertical", command=self.group_list.yview)
        group_scroll.grid(row=0, column=1, sticky="ns", padx=(0, 10))
        self.group_list.configure(yscrollcommand=group_scroll.set)
        self.group_list.bind("<<TreeviewSelect>>", self._select_group)
        columns = ("group", "name", "sync", "dtype", "value", "bounds", "storage", "description")
        self.tree = ttk.Treeview(grid, columns=columns, displaycolumns=OVERVIEW_COLUMNS,
                                 show="headings", selectmode="browse", height=10)
        for column, label, width in zip(columns, ("分组", "参数名", "同步", "类型", "当前值", "允许范围", "存储", "说明"),
                                        PARAMETER_WIDTHS):
            anchor = "center" if column in ("sync", "dtype", "value", "bounds", "storage") else "w"
            self.tree.heading(column, text=label, anchor=anchor, command=lambda c=column: self._sort_heading(c))
            self.tree.column(column, anchor=anchor, width=width, minwidth=44 if column == "sync" else 70, stretch=column == "description")
        vertical = ttk.Scrollbar(grid, orient="vertical", command=lambda *args: self._scroll_table("y", *args))
        horizontal = ttk.Scrollbar(grid, orient="horizontal", command=lambda *args: self._scroll_table("x", *args))
        self.tree.configure(yscrollcommand=vertical.set, xscrollcommand=horizontal.set)
        self.tree.grid(row=0, column=2, sticky="nsew")
        vertical.grid(row=0, column=3, sticky="ns")
        horizontal.grid(row=1, column=2, sticky="ew")
        grid.rowconfigure(0, weight=1)
        grid.columnconfigure(2, weight=1)
        self._update_groups()
        self.tree.bind("<<TreeviewSelect>>", self._select_parameter)
        self.tree.bind("<Button-1>", self._sync_click)
        self.tree.bind("<Double-1>", self._edit_cell)
        self.tree.bind("<Configure>", lambda _: self._cancel_edit())
        self.tree.bind("<MouseWheel>", lambda _: self._cancel_edit())

        terminal_outer = outer
        terminal_row = 4
        if hasattr(self, "terminal_parent"):
            terminal_outer = ttk.Frame(self.terminal_parent, padding=12)
            terminal_outer.pack(fill="both", expand=True)
            terminal_outer.columnconfigure(0, weight=1)
            terminal_outer.rowconfigure(1, weight=1)
            terminal_row = 0
        else:
            outer.rowconfigure(5, weight=2)
        self.terminal_tools = terminal_tools = ttk.Frame(terminal_outer)
        terminal_tools.grid(row=terminal_row, column=0, sticky="ew", pady=(0, 6))
        ttk.Button(terminal_tools, text="清空", command=lambda: self._clear_terminal()).pack(side="left")
        ttk.Button(terminal_tools, text="导出窗口内容", command=self.export_terminal).pack(side="left", padx=8)
        self.record_button = ttk.Button(terminal_tools, text="记录全部接收", command=self.toggle_recording)
        self.record_button.pack(side="left")
        ttk.Checkbutton(terminal_tools, text="自动滚动", variable=self.follow).pack(side="left", padx=12)
        ttk.Checkbutton(terminal_tools, text="16 进制显示", variable=self.hex_display,
                        command=self._rebuild_terminal).pack(side="left")
        terminal_frame = ttk.Frame(terminal_outer)
        terminal_frame.grid(row=terminal_row + 1, column=0, sticky="nsew")
        self.terminal = tk.Text(terminal_frame, width=1, height=8, wrap="none", state="disabled",
                                background="#18222e", foreground="#e7edf3",
                                insertbackground="white", font=("Consolas", 10))
        terminal_y = ttk.Scrollbar(terminal_frame, command=self.terminal.yview)
        terminal_x = ttk.Scrollbar(terminal_frame, orient="horizontal", command=self.terminal.xview)
        self.terminal.configure(yscrollcommand=terminal_y.set, xscrollcommand=terminal_x.set)
        self.terminal.grid(row=0, column=0, sticky="nsew")
        terminal_y.grid(row=0, column=1, sticky="ns")
        terminal_x.grid(row=1, column=0, sticky="ew")
        terminal_frame.rowconfigure(0, weight=1)
        terminal_frame.columnconfigure(0, weight=1)
        send_area = ttk.Frame(terminal_outer)
        send_area.grid(row=terminal_row + 2, column=0, sticky="ew", pady=(8, 0))
        self.send_frame = send_area
        ttk.Label(send_area, text="发送").pack(side="left")
        self.command_box = ttk.Entry(send_area, textvariable=self.command)
        self.command_box.pack(side="left", fill="x", expand=True, padx=8)
        self.command_box.bind("<Return>", lambda _: self.send_command())
        self.send_button = ttk.Button(send_area, text="发送", command=self.send_command)
        self.send_button.pack(side="left", padx=(8, 0))

    def refresh_ports(self):
        try:
            ports = sorted(list_ports.comports())
            names = [port.device for port in ports]
            if not getattr(self, "hitl", False):
                names.extend(simulation_ports())
            self.port_box["values"] = names
            if not self.port.get() and names:
                self.port.set(names[0])
        except OSError as exc:
            self.status.set(f"枚举串口失败：{exc}")

    def toggle_connection(self):
        if self.worker:
            self.disconnect()
            return
        if not self.port.get().strip():
            self.status.set("请选择串口")
            return
        try:
            baud = int(self.baud.get())
            if baud <= 0:
                raise ValueError
        except ValueError:
            self.status.set("请输入有效波特率")
            return
        self.parameter_storage = None
        self.parameter_session = None
        self.parameters.clear()
        self._clear_sync()
        self._render_table()
        self.selected_name.set("未选择参数")
        self.new_value.set("")
        self._open_worker(baud)

    def _open_worker(self, baud):
        self.connection_id += 1
        self.framer = ReplyFramer()
        self.decoder = codecs.getincrementaldecoder("utf-8")("replace")
        port = self.port.get().strip()
        worker = LocalWorker if local_port(port) else SerialWorker
        self.worker = worker(port, baud, self.events, self.connection_id)
        if not self.direct_usb:
            from x6_link import RadioLink
            self.framer = self.worker.radio = RadioLink(self.worker.commands.put)
        self.worker.start()
        self.status.set("正在恢复原连接…" if self.reconnecting else "正在连接…")
        self._update_controls()

    def _stop_worker(self):
        self.file_import = None
        if self.worker:
            self.worker.stop()
            self.worker.join(timeout=0.75)
        self.worker = None
        self.connected = False
        self.pending = None
        self.received_parameters.clear()
        self.connection_id += 1  # Reject all delayed events from the old worker.

    def _transport_lost(self, reason):
        self.disconnect()
        self.status.set(reason)

    def disconnect(self):
        self._stop_worker()
        self.framer = ReplyFramer()
        self.reconnecting = self.parameters_stale = False
        self.parameter_file_version = None
        self.parameter_name_limit = 27
        self.read_progress.pack_forget()
        self.read_progress_text.set("")
        self.read_bar["value"] = 0
        self.parameter_storage = None
        self.parameter_session = None
        self.parameters.clear()
        self._clear_sync()
        self._render_table()
        self.selected_name.set("未选择参数")
        self.new_value.set("")
        self.status.set("已断开")
        self._update_controls()

    @staticmethod
    def _set_button_enabled(button, enabled):
        state = "normal" if enabled else "disabled"
        if str(button.cget("state")) != state:
            button.configure(state=state)

    def _update_controls(self):
        active = self.worker is not None or self.reconnecting
        state = "normal" if self.connected and not self.reconnecting else "disabled"
        self.connect_button.configure(text="断开" if active else "连接")
        for control in (self.port_box, self.baud_box, self.refresh_button):
            control.configure(state="disabled" if active else "normal")
        self.send_button.configure(state=state)
        self.command_box.configure(state=state)
        if self.help_button is not None:
            self.help_button.configure(state=state)
        idle = self.connected and not self.reconnecting and self.pending is None and self.file_import is None
        if self.read_button is not None and not hasattr(self, "parameter_parent"):
            self._set_button_enabled(self.read_button, idle)
        if self.edit_box is not None and not idle:
            self._cancel_edit()

    def _scroll_table(self, axis, *args):
        self._cancel_edit()
        getattr(self.tree, axis + "view")(*args)

    def _cancel_edit(self, _=None):
        if self.edit_box is not None:
            self.edit_box.destroy()
            self.edit_box = None
        self.editing_name = None

    def _clear_sync(self):
        self.sync_allowed.clear()
        self.sync_checked.clear()
        self.sync_limit = None
        self.sync_due = 0
        self.sync_status.set("")

    def _sync_count(self):
        used = len(self.sync_checked)
        return f"{used}/{self.sync_limit} 项" if self.sync_limit is not None else f"{used} 项"

    def _sync_mark(self, name):
        if name not in self.sync_allowed:
            return ""
        return "☑" if name in self.sync_checked else "☐"

    def _cell_column(self, event):
        if self.tree.identify_region(event.x, event.y) == "cell":
            return self.tree.column(self.tree.identify_column(event.x), "id")

    def _sync_click(self, event):
        if self._cell_column(event) != "sync":
            return
        name = self.tree.identify_row(event.y)
        if (not self.connected or self.reconnecting or self.parameters_stale
                or self.file_import is not None or getattr(self, "caps", {}).get("param_sync") != "2"):
            return "break"
        if name not in self.sync_allowed:
            if self.sync_limit is not None and name in self.parameters:
                self.status.set(f"{name} 由本机独立设置，不支持同步。")
            return "break"
        enable = name not in self.sync_checked
        if enable and self.sync_limit is not None and len(self.sync_checked) >= self.sync_limit:
            self.status.set(f"最多同步 {self.sync_limit} 项，请先取消一项再勾选。")
            return "break"
        if self.pending:
            # Do not broadcast the old value if Enter was pressed just before the click.
            if enable and self.pending["kind"] == "SET" and self.pending["name"] == name:
                self.pending["check_after"] = True
            else:
                self.status.set("请等当前参数操作完成后再勾选。")
            return "break"
        if enable and self.editing_name == name:
            try:
                value = validate_edit(self.parameters[name], self.new_value.get().strip())
            except ValueError as exc:
                self.status.set(str(exc))
                return "break"
            if value != self.parameters[name].value:
                self._start_request("SET", name, value, True)
                return "break"
        self._cancel_edit()
        self.tree.selection_set(name)
        self._request("SYNC", name, "1" if enable else "0")
        return "break"

    def _apply_sync(self, fields, manual):
        allowed, checked = sync_snapshot(self.parameters, fields)
        name = fields.get("name")
        if name is not None:
            if name not in checked:
                raise ValueError("本机勾选回复与参数名不符")
            # The board may have changed since the table was read.
            p = self.parameters[name]
            # An acknowledged snapshot can include SD fields edited only through RC_MAP.
            value = validate_edit(replace(p, read_only=False), fields["value"])
            self.parameters[name] = replace(p, value=value)
            if self.tree.exists(name):
                self.tree.set(name, "value", format_value(value, p.dtype))
            if name in self.tree.selection() and not self.edit_box:
                self.new_value.set(format_value(value, p.dtype))
        self.sync_allowed, self.sync_checked = allowed, checked
        for row in self.tree.get_children():
            self.tree.set(row, "sync", self._sync_mark(row))
        if self.sort_column in ("sync", "value"):
            self._apply_sort()
        self.sync_limit = fields["limit"]
        storage = fields["storage"]
        label = {"RAM_ONLY": "本机仅内存", "PENDING": "本机待写卡", "SAVED": "本机无待保存项"}[storage]
        self.sync_status.set(f"本机勾选 {self._sync_count()} · 勾选即广播 · {label}")
        self.sync_due = time.monotonic() + 2.2 if storage == "PENDING" else float("inf")
        if manual:
            self.status.set(f"本机已勾选 {name}，广播当前值 {fields['value']}。其他飞机的勾选不变。"
                            if name else "已取消本机勾选，各机参数值保持不变。")

    def _edit_cell(self, event):
        if self._cell_column(event) == "value":
            self._begin_cell_edit(self.tree.identify_row(event.y))
            return "break"

    def _begin_cell_edit(self, name):
        self._cancel_edit()
        if (not self.connected or self.reconnecting or self.parameters_stale or self.pending
                or name not in self.parameters or self.parameters[name].read_only):
            return
        bounds = self.tree.bbox(name, "value")
        if not bounds:
            return
        self.tree.selection_set(name)
        self.editing_name = name
        parameter = self.parameters[name]
        self.new_value.set(format_value(parameter.value, parameter.dtype))
        self.edit_box = ttk.Entry(self.tree, textvariable=self.new_value)
        x, y, width, height = bounds
        self.edit_box.place(x=x, y=y, width=width, height=height)
        self.edit_box.bind("<Return>", lambda _: self.write_parameter())
        self.edit_box.bind("<Escape>", self._cancel_edit)
        # Ignore a delayed FocusOut belonging to an editor already replaced.
        self.edit_box.bind("<FocusOut>", lambda event: self._cancel_edit()
                           if event.widget is self.edit_box else None)
        self.edit_box.focus_set()
        self.edit_box.selection_range(0, tk.END)
        self.edit_box.icursor(tk.END)

    def _start_request(self, kind, name=None, value=None, check_after=False):
        if not self.connected or self.reconnecting or self.pending or (kind == "SET" and self.parameters_stale):
            return
        self.request_id = self.request_id % 0xFFFFFFFF + 1
        request_id = self.request_id
        if kind == "READ":
            command = f"PARAM READ {request_id}\n"
        elif kind == "RESET_SD":
            command = f"PARAM RESET_SD {request_id} CONFIRM\n"
        else:
            scope = "" if self.parameter_session is None else f" {self.parameter_session}"
            command = f"PARAM SET {request_id} {name} {format_value(value, self.parameters[name].dtype)}{scope}\n"
        self.pending = {"id": request_id, "kind": kind, "name": name, "check_after": check_after,
                        "deadline": time.monotonic() + (10 if kind == "RESET_SD" else 8), "count": None}
        self.received_parameters = {}
        if kind == "READ":
            self._read_progress(0)
        if kind == "RESET_SD":
            self._mark_parameters_stale("正在恢复默认参数")
        self.worker.send(command.encode("ascii"))
        self.status.set("正在读取参数…" if kind == "READ" else
                        "正在恢复飞控内置默认参数并写入 SD 卡，请勿断电…" if kind == "RESET_SD" else
                        f"正在更新仿真参数 {name}…" if self.parameter_storage in ("PC", "SIM_RAM") else
                        f"正在保存 {name} 到 {self.parameters[name].storage}…")
        self._update_controls()

    def read_parameters(self):
        self._start_request("READ")

    def _refresh_after_change(self):
        self.read_parameters()

    def _read_progress(self, done, *, complete=False):
        total = self.pending["count"]
        if not done:
            self.read_caption.configure(style="Accent.TLabel")
        if not total:
            text, percent = "正在获取参数总数…", 0
        else:
            if not 0 <= done <= total:
                raise ValueError("参数进度超出范围")
            percent = done * 100 // total
            stage = "读取完成" if complete else "等待整表校验" if done == total else "正在读取"
            text = f"{stage}   {done} / {total}   ·   {percent}%"
            if complete:
                snapshot = getattr(self.framer, "last_read", None)
                reused = snapshot and snapshot.id == self.pending["id"] and snapshot.cached
                text += ("   ·   定义匹配，已从飞控重读全部数值" if reused else
                         "   ·   已从飞控读取全部定义和数值")
        self.pending["received"] = done
        self.read_progress_text.set(text)
        self.read_bar["value"] = percent
        if not self.read_progress.winfo_manager():
            self.read_progress.pack(before=self.parameter_search, fill="x", pady=(2, 10))

    def _mark_parameters_stale(self, reason):
        self.parameters_stale = True
        self.read_caption.configure(style="Warning.TLabel")
        self._cancel_edit()
        if self.pending and self.pending["kind"] == "READ":
            reason += f"   {self.pending.get('received', 0)} / {self.pending['count'] or '—'}"
        else:
            self.read_bar["value"] = 0
        self.read_progress_text.set(reason + ("  ·  保留上次读数" if self.parameters else ""))
        self.read_progress.pack(before=self.parameter_search, fill="x", pady=(2, 10))

    def write_parameter(self):
        selection = self.tree.selection()
        if not selection or not self.connected or self.reconnecting or self.parameters_stale or self.pending:
            return
        parameter = self.parameters[selection[0]]
        try:
            value = validate_edit(parameter, self.new_value.get().strip())
        except ValueError as exc:
            self.status.set(str(exc))
            return
        self._start_request("SET", parameter.name, value)

    def _select_parameter(self, _=None):
        selection = self.tree.selection()
        if self.editing_name:
            return
        if selection and selection[0] in self.parameters:
            parameter = self.parameters[selection[0]]
            self.selected_name.set(parameter.name)
            self.new_value.set(format_value(parameter.value, parameter.dtype))
        else:
            self.selected_name.set("未选择参数")
            self.new_value.set("")
        self._update_controls()

    def _size_group_columns(self):
        regular = font.nametofont("TkDefaultFont", root=self.root)
        heading = font.nametofont("TkHeadingFont", root=self.root)
        longest = max((regular.measure(group) for group in self._group_counts), default=0)
        self.group_list.column("label", width=max(heading.measure("参数分组") + 20, longest + 16))
        self.group_list.column("count", width=max(heading.measure("项数") + 18, regular.measure(str(MAX_PARAMETERS)) + 12))

    def _update_groups(self):
        # Use the whole registry for navigation and sync masks, even during a search.
        counts = Counter(display_group(p) for p in self.parameters.values())
        if counts == self._group_counts:
            return
        self._group_counts = counts
        groups = self.group_list
        groups.delete(*groups.get_children())
        current = groups.insert("", "end", iid="overview", values=("总览", len(self.parameters)))
        if self.active_group not in counts:
            self.active_group = None
        order = [g for g in GROUP_ORDER if g in counts]
        order.extend(g for g in counts if g not in GROUP_ORDER)
        for group in order:
            count = counts[group]
            row = groups.insert("", "end", values=(group, count))
            if group == self.active_group:
                current = row
        self._size_group_columns()
        groups.selection_set(current)
        groups.focus(current)
        groups.see(current)

    def _select_group(self, _=None):
        selection = self.group_list.selection()
        if not selection:
            return
        row = selection[0]
        group = None if row == "overview" else self.group_list.set(row, "label")
        if group == self.active_group:
            return
        self.active_group = group
        # Changing groups starts a fresh search. Refreshing values keeps the search.
        self.filter_text.set("")
        self.tree.yview_moveto(0)
        self.tree.xview_moveto(0)

    def _render_table(self):
        self._cancel_edit()
        self._update_groups()
        self.tree.configure(displaycolumns=OVERVIEW_COLUMNS if self.active_group is None else GROUP_COLUMNS)
        selection = self.tree.selection()
        self.tree.delete(*self.tree.get_children())
        text = self.filter_text.get().lower().strip()
        for name, p in self.parameters.items():
            group = display_group(p)
            if self.active_group is not None and group != self.active_group:
                continue
            description = CONTROL_DESCRIPTIONS.get(name, p.description)
            if text and text not in f"{group} {p.group} {name} {description} {p.description}".lower():
                continue
            self.tree.insert("", "end", iid=name, values=(group, name, self._sync_mark(name),
                             p.dtype, format_value(p.value, p.dtype),
                             f"{format_value(p.minimum, p.dtype)} ～ {format_value(p.maximum, p.dtype)}", self._storage_label(p),
                             description))
        self._apply_sort()
        if selection and self.tree.exists(selection[0]):
            self.tree.selection_set(selection[0])

    def _storage_label(self, parameter):
        if self.parameter_storage not in ("PC", "SIM_RAM"):
            return parameter.storage
        if parameter.read_only:
            return "只读"
        enabled = self.parameters.get("sd_param_save_enabled")
        if self.parameter_storage == "PC" and enabled and enabled.value and parameter is not enabled:
            return "电脑"
        return "仿真内存"

    def _sort_heading(self, column):
        self._cancel_edit()
        self.sort_reverse = not self.sort_reverse if self.sort_column == column else False
        self.sort_column = column
        labels = dict(zip(self.tree["columns"], ("分组", "参数名", "同步", "类型", "当前值", "允许范围", "存储", "说明")))
        for key, label in labels.items():
            self.tree.heading(key, text=label + (" ▼" if self.sort_reverse else " ▲") if key == column else label)
        self._apply_sort()

    def _apply_sort(self):
        def key(name):
            p = self.parameters[name]
            if self.sort_column == "sync":
                return (name not in self.sync_checked, name not in self.sync_allowed)
            if self.sort_column == "value":
                return p.value
            if self.sort_column == "bounds":
                return (p.minimum, p.maximum)
            text = (display_group(p) if self.sort_column == "group" else getattr(p, self.sort_column)).casefold()
            return tuple((0, int(part)) if part.isdigit() else (1, part)
                         for part in re.split(r"([0-9]+)", text))
        rows = self.tree.get_children()
        if self.sort_column:
            rows = sorted(rows, key=key, reverse=self.sort_reverse)
        for index, name in enumerate(rows):
            if self.sort_column:
                self.tree.move(name, "", index)
            self.tree.item(name, tags=("alternate",) if index % 2 else ())

    def save_parameters_to_file(self):
        if self.pending or self.file_import is not None or getattr(self, "gcs_pending", None):
            return
        try:
            data = encode_sd_file(self.parameters, self.parameter_name_limit)
            path = filedialog.asksaveasfilename(title="保存 SD 参数到电脑", defaultextension=".cfg",
                                              initialfile="params.cfg", filetypes=[("CoFly 参数", "*.cfg"), ("所有文件", "*.*")])
            if not path:
                return
            Path(path).write_bytes(data)
            self.status.set(f"已保存 {sum(p.storage == 'SD' for p in self.parameters.values())} 项 SD 参数到电脑：{path}（不含 EEPROM 参数）")
        except (ValueError, OSError) as exc:
            self.status.set(f"保存电脑文件失败：{exc}")

    def load_parameters_from_file(self):
        connection = self.connection_id
        if not self.connected or self.pending or self.file_import is not None or self.parameter_file_version not in SUPPORTED_FILE_VERSIONS or getattr(self, "gcs_pending", None):
            self.status.set("请先连接飞控并读取完整参数")
            return
        title = ("导入 SD 参数 · 勾选项会同步到其他飞机" if getattr(self, "caps", {}).get("param_sync") == "2"
                 else "从电脑读取 SD 参数并应用到飞控")
        path = filedialog.askopenfilename(title=title,
                                         filetypes=[("CoFly 参数", "*.cfg"), ("所有文件", "*.*")])
        if not path:
            return
        try:
            with open(path, "rb") as source:
                data = source.read(FILE_LIMIT + 1)
            try:
                values = decode_sd_file(data, self.parameters)
            except CrcMismatchError:
                # Validate every parameter before offering to accept a manual edit.
                values = decode_sd_file(data, self.parameters, allow_crc_mismatch=True)
                if not messagebox.askyesno(
                        "参数文件 CRC 不匹配",
                        "文件内容与 CRC 校验值不匹配，可能经过手动编辑，也可能已损坏。\n\n"
                        "参数名称、类型、范围、完整性及版本检查已通过。\n"
                        "是否继续通过当前串口将这些参数应用到飞控？\n\n"
                        "此操作不会修改电脑上的原文件；重新保存到文件会生成正确的 CRC。",
                        parent=self.root, default=messagebox.NO):
                    self.status.set("已取消文件导入，飞控未修改")
                    return
        except (ValueError, OSError) as exc:
            self.status.set(f"文件导入失败，飞控未修改：{exc}")
            return
        if self.connection_id != connection or self.reconnecting or self.parameters_stale or self.pending:
            self.status.set("连接或参数表已变化，已取消导入")
            return
        self.file_import = {"queue": deque((name, value) for name, value in values.items() if not self.parameters[name].read_only),
                            "done": 0, "ram_only": 0, "pending_save": 0, "acked": False}
        self._next_file_parameter()

    def defer(self, callback, delay="idle"):
        # A connection tab may close before this one-shot callback runs.
        window = self.root.winfo_toplevel()
        window.after(delay, lambda: callback() if self.root.winfo_exists() else None)

    def _next_file_parameter(self):
        importing = self.file_import
        if importing is None:
            return
        # A native file dialog can let Tk deliver an automatic CAPS request.
        # Drain that request before consuming the first queued parameter.
        if getattr(self, "gcs_pending", None):
            self.defer(self._next_file_parameter, 30)
            return
        if not importing["queue"]:
            self.file_import = None
            self.status.set(f"文件导入完成：已确认应用 {importing['done']} 项 SD 参数，{importing.get('pending_save', 0)} 项等待合并保存，{importing['ram_only']} 项仅内存生效")
            self._update_controls()
            return
        name, value = importing["queue"].popleft()
        self.status.set(f"正在导入 {name}，已确认 {importing['done']} 项")
        self._start_request("SET", name, value)

    def _finish_request(self, message, *, read_complete=False):
        if self.pending and self.pending["kind"] == "READ" and not read_complete:
            self._mark_parameters_stale("读取中断，请重新刷新")
        if self.pending and self.pending["kind"] == "RESET_SD":
            self._mark_parameters_stale("参数待刷新")
        importing = self.file_import
        self.pending = None
        self.status.set(message)
        if importing is not None:
            if importing["acked"]:
                importing["acked"] = False
                self._next_file_parameter()
                return
            done = importing["done"]
            self.file_import = None
            self.status.set(f"文件导入已停止，已确认应用 {done} 项；{message}。请重新读取确认；已应用项未撤销")
        self._update_controls()

    def _handle_reply(self, reply):
        request_id, kind, fields = reply
        if request_id == 0 and kind == "STORAGE" and len(fields) == 2:
            medium, result = fields
            if medium in ("SD", "EEPROM") and result in ("SAVED", "FAILED"):
                message = (f"{medium} 参数已合并保存" if result == "SAVED" else
                           f"{medium} 参数保存失败，内存值保留；2 秒后重试，重启可能恢复旧值")
                if medium == "SD" and self.sync_limit is not None:
                    self.sync_due = 0
                if not self.pending and self.file_import is None:
                    self.status.set(message)
            return
        if not self.pending or request_id != self.pending["id"]:
            return
        try:
            if kind == "ERROR" and len(fields) == 2:
                messages = {
                    "SD_DISABLED": "SD 参数保存已关闭，请先将 sd_param_save_enabled 设为 1",
                    "NO_SD": "SD 卡不可用，内存未修改",
                    "SD_WRITE": "SD 保存或读回校验失败，内存未修改",
                    "RANGE": "数值超出范围或不是有效数字",
                    "READ_ONLY": "此参数由固件管理，只能读取",
                    "SESSION_CHANGED": "仿真会话已切换，请刷新参数后再修改",
                    "PC_SAVE_FAILED": "仿真内存已更新，电脑文件未保存。请检查文件是否被外部修改，重新初始化前暂停写入。",
                    "UNCONFIRMED": "本次写入结果未知，请刷新确认，不会自动重发。",
                    "INVALID_GROUP": "与其他参数组合后超出限制，本次修改未生效。",
                    "LOCK_REQUIRED": "请先锁定飞机再修改",
                    "BUSY": "飞控正在访问 SD 文件或校准传感器，请关闭文件窗口并等待校准结束后重试",
                    "SAVE_FAILED": "配置组合无效，或持久存储写入/校验失败；请重新读取",
                }
                self._finish_request("失败：" + messages.get(fields[0], " / ".join(fields)))
            elif self.pending["kind"] == "RESET_SD":
                if (kind != "RESET_SD" or len(fields) != 2 or fields[1] != "SAVED"
                        or not fields[0].isascii() or not fields[0].isdigit()
                        or not 0 < int(fields[0]) <= MAX_PARAMETERS):
                    raise ValueError("恢复确认无效，结果未确认；请重新读取参数，不要重复发送恢复命令")
                restored_count = int(fields[0])
                self._finish_request(f"已恢复并保存 {restored_count} 项 SD 默认参数，正在刷新…")
                self._refresh_after_change()
            elif self.pending["kind"] == "READ":
                if kind == "PROGRESS":
                    self.pending["deadline"] = time.monotonic() + 8
                    self._read_progress(int(fields[0]))
                    self.status.set(f"正在读取参数… {fields[0]} / {self.pending['count'] or '—'}")
                elif kind == "BEGIN" and len(fields) in (4, 5, 7, 8):
                    count = int(fields[1])
                    if not 0 < count <= MAX_PARAMETERS:
                        raise ValueError("参数数量无效")
                    self.pending.update(count=count, file_version=fields[0], storage=fields[2], source=fields[3])
                    if len(fields) == 5:
                        if fields[2] not in ("PC", "SIM_RAM") or not 0 < int(fields[4]) <= 0xffffffff:
                            raise ValueError("仿真参数会话无效")
                        self.pending["session"] = int(fields[4])
                    self._read_progress(0)
                    if len(fields) >= 7:
                        matched, defaults_used, skipped = map(int, fields[4:7])
                        if min(matched, defaults_used, skipped) < 0 or matched + defaults_used != count:
                            raise ValueError("参数迁移统计无效")
                        self.pending["migration_stats"] = (matched, defaults_used, skipped)
                    name_limit = int(fields[7]) if len(fields) == 8 else 27
                    if not 1 <= name_limit <= 128:
                        raise ValueError("参数名称字段宽度无效")
                    self.pending["name_limit"] = name_limit
                    self.received_parameters.clear()
                    self.pending["deadline"] = time.monotonic() + 8
                elif kind == "VALUE" and self.pending["count"] is not None:
                    parameter = parameter_from_fields(fields)
                    if parameter.name in self.received_parameters:
                        raise ValueError("参数响应包含重复名称")
                    self.received_parameters[parameter.name] = parameter
                    # Binary VALUE replies are released together after verification.
                    if getattr(self.framer, "mode", None) != "binary":
                        self._read_progress(len(self.received_parameters))
                    # A complete list can take longer than one X6 timeout.
                    # Timeout measures silence, not total transfer duration.
                    self.pending["deadline"] = time.monotonic() + 8
                elif kind == "END" and len(fields) == 1:
                    if (self.pending["count"] is None or
                            int(fields[0]) != self.pending["count"] or
                            len(self.received_parameters) != self.pending["count"]):
                        raise ValueError("参数响应不完整，请重新读取")
                    self._clear_sync()
                    self.parameters = dict(self.received_parameters)
                    self.parameter_storage = self.pending["storage"]
                    self.parameter_session = self.pending.get(
                        "session", 0 if getattr(self, "caps", {}).get("hil_usb") == "1" else None)
                    self.parameters_stale = False
                    self._read_progress(len(self.parameters), complete=True)
                    self.parameter_file_version = self.pending["file_version"]
                    self.parameter_name_limit = self.pending["name_limit"]
                    self._render_table()
                    pending = self.pending
                    storage = {"PC": "电脑参数文件", "SIM_RAM": "仿真内存", "SD_READY": "SD 就绪"}.get(pending["storage"], "SD 不可用")
                    source = {"PC_FAILED": "电脑保存失败，本机本轮仅可读，显示仿真内存值", "LOADED": "从持久参数加载", "SAVED": "已保存", "DEFAULTS": "源码默认值",
                              "PENDING": "参数已修改，等待合并保存", "RAM_ONLY": "SD 参数保存已关闭，改动只在内存生效",
                              "MIGRATED": "已迁移到新参数表", "MIGRATION_PENDING": "已加载旧值，SD 迁移待完成"}.get(
                        pending["source"], pending["source"])
                    stats = pending.get("migration_stats")
                    if self.parameter_storage in ("PC", "SIM_RAM") and pending["source"] != "PC_FAILED":
                        source = "仅本次仿真生效" if pending["source"] == "RAM_ONLY" else "当前仿真参数"
                    details = (f" · SD 匹配 {stats[0]} / 其余 EEPROM 或默认 {stats[1]} / 跳过旧项 {stats[2]}"
                               if stats and (stats[1] or stats[2]) else "")
                    self._finish_request(f"已读取 {len(self.parameters)} 项 · {storage} · {source}{details}", read_complete=True)
            elif kind == "OK" and len(fields) in (3, 4):
                if len(fields) >= 4:
                    name, dtype, text, saved = fields[:4]
                    if dtype != self.parameters[name].dtype:
                        raise ValueError("写入确认的类型不匹配")
                else:
                    name, text, saved = fields
                if name != self.pending["name"] or saved not in ("SAVED", "RAM_ONLY", "PENDING"):
                    raise ValueError("写入确认内容不匹配")
                if saved == "RAM_ONLY" and self.parameters[name].effect != "IMMEDIATE":
                    raise ValueError("重启参数不能仅修改内存")
                value = validate_edit(self.parameters[name], text)
                self.parameters[name] = replace(self.parameters[name], value=value)
                check_after = self.pending.get("check_after", False)
                self._render_table()
                self.new_value.set(f"{format_value(value, self.parameters[name].dtype)}")
                if self.file_import is not None:
                    self.file_import["done"] += 1
                    self.file_import["ram_only"] += saved == "RAM_ONLY"
                    self.file_import["pending_save"] = self.file_import.get("pending_save", 0) + (saved == "PENDING")
                    self.file_import["acked"] = True
                outcome = {"SAVED": f"{self.parameters[name].storage} 无待保存变动",
                           "PENDING": ("内存已更新，等待合并保存到 SD（最后变动满 2 秒后，解锁时也可保存）"
                                       if self.parameters[name].storage == "SD" else
                                       "等待合并保存到 EEPROM（最后变动后 2 秒）"),
                           "RAM_ONLY": "内存已生效，未持久保存；重启可能恢复旧值"}[saved]
                if self.parameter_storage in ("PC", "SIM_RAM"):
                    outcome = "已保存到电脑参数文件" if saved == "SAVED" else "仅本次仿真生效"
                self._finish_request(f"{name} = {format_value(value, self.parameters[name].dtype)}，{outcome}" + ("；重启后生效" if self.parameters[name].effect == "REBOOT" else ""))
                if check_after:
                    self._request("SYNC", name, "1")
        except (ValueError, KeyError) as exc:
            self._finish_request(f"响应错误：{exc}")

    def send_command(self):
        if not self.connected or not self.command.get():
            return
        self.worker.send((self.command.get() + "\n").encode("utf-8"))

    def send_help(self):
        if self.connected:
            self.worker.send(b"PARAM HELP\n")

    def _append_terminal(self, text):
        if not text:
            return
        self.terminal.configure(state="normal")
        self.terminal.insert("end", text)
        # The raw recording preserves all bytes; the UI keeps recent history.
        lines = int(self.terminal.index("end-1c").split(".")[0])
        if lines > 5000:
            self.terminal.delete("1.0", f"{lines - 5000}.0")
        self.terminal_chars += len(text)
        if self.terminal_chars > 500_000:
            self.terminal.delete("1.0", "end-250000c")
            self.terminal_chars = int(self.terminal.count("1.0", "end-1c", "chars")[0])
        if self.follow.get():
            self.terminal.see("end")
        self.terminal.configure(state="disabled")

    def _clear_terminal(self):
        self.history.clear()
        self.history_size = 0
        self.display_pending.clear()
        self.terminal_chars = 0
        self.decoder = codecs.getincrementaldecoder("utf-8")("replace")
        self.terminal.configure(state="normal")
        self.terminal.delete("1.0", "end")
        self.terminal.configure(state="disabled")

    def _display_bytes(self, kind, payload):
        if self.hex_display.get():
            label = "接收" if kind == "rx" else "发送"
            return "".join(f"[{label}] " + payload[i:i+16].hex(" ").upper() + "\n"
                           for i in range(0, len(payload), 16))
        if kind == "rx":
            return self.decoder.decode(payload)
        return "\n[发送] " + payload.decode("utf-8", errors="replace")

    def _remember_bytes(self, kind, payload):
        payload = self._terminal_payload(kind, payload)
        if not payload:
            return ""
        self.history.append((kind, payload))
        self.history_size += len(payload)
        while self.history_size > 128_000 and self.history:
            self.history_size -= len(self.history.popleft()[1])
        return self._display_bytes(kind, payload)

    def _terminal_payload(self, kind, payload):
        return payload

    def _rebuild_terminal(self):
        self.display_pending.clear()
        self.decoder = codecs.getincrementaldecoder("utf-8")("replace")
        self.terminal.configure(state="normal")
        self.terminal.delete("1.0", "end")
        self.terminal.configure(state="disabled")
        self.terminal_chars = 0
        self._append_terminal("".join(self._display_bytes(kind, payload) for kind, payload in self.history))

    def export_terminal(self):
        path = filedialog.asksaveasfilename(defaultextension=".txt", filetypes=[("文本", "*.txt")])
        if path:
            try:
                Path(path).write_text(self.terminal.get("1.0", "end-1c"), encoding="utf-8")
            except OSError as exc:
                messagebox.showerror("导出失败", str(exc))

    def toggle_recording(self):
        if self.log_file:
            self.log_file.close()
            self.log_file = None
            self.record_button.configure(text="记录全部接收")
            self.status.set("接收记录已保存")
            return
        path = filedialog.asksaveasfilename(defaultextension=".log", filetypes=[("原始串口记录", "*.log")])
        if path:
            try:
                self.log_file = open(path, "ab", buffering=0)
                self.record_button.configure(text="停止记录")
                self.status.set(f"正在记录接收到的全部原始字节：{path}")
            except OSError as exc:
                messagebox.showerror("记录失败", str(exc))

    def _link_event(self, event, detail=""):
        pass  # Optional ground station event log.

    def _poll(self):
        terminal_chunks = []
        poll_start = time.monotonic()
        for _ in range(200):
            if time.monotonic() - poll_start > 0.006:
                break
            try:
                connection_id, kind, payload = self.events.get_nowait()
            except queue.Empty:
                break
            if connection_id != self.connection_id:
                continue
            if kind == "connected":
                self.connected = True
                self._link_event("connected")
                self.status.set("已连接")
                self._update_controls()
            elif kind == "rx":
                if self.log_file:
                    try:
                        self.log_file.write(payload)
                    except OSError as exc:
                        self.log_file.close()
                        self.log_file = None
                        self.record_button.configure(text="记录全部接收")
                        self.status.set(f"接收记录失败：{exc}")
                replies = self.framer.feed(payload)
                if getattr(self.framer, "mode", "text") == "text" or self.hex_display.get():
                    terminal_chunks.append(self._remember_bytes("rx", payload))
                elif replies:
                    visible = "".join("@COFLY\t%d\t%s\t%s\n" % (i, k, "\t".join(f))
                                      for i, k, f in replies if k != "PROGRESS")
                    terminal_chunks.append(self._remember_bytes("rx", visible.encode("utf8")))
                for reply in replies:
                    self._handle_reply(reply)
            elif kind == "tx":
                if getattr(self.framer, "mode", "text") == "text" or self.hex_display.get():
                    terminal_chunks.append(self._remember_bytes("tx", payload))
            elif kind in ("error", "closed") and self.worker:
                reason = "串口已关闭"
                if kind == "error":
                    self._link_event("serial_error", payload)
                    reason = f"串口连接失败或中断：{payload}"
                    terminal_chunks.append(f"\n[连接错误] {payload}\n")
                self._transport_lost(reason)
        if self.connected and hasattr(self.framer, "tick"):
            for reply in self.framer.tick():
                self._handle_reply(reply)
        self.display_pending.extend(terminal_chunks)
        if time.monotonic() - self.last_display >= 0.1:
            self._append_terminal("".join(self.display_pending))
            self.display_pending.clear()
            self.last_display = time.monotonic()
        if self.pending and time.monotonic() > self.pending["deadline"]:
            operation = self.pending["kind"]
            self._link_event("timeout", "PARAM " + operation)
            self._finish_request("恢复结果未确认，请重新读取参数；不要重复发送恢复命令" if operation == "RESET_SD" else
                                 "写入结果未确认，请重新读取参数；不要重复发送写入命令" if operation == "SET"
                                 else "读取超时，请检查固件版本和串口后重新读取")
        self.poll_timer = self.root.after(1 if getattr(self, "sd_browser", None) else 30, self._poll)

    def close(self):
        self.root.after_cancel(self.poll_timer)
        self._stop_worker()
        if self.log_file:
            self.log_file.close()
        self.root.destroy()


def main():
    root = tk.Tk()
    self_test = "--self-test" in sys.argv[1:]
    if self_test:
        root.withdraw()
    console = ParameterConsole(root)
    if self_test:
        root.after(200, console.close)
    root.mainloop()


if __name__ == "__main__":
    main()
