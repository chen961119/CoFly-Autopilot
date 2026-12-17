"""CH6–8 editor. The controller owns both defaults and the saved mapping."""
from dataclasses import replace
import math
import tkinter as tk
from tkinter import ttk
from protocol import format_value, validate_edit

CHANNELS = range(6, 9)
LABELS = {"OFF": "未分配", "INVALID": "映射无效"}
CODES = {label: key for key, label in LABELS.items()}


def tunable(p):
    return (p.storage == "SD" and p.dtype in ("float", "int")
            and not p.read_only and p.effect == "IMMEDIATE"
            and p.group in {"Attitude", "Control", "Configuration", "INDI", "Airspeed"}
            and p.name not in {"airspeed_min", "airspeed_max", "indi_pitch_up_rad",
                               "indi_pitch_down_rad", "indi_pitch_pwm_to_rad_k"})


def is_switch(p):
    return p.dtype == "int" and (p.minimum, p.maximum) == (0, 1)


def default_mode(p):
    if not p:
        return ""
    if is_switch(p):
        return "开关"
    return "连续" if p.dtype == "float" else "自动"


def level_count(text, p):
    if not p or text == default_mode(p):
        return 0
    digits = text.strip().removesuffix("档").strip()
    if is_switch(p) or not digits.isdecimal() or len(digits) > 5 or not 2 <= int(digits) <= 65535:
        raise ValueError("请选择调节方式或输入 2～65535 的档数")
    return int(digits)


def endpoints(p, low, high, levels):
    a, b = (validate_edit(p, text) for text in (low, high))
    if a == b:
        raise ValueError("两个端点不能相同")
    if levels:
        if not 2 <= levels <= 65535 or is_switch(p):
            raise ValueError("档数无效")
        if p.dtype == "int" and levels > abs(b - a) + 1:
            raise ValueError(f"这两个整数端值最多可分 {abs(b - a) + 1} 档")
    return a, b


def level_preview(p, a, b, levels):
    def label(i):
        value = a + (b - a) * (i / (levels - 1))
        if p.dtype == "int":
            value = math.copysign(math.floor(abs(value) + 0.5), value)
        return format_value(value, p.dtype)
    if levels > 9:
        return f"{label(0)}、{label(1)}、…、{label(levels - 1)}"
    return "、".join(label(i) for i in range(levels))


def encode_mapping(rows, parameters, levels=None):
    levels = levels or {}
    args, used = [], set()
    for channel, (name, low, high) in zip(CHANNELS, rows, strict=True):
        if name != "OFF" and name in used:
            raise ValueError(f"CH{channel} 的目标已被其他通道使用")
        used.add(name)
        if name == "OFF":
            args.extend((name, "0", "0"))
            continue
        if name not in parameters or not tunable(parameters[name]):
            raise ValueError(f"请为 CH{channel} 选择有效目标，或选择未分配")
        try:
            a, b = endpoints(parameters[name], low, high, levels.get(channel, 0))
        except ValueError as exc:
            raise ValueError(f"CH{channel}  {name}  {exc}") from exc
        args.extend((name, format_value(a, parameters[name].dtype), format_value(b, parameters[name].dtype)))
    if any(levels.values()):
        args.extend(str(levels.get(ch, 0)) for ch in CHANNELS)
    return args


class MappingRow:
    def __init__(self, parent, channel, panel):
        self.panel = panel
        self.channel = channel
        row = channel - 5
        ttk.Label(parent, text=f"CH{channel}").grid(row=row, column=0, sticky="w")
        self.target = ttk.Combobox(parent, width=24, state="disabled")
        self.target.bind("<<ComboboxSelected>>", self.select)
        self.low, self.high = tk.StringVar(), tk.StringVar()
        self.entries = [ttk.Entry(parent, textvariable=v, width=9) for v in (self.low, self.high)]
        self.mode = ttk.Combobox(parent, width=7, state="disabled")
        self.mode.bind("<<ComboboxSelected>>", self.preview)
        for widget in (self.mode, *self.entries):
            widget.bind("<KeyRelease>", self.preview)
            widget.bind("<FocusIn>", self.preview)
        self.live = tk.StringVar(value="—")
        for col, widget in enumerate((self.target, self.mode, *self.entries, ttk.Label(parent, textvariable=self.live, width=16)), 1):
            widget.grid(row=row, column=col, sticky="ew", padx=5, pady=3)

    def fields(self):
        name = self.target.get()
        return CODES.get(name, name), self.low.get(), self.high.get()

    def load(self, binding):
        name, a, b = binding
        self.target.set(LABELS.get(name, name))
        levels = self.panel.saved_levels.get(self.channel, 0)
        p = self.panel.station.parameters.get(name)
        self.mode.set(f"{levels} 档" if levels else default_mode(p))
        self.parameter = p
        self.low.set(a)
        self.high.set(b)

    def preview(self, event=None):
        name, low, high = self.fields()
        p = self.panel.station.parameters.get(name)
        if not p:
            return
        try:
            levels = level_count(self.mode.get(), p)
            if not levels:
                hint = ("开关阈值 0.2" if name == "brake_enabled" else "开关阈值 0") if is_switch(p) else "可从下拉列表选档，也可直接输入档数"
            elif not low or not high:
                hint = "填写两个端值后可预览各档数值"
            else:
                a, b = endpoints(p, low, high, levels)
                hint = f"{levels} 档    {level_preview(p, a, b, levels)}"
        except ValueError as exc:
            hint = str(exc)
        self.panel.preview_text.set(f"CH{self.channel}  {name}    {hint}")

    def select(self, event):
        name = self.fields()[0]
        self.mode.set(default_mode(self.panel.station.parameters.get(name)))
        self.panel.preview_text.set("")
        self.low.set("")
        self.high.set("")
        self.panel.update_entries()
        p = self.panel.station.parameters.get(name)
        if p and p.dtype == "int":
            lo, hi = p.minimum, p.maximum
            if name == "brake_enabled":
                lo, hi = hi, lo
            self.low.set(format_value(lo, p.dtype))
            self.high.set(format_value(hi, p.dtype))
        if p:
            self.preview()
            self.panel.station.status.set(
                f"CH{self.channel}  {name} ({p.dtype})    当前值 {format_value(p.value, p.dtype)}    "
                f"范围 {format_value(p.minimum, p.dtype)} ～ {format_value(p.maximum, p.dtype)}    {p.description}")


class RadioTuningPanel:
    def __init__(self, page, station):
        self.station = station
        self.saved = None
        self.saved_levels = {}
        self.preview_text = tk.StringVar()
        self.enabled = False
        self.options = ()
        head = ttk.Frame(page)
        head.pack(fill="x", pady=(14, 5))
        ttk.Label(head, text="辅助通道映射", style="Accent.TLabel").pack(side="left")
        self.save = ttk.Button(head, text="保存到飞控 SD 卡", command=self.submit)
        self.reset = ttk.Button(head, text="撤销编辑", command=self.restore)
        self.read = ttk.Button(head, text="读取参数", command=station.read_parameters)
        for button in (self.save, self.reset, self.read):
            button.pack(side="right", padx=4)
        table = ttk.Frame(page)
        table.pack(fill="x")
        table.columnconfigure(1, weight=1)
        table.columnconfigure(5, weight=1)
        for i, label in enumerate(("通道", "目标参数", "调节方式", "−1 端值", "+1 端值", "飞控当前值")):
            ttk.Label(table, text=label, style="Muted.TLabel").grid(row=0, column=i, sticky="w", padx=4)
        self.rows = [MappingRow(table, ch, self) for ch in CHANNELS]
        ttk.Label(page, textvariable=self.preview_text, style="Accent.TLabel", wraplength=740).pack(anchor="w", pady=(5, 0))
        self.note = tk.StringVar()
        ttk.Label(page, textvariable=self.note, style="Muted.TLabel", wraplength=740).pack(anchor="w", pady=5)

    def restore(self):
        self.preview_text.set("")
        for row, binding in zip(self.rows, self.saved or [("", "", "")] * len(CHANNELS)):
            row.load(binding)
        self.update_entries()

    def update_entries(self):
        for row in self.rows:
            available = self.station.caps.get("radio") == "SBUS" or row.channel <= 6
            row.target.configure(state="readonly" if self.enabled and available else "disabled")
            p = self.station.parameters.get(row.fields()[0])
            edit = self.enabled and available and p is not None
            if p and not getattr(row, "parameter", None) and not row.mode.get():
                row.mode.set(default_mode(p))
            row.parameter = p
            selectable = edit and self.station.caps.get("rc_map") == "2" and not is_switch(p)
            if selectable:
                choices = [default_mode(p)] + [f"{n} 档" for n in (2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 21)
                                              if p.dtype == "float" or n <= p.maximum - p.minimum + 1]
                row.mode.configure(values=choices)
            row.mode.configure(state="normal" if selectable else "disabled")
            for entry in row.entries:
                entry.configure(state="normal" if edit else "disabled")

    def refresh(self, idle):
        s = self.station
        supported = s.caps.get("rc_map") in ("1", "2") and s.caps.get("radio") != "DISABLED"
        ready = supported and "sd_param_save" in s.data and all(f"tune{ch}" in s.data for ch in CHANNELS)
        self.enabled = bool(idle and ready and s.parameters and s.data.get("locked") == 1)
        options = (LABELS["OFF"],
                   *sorted((p.name for p in s.parameters.values() if tunable(p)), key=str.lower))
        if options != self.options:
            self.options = options
            for row in self.rows:
                row.target.configure(values=options)
        snapshot = []
        for row in self.rows:
            item = s.data.get(f"tune{row.channel}") if ready else None
            if isinstance(item, tuple):
                name, a, b, value, active = item
                snapshot.append((name, format_value(a), format_value(b)))
                prefix = "" if row.fields()[0] == name else f"{name}  "
                row.live.set(prefix + format_value(value) + ("" if active else "（未接收）"))
            else:
                snapshot.append((item, "", ""))
                row.live.set(LABELS.get(item, "—"))
        # Repeated telemetry must not overwrite partially edited endpoints.
        levels = {ch: s.data[f"levels{ch}"] for ch in CHANNELS
                  if s.data.get(f"levels{ch}") and isinstance(s.data.get(f"tune{ch}"), tuple)}
        if ready and (snapshot != self.saved or levels != self.saved_levels):
            self.saved_levels = levels
            self.saved = snapshot
            self.restore()
        elif not s.connected:
            self.saved = None
            self.saved_levels.clear()
            self.restore()
        self.update_entries()
        self.read.configure(state="normal" if idle and supported else "disabled")
        self.reset.configure(state="normal" if self.enabled else "disabled")
        saving = s.data.get("sd_param_save") == 1
        self.save.configure(state="normal" if self.enabled else "disabled",
                            text="保存到飞控 SD 卡" if saving else "应用到飞控内存" if ready else "应用映射")
        storage = "停止调节 2 秒后写入 SD 卡" if saving else "SD 参数保存已关闭，改动仅在内存生效"
        self.note.set("连接飞控后读取映射" if not s.caps else
                      "当前固件或接收机不支持映射" if not supported else
                      "等待飞控返回映射…" if not ready else
                      f"飞机已解锁，仅显示当前映射。{storage}。" if not s.data.get("locked") else
                      f"请先读取参数，再选择调节目标。{storage}。" if not s.parameters else
                      f"端值可反向。拨动通道后修改参数，{storage}。")

    def sync_values(self, data):
        """Refresh the parameter view and file export without disturbing an edit."""
        s = self.station
        for channel in CHANNELS:
            item = data.get(f"tune{channel}")
            if not isinstance(item, tuple):
                continue
            name, _, _, value, _ = item
            p = s.parameters.get(name)
            if p and tunable(p):
                text = format_value(value, p.dtype)
                if text == format_value(p.value, p.dtype):
                    continue
                s.parameters[name] = replace(p, value=validate_edit(p, text))
                if s.tree.exists(name):
                    s.tree.set(name, "value", text)

    def submit(self):
        if not self.enabled:
            return
        rows = [r.fields() for r in self.rows]
        try:
            levels = {}
            for row in self.rows:
                p = self.station.parameters.get(row.fields()[0])
                count = level_count(row.mode.get(), p)
                if count:
                    levels[row.channel] = count
            args = encode_mapping(rows, self.station.parameters, levels)
        except ValueError as exc:
            self.station.status.set(str(exc))
            return
        if rows == self.saved and levels == self.saved_levels:
            self.station.status.set("映射未改变")
            return
        self.station._request("RC_MAP", *args)
