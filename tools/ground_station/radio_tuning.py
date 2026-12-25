"""CH5–8 editor. The controller owns both defaults and the saved mapping."""
from dataclasses import replace
import math
import time
import zlib
import tkinter as tk
from tkinter import ttk
from protocol import format_value, validate_edit

CHANNELS = range(5, 9)
LEGACY_CHANNELS = range(6, 9)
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


def encode_mapping(rows, parameters, levels=None, *, legacy=False):
    channels = LEGACY_CHANNELS if legacy else CHANNELS
    levels = levels or {}
    args, used = [], set()
    for channel, (name, low, high) in zip(channels, rows, strict=True):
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
    # v3 always sends all four counts, including zeros, to avoid ambiguity with v2.
    if not legacy or any(levels.values()):
        args.extend(str(levels.get(ch, 0)) for ch in channels)
    return args


class MappingRow:
    def __init__(self, parent, channel, panel):
        self.panel = panel
        self.channel = channel
        row = channel - CHANNELS.start + 1
        ttk.Label(parent, text=f"CH{channel}").grid(row=row, column=0, sticky="w")
        self.target = ttk.Combobox(parent, width=24, state="disabled")
        self.target.bind("<<ComboboxSelected>>", self.select)
        self.low, self.high = tk.StringVar(), tk.StringVar()
        self.entries = [ttk.Entry(parent, textvariable=v, width=9) for v in (self.low, self.high)]
        self.mode = ttk.Combobox(parent, width=7, state="disabled")
        self.mode.bind("<<ComboboxSelected>>", self.commit)
        for widget in (self.mode, *self.entries):
            widget.bind("<KeyRelease>", self.preview)
            widget.bind("<FocusIn>", self.preview)
            for event in ("<Return>", "<KP_Enter>", "<FocusOut>"):
                widget.bind(event, self.commit)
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
                if name == "flight_mode":
                    hint = "0 手动，1 增稳。通道值 ≤ 0 取负端值，> 0 取正端值"
                elif is_switch(p):
                    hint = "开关阈值 0.2" if name == "brake_enabled" else "开关阈值 0"
                else:
                    hint = "可从下拉列表选档，也可直接输入档数"
            elif not low or not high:
                hint = "填写两个端值后可预览各档数值"
            else:
                a, b = endpoints(p, low, high, levels)
                hint = f"{levels} 档    {level_preview(p, a, b, levels)}"
        except ValueError as exc:
            hint = str(exc)
        self.panel.preview_text.set(f"CH{self.channel}  {name}    {hint}")

    def commit(self, event=None):
        self.preview()
        self.panel.changed(self)

    def select(self, event):
        name = self.fields()[0]
        if name == getattr(self.parameter, "name", None):
            self.commit()
            return
        self.mode.set(default_mode(self.panel.station.parameters.get(name)))
        self.panel.preview_text.set("")
        self.low.set("")
        self.high.set("")
        self.panel.update_entries()
        p = self.panel.station.parameters.get(name)
        if p and p.dtype == "int":
            lo, hi = p.minimum, p.maximum
            if name in ("brake_enabled", "flight_mode"):
                lo, hi = hi, lo
            self.low.set(format_value(lo, p.dtype))
            self.high.set(format_value(hi, p.dtype))
        if p:
            self.preview()
            self.panel.station.status.set(
                f"CH{self.channel}  {name} ({p.dtype})    当前值 {format_value(p.value, p.dtype)}    "
                f"范围 {format_value(p.minimum, p.dtype)} ～ {format_value(p.maximum, p.dtype)}    {p.description}")
        self.panel.changed(self)


class RadioTuningPanel:
    def __init__(self, page, station):
        self.station = station
        self.saved = None
        self.saved_levels = {}
        self.queued = {}
        self.sent = {}
        self.preview_text = tk.StringVar()
        self.enabled = False
        self.options = ()
        ttk.Label(page, text="辅助通道映射", style="Accent.TLabel").pack(anchor="w", pady=(14, 5))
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

    def cancel_changes(self):
        for row in self.rows:
            if self.saved and (row.channel in self.sent or row.channel in self.queued):
                row.load(self.saved[row.channel - CHANNELS.start])
        self.queued.clear()
        self.sent.clear()
        self.preview_text.set("")

    def update_entries(self):
        for row in self.rows:
            version = self.station.caps.get("rc_map")
            available = ((version == "3" or row.channel in LEGACY_CHANNELS)
                         and (self.station.caps.get("radio") == "SBUS" or row.channel <= 6))
            row.target.configure(state="readonly" if self.enabled and available else "disabled")
            p = self.station.parameters.get(row.fields()[0])
            edit = self.enabled and available and p is not None
            if p and not getattr(row, "parameter", None) and not row.mode.get():
                row.mode.set(default_mode(p))
            row.parameter = p
            selectable = edit and version in ("2", "3") and not is_switch(p)
            if selectable:
                choices = [default_mode(p)] + [f"{n} 档" for n in (2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 21)
                                              if p.dtype == "float" or n <= p.maximum - p.minimum + 1]
                row.mode.configure(values=choices)
            row.mode.configure(state="normal" if selectable else "disabled")
            for entry in row.entries:
                entry.configure(state="normal" if edit else "disabled")

    def refresh(self, idle):
        s = self.station
        version = s.caps.get("rc_map")
        channels = CHANNELS if version == "3" else LEGACY_CHANNELS
        supported = version in ("1", "2", "3") and s.caps.get("radio") != "DISABLED"
        ready = supported and "sd_param_save" in s.data and all(f"tune{ch}" in s.data for ch in channels)
        if version == "3":
            ready = ready and all(f"levels{ch}" in s.data for ch in channels)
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
            if ready and row.channel not in channels:
                item = "旧固件固定飞行模式"
            if isinstance(item, tuple):
                name, a, b, value, active = item
                snapshot.append((name, format_value(a), format_value(b)))
                prefix = "" if row.fields()[0] == name else f"{name}  "
                row.live.set(prefix + format_value(value) + ("" if active else "（未接收）"))
            else:
                snapshot.append((item, "", ""))
                row.live.set(LABELS.get(item, item or "—"))
        # Repeated telemetry must not overwrite partially edited endpoints.
        levels = {ch: s.data[f"levels{ch}"] for ch in CHANNELS
                  if s.data.get(f"levels{ch}") and isinstance(s.data.get(f"tune{ch}"), tuple)}
        if ready and (snapshot != self.saved or levels != self.saved_levels):
            old, old_levels = self.saved, self.saved_levels
            self.saved, self.saved_levels = snapshot, levels
            for i, row in enumerate(self.rows):
                ch = row.channel
                if old and old[i] == snapshot[i] and old_levels.get(ch) == levels.get(ch):
                    continue
                # An echo of our last write must not erase a newer, unfinished edit.
                if ch not in self.queued and self.sent.get(ch) != (snapshot[i], levels.get(ch, 0)):
                    row.load(snapshot[i])
                self.sync_binding(ch, snapshot[i], levels.get(ch, 0))
        if not ready or not s.data.get("locked"):
            self.cancel_changes()
        if not s.connected:
            self.saved = None
            self.saved_levels.clear()
            for row in self.rows:
                row.load(("", "", ""))
        self.update_entries()
        saving = s.data.get("sd_param_save") == 1
        storage = "映射立即写入 SD 卡，旋钮停止调节 2 秒后写入" if saving else "SD 参数保存已关闭，改动仅在内存生效"
        self.note.set("连接飞控后读取映射" if not s.caps else
                      "当前固件或接收机不支持映射" if not supported else
                      "等待飞控返回映射…" if not ready else
                      f"飞机已解锁，仅显示当前映射。{storage}。" if not s.data.get("locked") else
                      "正在读取参数…" if s.pending and s.pending["kind"] == "READ" else
                      "尚未获取参数，请在参数页点击“刷新参数”。" if not s.parameters else
                      f"选择后自动应用，手输端值或档数后按回车或移开焦点。{storage}。" if version == "3" else
                      f"旧固件仅支持 CH6～8，自动应用后需拨动通道。{storage}。")

    def sync_binding(self, channel, binding, levels):
        """Keep the read-only SD fields in file exports consistent with DATA."""
        name, low, high = binding
        if name == "INVALID" or (channel == 5 and self.station.caps.get("rc_map") != "3"):
            return
        key = 0 if name == "OFF" else zlib.crc32(name.encode("ascii")) & 0x7fffffff
        for field, value in (("KEY", key), ("LOW", float(low or 0)), ("HIGH", float(high or 0)), ("LEVELS", levels)):
            label = f"RC{channel}_TUNE_{field}"
            p = self.station.parameters.get(label)
            if p and p.read_only:
                self.station.parameters[label] = replace(p, value=value)
                if self.station.tree.exists(label):
                    self.station.tree.set(label, "value", format_value(value, p.dtype))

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

    def changed(self, row):
        """Only explicit user edits enter the queue. Never send a half-edited row."""
        if not self.enabled:
            return
        ch = row.channel
        self.queued.pop(ch, None)
        name, low, high = row.fields()
        p = self.station.parameters.get(name)
        try:
            count = level_count(row.mode.get(), p)
            if p:
                if not low.strip() or not high.strip():
                    self.preview_text.set(f"CH{ch}  {name}    填好两个端值后自动应用")
                    return
                a, b = endpoints(p, low, high, count)
                low, high = format_value(a, p.dtype), format_value(b, p.dtype)
            elif name != "OFF":
                return
        except ValueError as exc:
            self.preview_text.set(f"CH{ch}  {name}    {exc}，未应用")
            return
        change = ((name, low, high), count)
        current = (self.saved[ch - CHANNELS.start], self.saved_levels.get(ch, 0))
        if change != self.sent.get(ch, current):
            self.queued[ch] = change
            self.station.root.after_idle(self.submit)

    def submit(self):
        s = self.station
        if not self.queued or not self.enabled or self.sent or s.gcs_pending or s.pending:
            return False
        if time.monotonic() - s.last_data > 2:
            self.cancel_changes()
            return False
        # RC_MAP replaces the entire table. Preserve confirmed values on other channels.
        rows, levels = self.saved.copy(), self.saved_levels.copy()
        for ch, (binding, count) in self.queued.items():
            rows[ch - CHANNELS.start] = binding
            levels[ch] = count
        legacy = s.caps.get("rc_map") != "3"
        try:
            args = encode_mapping(rows[1:] if legacy else rows, s.parameters, levels, legacy=legacy)
        except ValueError as exc:
            self.cancel_changes()
            s.status.set(f"映射未应用，{exc}")
            return False
        self.sent, self.queued = self.queued, {}
        s.status.set("正在应用辅助通道映射…")
        s._request("RC_MAP", *args)
        return True
