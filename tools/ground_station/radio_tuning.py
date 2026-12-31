"""CH5–8 editor. The controller owns both defaults and the saved mapping."""
from dataclasses import replace
import math
import time
import zlib
import tkinter as tk
from tkinter import simpledialog, ttk
from protocol import format_value, validate_edit

CHANNELS = range(5, 9)
LEGACY_CHANNELS = range(6, 9)
LABELS = {"OFF": "未分配", "INVALID": "映射无效"}
CODES = {label: key for key, label in LABELS.items()}


def tunable(p):
    return (p.storage == "SD" and p.dtype in ("float", "int")
            and not p.read_only and p.effect == "IMMEDIATE"
            and p.group in {"Attitude", "Control", "Configuration", "INDI", "Airspeed"}
            and p.name not in {"airspeed_min", "airspeed_max", "indi_pitch_up_deg",
                               "indi_pitch_down_deg", "indi_pitch_up_rad", "indi_pitch_down_rad"})


def is_switch(p):
    return p.dtype == "int" and (p.minimum, p.maximum) == (0, 1)


def default_mode(p):
    if not p:
        return ""
    return "开关" if is_switch(p) else "连续"


def mode_label(p, levels):
    if not levels:
        return default_mode(p)
    return "开关" if levels == 2 else f"{levels} 档"


def level_count(text, p):
    if not p or text == default_mode(p):
        return 0
    if text == "开关":
        return 2
    digits = text.strip().removesuffix("档").strip()
    if is_switch(p) or not digits.isdecimal() or len(digits) > 5 or not 2 <= int(digits) <= 65535:
        raise ValueError("请选择调节方式或输入 2～65535 的档数")
    return int(digits)


def endpoints(p, low, high, levels):
    a, b = (validate_edit(p, text) for text in (low, high))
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
        self.binding = ("", "", "")
        self.levels = 0
        self.parameter = None
        row = channel - CHANNELS.start + 1
        ttk.Label(parent, text=f"CH{channel}").grid(row=row, column=0, sticky="w")
        self.target = ttk.Combobox(parent, width=24, state="disabled")
        self.target.bind("<<ComboboxSelected>>", self.select)
        self.mode = ttk.Combobox(parent, width=8, state="disabled")
        self.mode.bind("<<ComboboxSelected>>", self.select_mode)
        self.cells = [ttk.Label(parent, style="Endpoint.TLabel", width=10, cursor="arrow")
                      for _ in range(2)]
        for index, cell in enumerate(self.cells):
            cell.bind("<Button-1>", lambda e, i=index: self.panel.select_cell(self, i))
            cell.bind("<Double-Button-1>", lambda e, i=index: self.panel.edit_cell(self, i))
            cell.bind("<Escape>", self.panel.cancel_edit)
        self.live = tk.StringVar(value="—")
        for col, widget in enumerate((self.target, self.mode, *self.cells, ttk.Label(parent, textvariable=self.live, width=16)), 1):
            widget.grid(row=row, column=col, sticky="ew", padx=5, pady=3)

    def load(self, binding, levels=None):
        if binding != self.binding and self.panel.selected in self.cells:
            self.panel.cancel_edit()
        self.binding = binding
        self.levels = self.panel.saved_levels.get(self.channel, 0) if levels is None else levels
        name, low, high = binding
        self.target.set(LABELS.get(name, name))
        self.parameter = self.panel.station.parameters.get(name)
        self.mode.set(mode_label(self.parameter, self.levels))
        for cell, value in zip(self.cells, (low, high)):
            cell.configure(text=value or "—")

    def preview(self):
        name, low, high = self.binding
        p = self.parameter
        if not p:
            self.panel.preview_text.set("")
            self.panel.level_text.set("")
            return
        limits = f"允许范围 {format_value(p.minimum, p.dtype)} ～ {format_value(p.maximum, p.dtype)}"
        text = f"CH{self.channel}  {name}    {p.description}    {limits}"
        if self.panel.preview_text.get() != text:
            self.panel.preview_text.set(text)
        self.panel.level_text.set(
            f"{mode_label(p, self.levels)}    {level_preview(p, float(low), float(high), self.levels)}"
            if self.levels else "")

    def select(self, event):
        self.panel.cancel_edit()
        target = self.target.get()
        name = CODES.get(target, target)
        if name == self.binding[0]:
            self.preview()
            return
        if name == "OFF":
            self.panel.changed(self, ("OFF", "", ""), 0)
            return
        p = self.panel.station.parameters.get(name)
        if not p or not tunable(p):
            self.load(self.binding, self.levels)
            return
        value = format_value(p.value, p.dtype)
        self.panel.changed(self, (name, value, value), 0)

    def select_mode(self, event):
        self.panel.cancel_edit()
        text = self.mode.get()
        self.mode.set(mode_label(self.parameter, self.levels))
        if not self.parameter or not self.panel.enabled:
            return
        if text == "自定义…":
            binding = self.binding
            number = simpledialog.askinteger("自定义档数", "请输入 2～65535 的整数",
                                             parent=self.mode, minvalue=2, maxvalue=65535)
            if number is None or self.binding != binding or not self.panel.enabled:
                return
            text = str(number)
        try:
            count = level_count(text, self.parameter)
            endpoints(self.parameter, *self.binding[1:], count)
        except ValueError as exc:
            self.panel.station.status.set(f"CH{self.channel}  {exc}")
            return
        self.panel.changed(self, self.binding, count)


class RadioTuningPanel:
    def __init__(self, page, station):
        self.station = station
        self.saved = None
        self.saved_levels = {}
        self.queued = {}
        self.sent = {}
        self.echo_deadline = 0
        self.preview_text = tk.StringVar()
        self.level_text = tk.StringVar()
        self.enabled = False
        self.options = ()
        self.editor = self.selected = None
        ttk.Label(page, text="辅助通道映射", style="Accent.TLabel").pack(anchor="w", pady=(14, 5))
        table = ttk.Frame(page)
        table.pack(fill="x")
        table.columnconfigure(1, weight=1)
        table.columnconfigure(5, weight=1)
        for i, label in enumerate(("通道", "目标参数", "调节方式", "−1 端值", "+1 端值", "飞控当前值")):
            ttk.Label(table, text=label, style="Muted.TLabel").grid(row=0, column=i, sticky="w", padx=4)
        self.rows = [MappingRow(table, ch, self) for ch in CHANNELS]
        # Labels and empty space don't take keyboard focus when clicked.
        top = page.winfo_toplevel()
        click_id = top.bind("<Button-1>", self.click_outside, add="+")
        # Other tabs share the window and must keep their own click handlers.
        page.bind("<Destroy>", lambda _: top.unbind("<Button-1>", click_id), add="+")
        page.bind("<Unmap>", self.click_outside, add="+")
        ttk.Label(page, textvariable=self.preview_text, style="Accent.TLabel", wraplength=740).pack(anchor="w", pady=(5, 0))
        ttk.Label(page, textvariable=self.level_text, style="Muted.TLabel", wraplength=740).pack(anchor="w")
        self.note = tk.StringVar()
        ttk.Label(page, textvariable=self.note, style="Muted.TLabel", wraplength=740).pack(anchor="w", pady=5)

    def click_outside(self, event):
        if event.widget is not self.editor and event.widget is not self.selected:
            self.cancel_edit()

    def cancel_edit(self, event=None):
        # A FocusOut can arrive after the next editor has already opened.
        if event and event.type == tk.EventType.FocusOut and event.widget is not self.editor:
            return
        if self.editor is not None:
            editor, self.editor = self.editor, None
            editor.destroy()
        if self.selected is not None:
            self.selected.state(["!selected"])
            self.selected = None
        return "break"

    def select_cell(self, row, index):
        self.cancel_edit()
        cell = row.cells[index]
        if self.enabled and cell.instate(["!disabled"]):
            self.selected = cell
            cell.state(["selected"])
            cell.focus_set()
            row.preview()
        return "break"

    def edit_cell(self, row, index):
        self.select_cell(row, index)
        if self.selected is None:
            return "break"
        self.editor = box = ttk.Entry(self.selected, justify="center")
        box.insert(0, row.binding[index + 1])
        box.place(x=0, y=0, relwidth=1, relheight=1)
        for key in ("<Return>", "<KP_Enter>"):
            box.bind(key, lambda e: self.finish_edit(row, index))
        box.bind("<Escape>", self.cancel_edit)
        box.bind("<FocusOut>", self.cancel_edit)
        box.focus_set()
        box.selection_range(0, tk.END)
        box.icursor(tk.END)
        return "break"

    def finish_edit(self, row, index):
        if not self.enabled or self.editor is None or self.selected is not row.cells[index]:
            return "break"
        name, *values = row.binding
        p = row.parameter
        try:
            v = validate_edit(p, self.editor.get().strip())
            values[index] = format_value(v, p.dtype)
            endpoints(p, *values, row.levels)
        except ValueError as exc:
            self.station.status.set(f"CH{row.channel}  {name}    {exc}，未应用")
            self.editor.selection_range(0, tk.END)
            return "break"
        self.cancel_edit()
        self.changed(row, (name, *values), row.levels)
        return "break"

    def cancel_changes(self):
        self.cancel_edit()
        for row in self.rows:
            if self.saved and (row.channel in self.sent or row.channel in self.queued):
                row.load(self.saved[row.channel - CHANNELS.start])
        self.queued.clear()
        self.sent.clear()
        self.preview_text.set("")
        self.level_text.set("")

    def check_echo(self):
        # X6 DATA can still contain cached TUNING values after a successful ACK.
        # Never use that older table as the base for the next four-channel write.
        if not self.sent or not self.saved:
            return
        if all((self.saved[ch - CHANNELS.start], self.saved_levels.get(ch, 0)) == change
               for ch, change in self.sent.items()):
            self.sent.clear()
        elif time.monotonic() >= self.echo_deadline:
            self.cancel_changes()
            self.update_entries()
            self.station.status.set("尚未收到最新映射，后续修改已取消，请核对飞控当前值")

    def update_entries(self):
        for row in self.rows:
            version = self.station.caps.get("rc_map")
            available = ((version == "3" or row.channel in LEGACY_CHANNELS)
                         and (self.station.caps.get("radio") == "SBUS" or row.channel <= 6))
            row.target.configure(state="readonly" if self.enabled and available else "disabled")
            p = self.station.parameters.get(row.binding[0])
            edit = self.enabled and available and p is not None
            if not edit and self.selected in row.cells:
                self.cancel_edit()
            if p and not row.parameter and not row.mode.get():
                row.mode.set(default_mode(p))
            row.parameter = p
            selectable = edit and version in ("2", "3") and not is_switch(p)
            if selectable:
                choices = [default_mode(p)] + [mode_label(p, n) for n in (2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 21)
                                              if p.dtype == "float" or n <= p.maximum - p.minimum + 1]
                if row.levels and mode_label(p, row.levels) not in choices:
                    choices.append(mode_label(p, row.levels))
                row.mode.configure(values=(*choices, "自定义…"))
            row.mode.configure(state="readonly" if selectable else "disabled")
            for cell in row.cells:
                cell.state(["!disabled" if edit else "disabled"])

    def refresh(self, idle):
        s = self.station
        if s.reconnecting:
            self.enabled = False
            self.update_entries()
            self.note.set("连接中断，显示上次收到的映射，恢复后再编辑")
            return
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
                prefix = "" if row.binding[0] == name else f"{name}  "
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
                if not s.parameters_stale:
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
        storage = ("SD 参数保存已关闭，改动仅在内存生效" if not saving else
                   "SD 卡不可用，映射仅在内存生效，重启可能恢复旧值" if s.parameter_storage == "NO_SD" else
                   "映射写入 SD 卡，旋钮停止调节 2 秒后保存")
        self.note.set("连接飞控后读取映射" if not s.caps else
                      "当前固件或接收机不支持映射" if not supported else
                      "等待飞控返回映射…" if not ready else
                      f"飞机已解锁，仅显示当前映射。{storage}。" if not s.data.get("locked") else
                      "正在读取参数…" if s.pending and s.pending["kind"] == "READ" else
                      "参数已过期，请在参数页刷新。" if s.parameters_stale else
                      "尚未获取参数，请在参数页点击“刷新参数”。" if not s.parameters else
                      "选择目标或档位后立即应用。双击端值编辑，Enter 保存，Esc 或点击别处取消。" +
                      ("" if version == "3" else "旧固件仅支持 CH6～8，保存后需拨动通道。") + f"{storage}。")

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

    def changed(self, row, binding, count):
        if not self.enabled:
            row.load(row.binding, row.levels)
            return
        ch = row.channel
        change = (binding, count)
        row.load(*change)
        self.update_entries()
        row.preview()
        self.queued.pop(ch, None)
        current = (self.saved[ch - CHANNELS.start], self.saved_levels.get(ch, 0))
        if change != self.sent.get(ch, current):
            self.queued[ch] = change
            self.station.defer(self.submit)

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
        self.echo_deadline = time.monotonic() + 10
        s.status.set("正在应用辅助通道映射…")
        s._request("RC_MAP", *args)
        return True
