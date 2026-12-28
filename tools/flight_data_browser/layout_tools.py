"""Layout actions for the flight data browser."""
from pathlib import Path
import math
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

from layouts import DIRECTORY, assign_roles, read_layout, save_layout
from data import CAN_SYNC_FIELDS, LogError, can_clock_corrections


class LayoutTools:
    def setup_layout_tools(self):
        self.panel_names, self.layout_labels = {}, {}
        self.assigned_roles, self.time_offsets, self.time_ppm = {}, {}, {}

    def roles(self):
        return assign_roles([p for p in self.file_order if p in self.logs], self.assigned_roles)

    def ready_for_layout(self):
        if self.pending or not self.logs:
            self.status.set("等待读取完成。" if self.pending else "请先选择飞行日志。")
            return False
        self.finish_tree_selection()
        return True

    def panel_title(self, index):
        return self.panel_names.get(self.group_ids[index]) or f"子图 {index+1}"

    def write_layout(self):
        if not self.ready_for_layout():
            return
        name = filedialog.asksaveasfilename(parent=self.root, title="保存当前布局", initialdir=DIRECTORY,
                                            defaultextension=".json", filetypes=[("布局文件", "*.json")])
        if name:
            try:
                save_layout(self, name)
                self.report_action(f"已保存布局 · {Path(name).name}")
            except (OSError, ValueError) as exc:
                messagebox.showerror("布局保存失败", str(exc), parent=self.root)

    def choose_layout(self):
        if not self.ready_for_layout():
            return
        name = filedialog.askopenfilename(parent=self.root, title="选择布局", initialdir=DIRECTORY,
                                          filetypes=[("布局文件", "*.json")])
        if not name:
            return
        try:
            self.load_layout(name)
        except (OSError, ValueError) as exc:
            messagebox.showerror("布局读取失败", str(exc), parent=self.root)

    def load_layout(self, name):
        roles = self.roles()
        layout = read_layout(name, roles, self.logs, self.time_offsets)
        # 固定本次解析出的机号，文件树排序变化时，图例和布局仍指向原机。
        self.assigned_roles = {path: role for role, path in roles.items()}
        self.layout_rows, self.layout_columns = layout.rows, layout.columns
        self.row_count.set(str(layout.rows))
        self.column_count.set(str(layout.columns))
        self.groups = layout.groups
        self.group_ids = list(range(self.next_group_id, self.next_group_id+len(self.groups)))
        self.next_group_id += len(self.groups)
        self.panel_names = dict(zip(self.group_ids, layout.titles))
        self.layout_labels = layout.labels
        self.transforms = layout.transforms
        self.transform_exclusions = dict(zip(self.group_ids, layout.exclusions))
        self.spare_groups.clear()
        self.plotted_groups.clear()
        self.group_views.clear()
        self.series_styles.clear()
        self.time_offsets = layout.offsets
        self.smooth.set(layout.smooth)
        self.hide_legend.set(layout.hide_legend)
        self.shared_xlim = layout.limits
        self.update_groups(0)
        self.select_group()
        self.plot()
        for ax, limits in zip(self.axes, layout.ylimits):
            if limits and ax.lines:
                ax.set_ylim(limits)
        self.toolbar.push_current()
        self.canvas.draw_idle()
        mapping = "   ".join(f"{role}={self.file_label(path)}" for role, path in roles.items())
        self.report_action(f"{layout.name}   ·   {mapping}")
        if layout.missing:
            missing = list(dict.fromkeys(layout.missing))
            messagebox.showwarning("部分变量未匹配", f"已跳过 {len(missing)} 项。可检查机号与字段。\n"+
                                   "\n".join(missing[:10]), parent=self.root)

    def align_logs(self):
        if not self.ready_for_layout():
            return
        paths = [p for p in self.file_order if p in self.logs]
        try:
            reverse = {p: key for key, p in self.roles().items()}
        except LogError:
            reverse = {}
        win = tk.Toplevel(self.root)
        win.title("机号与时间对齐")
        win.transient(self.root)
        win.grab_set()
        box = ttk.Frame(win, padding=18)
        box.pack(fill="both", expand=True)
        ttk.Label(box, text="按首个有效样本对齐。负偏移将曲线左移，原始时间戳不变。").grid(
            row=0, column=0, columnspan=3, sticky="w", pady=(0, 12))
        can_sync = len(paths) > 1 and all(set(CAN_SYNC_FIELDS) <= set(self.logs[p].columns) for p in paths)
        show_ppm = can_sync or any(self.time_ppm.get(p, 0) for p in paths)
        headers = ["日志文件", "机号", "偏移 (s)"]
        if show_ppm:
            headers.append("时钟修正 (ppm)")
        for j, text in enumerate(headers):
            ttk.Label(box, text=text, style="Section.TLabel").grid(row=1, column=j, sticky="w")
        keys = list("ABCDEFG") + [f"Log{i+1}" for i in range(7,len(paths))]
        rows = {}
        for i, path in enumerate(paths):
            role = tk.StringVar(value=reverse.get(path, keys[i]))
            offset = tk.StringVar(value=str(self.time_offsets.get(path, 0)))
            ppm = tk.StringVar(value=str(self.time_ppm.get(path, 0)))
            rows[path] = role, offset, ppm
            ttk.Label(box, text=self.file_label(path)).grid(row=i+2, column=0, padx=(0,16), sticky="w")
            ttk.Combobox(box, textvariable=role, values=keys, state="readonly", width=7).grid(
                row=i+2, column=1, padx=(0,8), pady=4)
            ttk.Entry(box, textvariable=offset, width=13).grid(row=i+2, column=2)
            if show_ppm:
                ttk.Entry(box, textvariable=ppm, width=14).grid(row=i+2, column=3, padx=(8,0))

        def align_can():
            try:
                by_role = assign_roles(paths, {p: r.get() for p, (r, _, _) in rows.items()})
                if "A" not in by_role:
                    raise LogError("请先选定 A 机日志作为 CAN 对时基准。")
                corrections = can_clock_corrections({p: self.logs[p] for p in paths}, by_role["A"])
            except LogError as exc:
                messagebox.showerror("CAN 对时", str(exc), parent=win)
                return
            for path, (seconds, ppm) in corrections.items():
                rows[path][1].set(f"{seconds:.6f}")
                rows[path][2].set(f"{ppm:.4f}")

        if can_sync:
            ttk.Button(box, text="按 CAN 对时", command=align_can).grid(
                row=len(paths)+2, column=0, sticky="w", pady=(14,0))

        def apply():
            try:
                roles = {p: r.get() for p, (r, _, _) in rows.items()}
                assign_roles(paths, roles)
                offsets = {p: float(v.get()) for p, (_, v, _) in rows.items()}
                rates = {p: float(v.get()) for p, (_, _, v) in rows.items()}
                if not all(map(math.isfinite, offsets.values())):
                    raise LogError("请填写有限的秒数。")
                if not all(math.isfinite(v) and v > -1e6 for v in rates.values()):
                    raise LogError("时钟修正必须为有限值且修正后时间轴正向递增。")
            except ValueError as exc:
                messagebox.showerror("检查机号与时间", str(exc), parent=win)
                return
            self.assigned_roles, self.time_offsets, self.time_ppm = roles, offsets, rates
            self.shared_xlim = None
            self.plot()
            self.report_action("已对齐。更改机号后，请重新读取布局以更新变量分配。")
            win.destroy()
        ttk.Button(box, text="应用", command=apply, style="Primary.TButton").grid(
            row=len(paths)+2, column=len(headers)-1, sticky="e", pady=(14,0))
