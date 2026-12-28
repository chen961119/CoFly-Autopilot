"""Portable logger layouts. A layout contains no paths or executable expressions."""
from __future__ import annotations

import json
import math
import re
from dataclasses import dataclass, replace
from pathlib import Path

from data import LogError

DIRECTORY = Path(__file__).resolve().parent / "layout"


def assign_roles(paths, assigned):
    """Explicit mapping first, then aircraft directories, then displayed file order."""
    roles = {}
    for path in paths:
        hint = assigned.get(path, "")
        if not hint:
            for token in (path.parent.name, path.stem):
                match = re.fullmatch(r"([A-G])(?:机|[_ -].*)?", token, re.I)
                if match:
                    hint = match[1].upper()
                    break
        if hint:
            if hint in roles:
                raise LogError(f"多个文件对应 {hint}，请先在“机号与对时”中为每份日志分配不同机号。")
            roles[hint] = path
    for path in paths:
        if path not in roles.values():
            key = next((c for c in "ABCDEFG" if c not in roles), f"Log{len(roles)+1}")
            roles[key] = path
    return roles


def aligned(log, offset, ppm=0.0):
    if not offset and not ppm:
        return log
    scale = 1 + ppm * 1e-6
    return replace(log, time=log.time * scale + offset, source_time=log.source_time * scale + offset,
                   sample_rate=log.sample_rate / scale)


def bounds(value):
    if value is None:
        return None
    if not isinstance(value, (tuple, list)) or len(value) != 2:
        raise LogError("时间范围或纵轴范围格式错误。")
    a, b = map(float, value)
    if not (math.isfinite(a) and math.isfinite(b) and a < b):
        raise LogError("范围必须由两个递增的有限数值组成。")
    return a, b


@dataclass
class Layout:
    name: str
    rows: int
    columns: int
    groups: list
    titles: list
    ylimits: list
    labels: dict
    transforms: dict
    exclusions: list
    offsets: dict
    limits: tuple | None
    smooth: bool
    hide_legend: bool
    missing: list


def read_layout(file, roles, logs, offsets):
    try:
        doc = json.loads(Path(file).read_text(encoding="utf-8-sig"))
        if doc["version"] != 1:
            raise LogError("不支持该布局版本。")
        rows, cols = doc["rows"], doc["columns"]
        if not (type(rows) is type(cols) is int and 1 <= rows <= 8 and 1 <= cols <= 8
                and 1 <= len(doc["plots"]) <= rows * cols):
            raise LogError("布局行列数必须在 1～8 内，子图数不能超过网格。")
        name = str(doc.get("name") or Path(file).stem)
        result = Layout(name, rows, cols, [], [], [], {}, {}, [], dict(offsets),
                        bounds(doc.get("time")), bool(doc.get("smooth")), bool(doc.get("hide_legend")), [])
        for role, value in doc.get("offsets", {}).items():
            if not math.isfinite(float(value)):
                raise LogError("时间偏移必须为有限秒数。")
            if role in roles and roles[role] not in offsets:
                result.offsets[roles[role]] = float(value)
        for plot in doc["plots"]:
            group, excluded = set(), set()
            for curve in plot["series"]:
                role, field = curve["board"], curve["field"]
                path = roles.get(role)
                if path is None or field not in logs[path].columns:
                    result.missing.append(f"{role} / {field}")
                    continue
                entry = path, logs[path].columns.index(field)
                group.add(entry)
                transform = float(curve.get("scale", 1)), float(curve.get("offset", 0))
                if not all(map(math.isfinite, transform)):
                    raise LogError("曲线的缩放和偏移必须为有限数值。")
                if result.transforms.setdefault(entry, transform) != transform:
                    raise LogError(f"{field} 在不同子图的变换设置不一致。")
                if curve.get("label"):
                    result.labels[entry] = str(curve["label"])
                if not curve.get("checked", True):
                    excluded.add(entry)
            result.groups.append(group)
            result.titles.append(str(plot.get("title", "")))
            result.ylimits.append(bounds(plot.get("ylim")))
            result.exclusions.append(excluded)
        if not any(result.groups):
            raise LogError("没有匹配的变量，请检查机号和 Logger 列名。")
        return result
    except (TypeError, KeyError, AttributeError, OverflowError, IndexError) as exc:
        raise LogError(f"无效布局 {Path(file).name}，请检查字段 {exc}") from exc


def save_layout(browser, file):
    rev = {p: role for role, p in browser.roles().items()}
    plots = []
    for index, (group, gid) in enumerate(zip(browser.groups, browser.group_ids)):
        series = []
        for entry in browser.ordered_entries(group):
            path, col = entry
            scale, offset = browser.transforms.get(entry, (1, 0))
            series.append(dict(board=rev[path], field=browser.logs[path].columns[col],
                               label=browser.layout_labels.get(entry, ""), scale=scale, offset=offset,
                               checked=entry not in browser.transform_exclusions.get(gid, set())))
        plots.append(dict(title=browser.panel_names.get(gid, ""), series=series,
                          ylim=list(browser.axes[index].get_ylim()) if group else None))
    doc = dict(version=1, name=Path(file).stem, rows=browser.layout_rows, columns=browser.layout_columns,
               plots=plots, time=browser.shared_xlim, smooth=browser.smooth.get(),
               hide_legend=browser.hide_legend.get(),
               offsets={rev[p]: v for p, v in browser.time_offsets.items() if p in rev})
    if not any(p["series"] for p in plots):
        raise LogError("请先选择需要保存的曲线。")
    if Path(file).suffix.lower() != ".json" or Path(file).resolve() in browser.logs:
        raise LogError("请保存为独立的 JSON 布局文件。")
    Path(file).write_text(json.dumps(doc, ensure_ascii=False, indent=2, allow_nan=False)+"\n", encoding="utf-8")
