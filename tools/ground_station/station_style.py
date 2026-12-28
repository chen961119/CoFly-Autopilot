"""Shared colors and typography for the two ground station themes."""
from tkinter import font, ttk


def apply_theme(root, dark, size):
    if dark:
        bg, panel, rail, field = "#0e1622", "#182434", "#131e2c", "#101b29"
        fg, muted, border = "#eef4fc", "#a7bbcf", "#304154"
        accent, primary, hover = "#54dbcb", "#0f756f", "#233649"
        active, warning, disabled = "#174141", "#ffbc75", "#8194a9"
    else:
        bg, panel, rail, field = "#eef3f8", "#ffffff", "#ffffff", "#ffffff"
        fg, muted, border = "#10263c", "#415a71", "#c6d3df"
        accent, primary, hover = "#006d65", "#006d65", "#e5eef5"
        active, warning, disabled = "#cef1e9", "#a6420c", "#60768a"

    face = "Microsoft YaHei UI"
    regular = (face, size)
    bold = (face, size, "bold")
    small = (face, max(9, size - 1))
    for name in ("TkDefaultFont", "TkTextFont", "TkMenuFont", "TkHeadingFont"):
        font.nametofont(name).configure(family=face, size=size)
    root.configure(background=bg)
    style = ttk.Style(root)
    style.configure(".", background=bg, foreground=fg, font=regular, bordercolor=border,
                    darkcolor=bg, lightcolor=bg, focuscolor=accent, troughcolor=bg)
    style.configure("TFrame", background=bg)
    style.configure("TLabel", background=bg, foreground=fg)
    style.configure("TLabelframe", background=bg, bordercolor=border, relief="solid", borderwidth=1)
    style.configure("TLabelframe.Label", background=bg, foreground=fg, font=bold)
    style.configure("Title.TLabel", font=(face, size + 7, "bold"))
    style.configure("Muted.TLabel", foreground=muted, font=small)
    style.configure("Accent.TLabel", foreground=accent, font=bold)
    style.configure("Warning.TLabel", foreground=warning, font=bold)
    for surface, color in (("Rail", rail), ("Card", panel)):
        style.configure(surface + ".TFrame", background=color)
        style.configure(surface + ".TLabel", background=color, foreground=fg, font=bold)
        style.configure("Muted." + surface + ".TLabel", background=color, foreground=muted, font=small)
        style.configure("Accent." + surface + ".TLabel", background=color, foreground=accent)
        style.configure("Warning." + surface + ".TLabel", background=color, foreground=warning)
    style.configure("Brand.Rail.TLabel", foreground=fg, font=("Segoe UI", size + 8, "bold"))
    style.configure("Section.Rail.TLabel", foreground="#94abc2" if dark else "#506780",
                    font=(face, max(9, size - 1), "bold"))
    style.configure("Value.Card.TLabel", foreground=fg, font=bold)
    style.configure("TSeparator", background=border)
    style.configure("TButton", padding=(11, 6), background=panel, borderwidth=1, relief="flat",
                    bordercolor=border, lightcolor=panel, darkcolor=panel)
    style.map("TButton", background=[("disabled", bg), ("pressed", active), ("active", hover)],
              foreground=[("disabled", disabled)], bordercolor=[("disabled", border), ("active", accent)],
              lightcolor=[("disabled", bg), ("active", hover)], darkcolor=[("disabled", bg), ("active", hover)])
    for name, base, over, text in (("Nav", rail, hover, fg), ("Selected", active, active, accent),
                                  ("Primary", primary, "#095e59", "#ffffff")):
        key = name + ".TButton"
        style.configure(key, background=base, foreground=text, borderwidth=0, relief="flat",
                        font=bold if name != "Nav" else regular, anchor="center" if name == "Primary" else "w",
                        padding=(13, 7) if name == "Primary" else (24, 8, 13, 8))
        style.map(key, **{k: [("disabled", panel), ("active", over), ("!active", base)]
                          for k in ("background", "lightcolor", "darkcolor", "bordercolor")},
                  foreground=[("disabled", disabled), ("!disabled", text)])
    style.configure("Caution.TButton", foreground=warning)
    style.configure("ActiveTab.TFrame", background=accent)
    style.configure("Tab.TButton", font=small, anchor="w", borderwidth=0,
                    relief="flat", padding=(8, 6, 0, 6))
    style.map("Tab.TButton", foreground=[("disabled", disabled), ("selected", fg),
                                         ("active", fg), ("!active", muted)],
              background=[("selected", bg), ("active", hover), ("!active", rail)])
    for name in ("Add", "Close"):
        key = name + ".Tab.TButton"
        style.configure(key, font=("Segoe UI", size + 3), anchor="center", padding=(4, 1))
        style.map(key, background=[("pressed", border), ("active", hover),
                                   ("selected", bg), ("!active", rail)])
    style.configure("Endpoint.TLabel", background=field, foreground=fg, padding=(6, 5), anchor="center")
    style.map("Endpoint.TLabel", background=[("disabled", bg), ("selected", primary)],
              foreground=[("disabled", disabled), ("selected", "white")])
    for kind in ("TEntry", "TCombobox"):
        style.configure(kind, padding=5, foreground=fg, fieldbackground=field, background=panel,
                        insertcolor=fg, arrowcolor=muted, lightcolor=field, darkcolor=field)
        style.map(kind, fieldbackground=[("disabled", bg), ("readonly", field), ("!disabled", field)],
                  foreground=[("disabled", disabled), ("!disabled", fg)], bordercolor=[("focus", accent)],
                  selectbackground=[("readonly", field), ("focus", primary)],
                  selectforeground=[("readonly", fg), ("focus", "white")])
    for k in ("TRadiobutton", "TCheckbutton"):
        style.configure(k, indicatorbackground=field, indicatorforeground=accent)
        style.map(k, background=[("active", bg)], foreground=[("disabled", disabled)],
                  indicatorbackground=[("selected", primary), ("!selected", field)],
                  indicatorforeground=[("selected", "white")])
    for direction in ("Vertical", "Horizontal"):
        style.configure(direction + ".TScrollbar", background=border, troughcolor=bg, arrowcolor=muted,
                        bordercolor=bg, lightcolor=border, darkcolor=border, arrowsize=12)
        style.map(direction + ".TScrollbar", background=[("disabled", bg), ("active", muted)],
                  arrowcolor=[("disabled", border)])
    style.configure("Horizontal.TProgressbar", background=accent, troughcolor=border,
                    bordercolor=border, lightcolor=accent, darkcolor=accent, thickness=8)
    style.configure("Treeview", rowheight=size * 2 + 12, background=panel, fieldbackground=panel,
                    foreground=fg, borderwidth=0, relief="flat")
    style.map("Treeview", background=[("selected", primary)], foreground=[("selected", "white")])
    style.configure("Treeview.Heading", font=bold, background=hover, foreground=fg, padding=(4, 7),
                    relief="flat", borderwidth=0, lightcolor=hover, darkcolor=hover)
    style.map("Treeview.Heading", background=[("active", active)])
    return (bg, panel, fg, muted, accent), rail, "#1c2b3d" if dark else "#f3f7fb"


def draw_logo(canvas, rail, accent, fg):
    canvas.delete("all")
    canvas.configure(background=rail)
    canvas.create_polygon(1, 4, 17, 11, 24, 25, 15, 19, fill=accent)
    canvas.create_polygon(20, 11, 39, 4, 25, 22, fill=fg)
    canvas.create_polygon(3, 14, 13, 19, 16, 25, fill=accent)
