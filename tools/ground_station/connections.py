"""One independent station session per tab, including background I/O and edits."""
from pathlib import Path
import tkinter as tk
from tkinter import ttk

MAX_CONNECTIONS = 7


class ConnectionTab(ttk.Frame):
    def __init__(self, parent, slot, select, close):
        super().__init__(parent, style="Rail.TFrame")
        self.slot = slot
        self.columnconfigure(0, weight=1)
        self.title = ttk.Button(self, text=f"连接 {slot}", style="Tab.TButton",
                                command=select, width=12)
        self.title.grid(row=0, column=0, sticky="nsew")
        self.close_button = ttk.Button(self, text="×", style="Close.Tab.TButton",
                                       command=close, width=2)
        self.close_button.grid(row=0, column=1, sticky="ns")
        self.line = ttk.Frame(self, height=2, style="Rail.TFrame")
        self.line.grid(row=1, column=0, columnspan=2, sticky="ew")

    def highlight(self, selected):
        state = ["selected" if selected else "!selected"]
        self.title.state(state)
        self.close_button.state(state)
        self.line.configure(style="ActiveTab.TFrame" if selected else "Rail.TFrame")


class Connections:
    def __init__(self, root, factory, settings=None):
        self.root = root
        self.factory = factory
        self.settings = settings
        self.sessions = []
        root.title("CoFly 地面站")
        root.geometry("1280x890")
        root.protocol("WM_DELETE_WINDOW", self.close)
        bar = ttk.Frame(root, padding=(10, 5, 10, 0), style="Rail.TFrame")
        bar.pack(fill="x")
        self.selector = ttk.Frame(bar, style="Rail.TFrame")
        self.selector.pack(side="left")
        self.choice = tk.IntVar(root, value=-1)
        self.add_button = ttk.Button(self.selector, text="+", width=2,
                                     style="Add.Tab.TButton", command=self.add)
        self.add_button.grid(row=0, column=MAX_CONNECTIONS, padx=4)
        self.stack = ttk.Frame(root)
        self.stack.pack(fill="both", expand=True)
        ttk.Label(self.stack, text="点击上方的 + 添加连接", style="Muted.TLabel").place(
            relx=0.5, rely=0.5, anchor="center")
        self.add(initial=True)
        self.refresh()

    def add(self, initial=False):
        number = len(self.sessions)
        if number >= MAX_CONNECTIONS:
            return
        # A tab keeps its settings file even if an earlier tab is closed.
        used_slots = {tab.slot for _, tab in self.sessions}
        slot = next(i for i in range(1, MAX_CONNECTIONS + 1) if i not in used_slots)
        frame = tk.Frame(self.stack)
        frame.place(relwidth=1, relheight=1)
        path = self.settings
        if slot != 1:
            path = self.settings.with_name(f"connection_{slot}.json")
        station = self.factory(frame, settings_path=path)
        if slot == 1:
            self.settings = Path(station.settings_path)
        station.fleet = self
        if number:
            primary = self.sessions[0][0]
            station.theme.set(primary.theme.get())
            station.font_size.set(primary.font_size.get())
            station.apply_appearance(save=False)
            names = station.port_box["values"]
            if not station.port.get() or self.occupied(station):
                used = {s.port.get() for s, _ in self.sessions}
                station.port.set(next((p for p in names if p not in used), ""))
                station._select_port()
        if not initial:
            station.show_page("通讯连接")
        tab = ConnectionTab(self.selector, slot, lambda: self.select(station),
                            lambda: self.remove(station))
        self.selector.columnconfigure(number, weight=1)
        tab.grid(row=0, column=number, sticky="ew", padx=(0, 2))
        self.sessions.append((station, tab))
        self.choice.set(number)
        self.select()
        if len(self.sessions) == MAX_CONNECTIONS:
            self.add_button.configure(state="disabled")
        return station

    def _index(self, station):
        return next(i for i, (s, _) in enumerate(self.sessions) if s is station)

    def remove(self, station):
        index = self._index(station)
        current = self.choice.get()
        _, tab = self.sessions.pop(index)
        station.close()
        tab.destroy()
        self.add_button.configure(state="normal")
        for i in range(index, len(self.sessions)):
            self.sessions[i][1].grid_configure(column=i)
        # Closing a background connection should not interrupt editing in front.
        if index != current:
            if index < current:
                self.choice.set(current - 1)
            return
        self.choice.set(min(index, len(self.sessions) - 1))
        if self.sessions:
            self.select()
        else:
            self.add_button.focus_set()

    def sync_appearance(self, current):
        # ttk themes and named fonts belong to the whole window.
        for view, _ in self.sessions:
            if view is not current:
                view.theme.set(current.theme.get())
                view.font_size.set(current.font_size.get())
                view.apply_appearance(save=False)

    def busy_ports(self, current):
        return {s.port.get().strip() for s, _ in self.sessions
                if s is not current and (s.worker or s.reconnecting)}

    def occupied(self, current):
        port = current.port.get().strip().casefold()
        return any(port == name.casefold() for name in self.busy_ports(current))

    def select(self, target=None):
        if target is not None:
            self.choice.set(self._index(target))
        for i, (_, tab) in enumerate(self.sessions):
            tab.highlight(i == self.choice.get())
        station = self.sessions[self.choice.get()][0]
        station.root.tkraise()
        station.root.focus_set()
        station._queue_flight_paint()

    def refresh(self):
        for station, tab in self.sessions:
            port = station.port.get()
            aircraft = station.configuration.get("aircraft_id")
            label = f"连接 {tab.slot}"
            if station.connected or station.reconnecting:
                identity = chr(64 + aircraft) if aircraft else ""
                suffix = f"{identity} · " if identity and not port.endswith("· " + identity) else ""
                label = ("○ " if station.reconnecting else "● ") + suffix + port
            if tab.title.cget("text") != label:
                tab.title.configure(text=label)
        self.timer = self.root.after(400, self.refresh)

    def close(self):
        self.root.after_cancel(self.timer)
        for station, _ in self.sessions:
            station.close()
        self.root.destroy()
