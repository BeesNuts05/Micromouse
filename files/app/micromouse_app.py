#!/usr/bin/env python3
"""Micromouse Control Center - one app for everything in the MM Python folder.

    Maze simulator, maze builder, firmware simulator, sensor + motor test, flashing
    the mouse, settings files, encoder calculator and help - with the steps on screen.
    Every mouse setting lives in the sketch's .ino / settings_*.h files; this app
    only opens them for you, it never changes them.

Run it:         double-click "Micromouse.bat" in MM Python (first time it builds the exe + desktop icon,
                after that it just opens the app; it rebuilds by itself if a .py file changed)
"""
import glob, importlib.util, json, math, os, re, shutil, subprocess, sys, threading, webbrowser
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

APP_NAME = "Micromouse Control Center"
FROZEN = getattr(sys, "frozen", False)
SELF_DIR = os.path.dirname(sys.executable if FROZEN else os.path.abspath(__file__))
CFG_FILE = os.path.join(os.environ.get("APPDATA") or os.path.expanduser("~"), "Micromouse", "control_center.json")
NOWIN = getattr(subprocess, "CREATE_NO_WINDOW", 0)

COL = dict(bg="#f3f5f9", side="#14213d", side2="#1f2f52", sidefg="#e8edf7", sidedim="#9fb0cf", panel="#ffffff", panel2="#f7f9fc",
           line="#e1e6ef", fg="#111827", dim="#5b6577", acc="#2f6bff", ok="#0f9d6b", bad="#dc2626", warn="#b7791f",
           field="#f7f9fc", btn="#eef2f8", btnh="#e2e8f2", sel="#e8efff")
# every page has its own colour (menu chip, title bar, card stripe, main button)
PAGE_COL = {"home": "#2f6bff", "maze": "#0ea5e9", "builder": "#8b5cf6", "fw": "#f97316", "sensor": "#10b981",
            "flash": "#ef4444", "settings": "#14b8a6", "enc": "#ec4899", "help": "#64748b"}
CUR = {"acc": "#2f6bff"}


def tint(hexcol, f):
    """Mix a colour with white (f = 0 → colour, 1 → white)."""
    r, g, b = (int(hexcol[i:i + 2], 16) for i in (1, 3, 5))
    return "#%02x%02x%02x" % tuple(round(v + (255 - v) * f) for v in (r, g, b))


def shade(hexcol, f):
    r, g, b = (int(hexcol[i:i + 2], 16) for i in (1, 3, 5))
    return "#%02x%02x%02x" % tuple(round(v * (1 - f)) for v in (r, g, b))


# =============================================================== folders
def looks_like_root(d):
    return bool(d) and os.path.isdir(os.path.join(d, "maze_simulator", "mazesim")) and os.path.isdir(os.path.join(d, "sensor_test"))


def load_cfg():
    try:
        with open(CFG_FILE) as f: return json.load(f)
    except Exception: return {}


def save_cfg(c):
    try:
        os.makedirs(os.path.dirname(CFG_FILE), exist_ok=True)
        with open(CFG_FILE, "w") as f: json.dump(c, f, indent=1)
    except Exception: pass


def find_root():
    for d in [SELF_DIR, os.path.dirname(SELF_DIR), os.path.join(SELF_DIR, "MM Python"), load_cfg().get("root"),
              os.path.expanduser(r"~\OneDrive\Desktop\MM Python\files"), os.path.expanduser(r"~\Desktop\MM Python\files"),
              os.path.expanduser(r"~\OneDrive\Desktop\MM Python"), os.path.expanduser(r"~\Desktop\MM Python")]:
        if looks_like_root(d): return os.path.abspath(d)
    return None


class Paths:
    def __init__(self, root):
        self.root = root
        self.mazesim = os.path.join(root, "maze_simulator", "mazesim")
        self.mazes = os.path.join(self.mazesim, "mazes")
        self.fw = os.path.join(self.mazesim, "firmware_sim")
        self.mouse = os.path.join(self.fw, "firmware", "micromouse")
        self.sensor = os.path.join(root, "sensor_test")
        self.test = os.path.join(self.sensor, "micromouse_sensor_test")
        self.guide = os.path.join(root, "Micromouse PC Simulation & Testing Guide (START HERE).docx")

    def sketches(self, extra=()):
        out = {"Maze firmware (micromouse)": self.mouse}
        for d in sorted(glob.glob(os.path.join(self.fw, "firmware", "*"))):
            n = os.path.basename(d)
            if n in ("micromouse", "motor_test", "sensor_check") or not os.path.exists(os.path.join(d, n + ".ino")): continue
            out[f"My sketch: {n}"] = d
        for d in extra:
            if os.path.isdir(d) and os.path.normpath(d) not in map(os.path.normpath, out.values()): out[f"Other: {os.path.basename(d)}"] = d
        out["Sensor + motor test (micromouse_sensor_test)"] = self.test
        for n in ("motor_test", "sensor_check"):
            p = os.path.join(self.fw, "firmware", n)
            if os.path.isdir(p): out[f"Small test: {n}"] = p
        return out


# =============================================================== running the tools
def load_module(name, path):
    """Use the .py on disk if it's there (so edits work without rebuilding the exe)."""
    if os.path.exists(path):
        spec = importlib.util.spec_from_file_location(name, path)
        mod = importlib.util.module_from_spec(spec); sys.modules[name] = mod
        spec.loader.exec_module(mod); return mod
    return __import__(name)                              # the copy bundled into the exe


def run_tool(tool, args):
    """`Micromouse Control Center.exe --tool maze|sensor [file]` - runs one tool in its own window."""
    p = Paths(os.environ.get("MM_ROOT") or find_root() or SELF_DIR)
    os.environ.setdefault("MM_FW_DIR", p.fw)
    if tool == "maze":
        sys.path.insert(0, p.fw); sys.path.insert(0, p.mazesim); os.chdir(p.mazesim)
        load_module("maze_sim", os.path.join(p.mazesim, "maze_sim.py")).main(args[0] if args else None)
    elif tool == "sensor":
        os.environ.setdefault("MM_SENSOR_DIR", p.sensor)
        sys.path.insert(0, p.sensor); os.chdir(p.sensor)
        load_module("sensor_test", os.path.join(p.sensor, "sensor_test.py")).main()


def pythonw():
    if os.name == "nt":
        w = os.path.join(os.path.dirname(sys.executable), "pythonw.exe")
        if os.path.exists(w): return w
    return sys.executable


def launch(tool, args=(), env=None):
    cmd = [sys.executable, "--tool", tool] if FROZEN else [pythonw(), os.path.abspath(__file__), "--tool", tool]
    e = dict(os.environ); e.update(env or {})
    return subprocess.Popen(cmd + list(args), env=e, creationflags=NOWIN)


def open_path(p):
    if not os.path.exists(p): messagebox.showerror(APP_NAME, f"Not found:\n{p}"); return
    if os.name == "nt": os.startfile(p)
    elif sys.platform == "darwin": subprocess.Popen(["open", p])
    else: subprocess.Popen(["xdg-open", p])


def open_in_editor(p):
    if os.name == "nt": subprocess.Popen(["notepad.exe", p])
    else: open_path(p)


# =============================================================== checks
def open_sac():
    """Open Windows Security on the Smart App Control page (falls back to App & browser control)."""
    for uri in ("windowsdefender://smartapp/", "windowsdefender://appbrowser/"):
        try: os.startfile(uri); return
        except OSError: pass


def find_gxx(paths):
    try:
        spec = importlib.util.spec_from_file_location("build_sim_chk", os.path.join(paths.fw, "build_sim.py"))
        m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
        return m.find_gxx()
    except Exception:
        return shutil.which("g++")


def find_arduino():
    for p in [r"C:\Program Files\Arduino IDE\Arduino IDE.exe", os.path.expandvars(r"%LOCALAPPDATA%\Programs\Arduino IDE\Arduino IDE.exe"),
              r"C:\Program Files (x86)\Arduino\arduino.exe", r"C:\Program Files\Arduino\arduino.exe"]:
        if os.path.exists(p): return p
    return shutil.which("arduino-ide") or shutil.which("arduino")


def has_module(name):
    try: return importlib.util.find_spec(name) is not None
    except Exception: return False


def com_ports():
    try:
        from serial.tools import list_ports
        return [p.device for p in list_ports.comports()]
    except Exception: return []


# =============================================================== reading settings files (read only)
DEF_RE = re.compile(r'^\s*#define\s+(\w+)\s+(.*?)\s*(//.*)?$')
CONST_RE = re.compile(r'^\s*const\s+[\w\s\*]*?\s*\*?\s*(\w+)((?:\[\d*\])*)\s*=\s*(.*?);\s*(//.*)?$')


def read_values(path):
    out = {}
    try: lines = open(path, encoding="utf-8", errors="replace").read().split("\n")
    except Exception: return out
    for ln in lines:
        m = DEF_RE.match(ln) or CONST_RE.match(ln)
        if m:
            g = m.groups()
            out[g[0]] = g[1] if m.re is DEF_RE else g[2]
    return out


def num(v, default=0.0):
    try: return float(str(v).rstrip("fFuUlL").strip())
    except Exception: return default


def file_summary(path):
    """first comment lines of a settings file, e.g. 'MAZE + RUN SETTINGS - Maze size, start…'"""
    try:
        txt = [l.strip("/ ").strip() for l in open(path, encoding="utf-8", errors="replace").read().split("\n")[:6]
               if l.startswith("//") and not set(l.strip("/ ")) <= set("=")]
        return next((t for t in txt[1:3] if t and not t.startswith("Part of")), txt[0] if txt else "")
    except Exception: return ""


# =============================================================== UI helpers
WRAP = []                                   # (label, space taken by things beside it) - re-wrapped to the page width


def wrap(lbl, used):
    WRAP.append((lbl, used)); return lbl


class Scroll(ttk.Frame):
    def __init__(self, master):
        super().__init__(master, style="Bg.TFrame")
        self.cv = tk.Canvas(self, bg=COL["bg"], highlightthickness=0, bd=0)
        sb = ttk.Scrollbar(self, orient="vertical", command=self.cv.yview)
        self.inner = ttk.Frame(self.cv, style="Bg.TFrame")
        self.win = self.cv.create_window(0, 0, window=self.inner, anchor="nw")
        self.cv.configure(yscrollcommand=sb.set)
        self.cv.pack(side="left", fill="both", expand=True); sb.pack(side="right", fill="y")
        self.inner.bind("<Configure>", lambda e: self.cv.configure(scrollregion=self.cv.bbox("all")))
        self.cv.bind("<Configure>", lambda e: self.cv.itemconfigure(self.win, width=e.width))
        self.cv.bind("<Enter>", lambda e: self.cv.bind_all("<MouseWheel>", self._wheel))
        self.cv.bind("<Leave>", lambda e: self.cv.unbind_all("<MouseWheel>"))
        self.cv.bind_all("<Button-4>", lambda e: self.cv.yview_scroll(-2, "units"))
        self.cv.bind_all("<Button-5>", lambda e: self.cv.yview_scroll(2, "units"))

    def _wheel(self, e): self.cv.yview_scroll(int(-e.delta / 40), "units")


def card(parent, title=None):
    box = tk.Frame(parent, bg=COL["line"], bd=0); box.pack(fill="x", pady=8)          # 1 px outline
    tk.Frame(box, bg=CUR["acc"], width=5).pack(side="left", fill="y", padx=(1, 0), pady=1)   # page-colour stripe
    f = ttk.Frame(box, style="Card.TFrame", padding=(18, 14)); f.pack(side="left", fill="both", expand=True, padx=(0, 1), pady=1)
    if title: ttk.Label(f, text=title, style="CardTitle.TLabel").pack(anchor="w", pady=(0, 10))
    f.box = box                                     # pack/size the whole card with f.box
    return f


def steps(parent, items):
    for n, t in enumerate(items, 1):
        r = ttk.Frame(parent, style="Card.TFrame"); r.pack(fill="x", pady=2)
        ttk.Label(r, text=f"{n}", style="Num.TLabel", width=3, anchor="center").pack(side="left", anchor="n", padx=(0, 8))
        wrap(ttk.Label(r, text=t, style="Card.TLabel", wraplength=760, justify="left"), 120).pack(side="left", fill="x")


def note(parent, text, style="Dim.TLabel"):
    wrap(ttk.Label(parent, text=text, style=style, wraplength=780, justify="left"), 70).pack(anchor="w", pady=(6, 0))


def row(parent, label, widget_fn, width=16):
    r = ttk.Frame(parent, style="Card.TFrame"); r.pack(fill="x", pady=3)
    ttk.Label(r, text=label, style="Card.TLabel", width=width).pack(side="left")
    w = widget_fn(r); w.pack(side="left")
    return r, w


def table(parent, headers, data, widths=None):
    f = ttk.Frame(parent, style="Card.TFrame"); f.pack(fill="x", pady=4)
    widths = widths or [380] * len(headers)
    for c, h in enumerate(headers):
        ttk.Label(f, text=h, style="Th.TLabel").grid(row=0, column=c, sticky="w", padx=(0, 18), pady=(0, 4))
    for r, line in enumerate(data, 1):
        for c, v in enumerate(line):
            l = ttk.Label(f, text=v, style="Card.TLabel", wraplength=widths[c], justify="left")
            l.grid(row=r, column=c, sticky="nw", padx=(0, 18), pady=2)
            if c == len(line) - 1 and c > 0: wrap(l, 70 + sum(widths[:c]) + 18 * c)
    f.columnconfigure(len(headers) - 1, weight=1)
    return f


def fit_screen(root):
    """Open maximized (Windows title bar keeps minimize / maximize / close). F11 = full screen, Esc = leave it."""
    try:
        if os.name == "nt": root.state("zoomed")
        else: root.attributes("-zoomed", True)
    except Exception:
        root.geometry(f"{root.winfo_screenwidth()}x{root.winfo_screenheight() - 80}+0+0")
    def toggle(e=None): root.attributes("-fullscreen", not root.attributes("-fullscreen"))
    root.bind("<F11>", toggle)
    root.bind("<Escape>", lambda e: root.attributes("-fullscreen", False))


# =============================================================== the app
class App:
    PAGES = [("home", "⌂   Home"), ("maze", "▦   Maze simulator"), ("builder", "✎   Maze builder"),
             ("fw", "⚙   Firmware simulator"), ("sensor", "◎   Sensor & motor test"), ("flash", "⇩   Flash the mouse"),
             ("settings", "☰   Settings files"), ("enc", "#   Encoder calculator"), ("help", "?   Help")]

    def __init__(self, root):
        self.root = root
        root.title(APP_NAME); root.geometry("1280x820"); root.minsize(900, 600); root.configure(bg=COL["bg"])
        self.cfg = load_cfg()
        r = find_root(); self.p = Paths(r) if r else None
        self.style(); self.build_shell()
        self.show("home")

    # ---------------------------------------------------------- look
    def style(self):
        s = ttk.Style(); s.theme_use("clam"); self.s = s
        F = "Segoe UI" if os.name == "nt" else "DejaVu Sans"; self.F = F
        C = COL
        s.configure(".", background=C["bg"], foreground=C["fg"], font=(F, 10), fieldbackground=C["field"],
                    bordercolor=C["line"], lightcolor=C["line"], darkcolor=C["line"], troughcolor=C["bg"], focuscolor=C["acc"])
        s.configure("Bg.TFrame", background=C["bg"]); s.configure("Side.TFrame", background=C["side"])
        s.configure("Card.TFrame", background=C["panel"], relief="flat", borderwidth=0)
        for n, fg, f in [("Card", C["fg"], (F, 10)), ("Dim", C["dim"], (F, 9)), ("Ok", C["ok"], (F, 10, "bold")), ("Bad", C["bad"], (F, 10, "bold")),
                         ("Warn", C["warn"], (F, 10, "bold")), ("Th", C["dim"], (F, 8, "bold")), ("CardTitle", C["fg"], (F, 13, "bold"))]:
            s.configure(n + ".TLabel", background=C["panel"], foreground=fg, font=f)
        s.configure("H1.TLabel", background=C["bg"], foreground=C["fg"], font=(F, 22, "bold"))
        s.configure("Sub.TLabel", background=C["bg"], foreground=C["dim"], font=(F, 10))
        s.configure("Brand.TLabel", background=C["side"], foreground="white", font=(F, 15, "bold"))
        s.configure("BrandSub.TLabel", background=C["side"], foreground=C["sidedim"], font=(F, 9))
        s.configure("TButton", background=C["btn"], foreground=C["fg"], padding=(14, 8), borderwidth=0, focuscolor=C["btn"])
        s.map("TButton", background=[("active", C["btnh"])])
        s.configure("Small.TButton", padding=(10, 5))
        for w in ("TCheckbutton", "TRadiobutton"):
            s.configure(w, background=C["panel"], foreground=C["fg"], indicatorbackground=C["field"]); s.map(w, background=[("active", C["panel"])])
        s.configure("TCombobox", fieldbackground=C["field"], background=C["btn"], foreground=C["fg"], arrowcolor=C["dim"], padding=6)
        s.map("TCombobox", fieldbackground=[("readonly", C["field"])], foreground=[("readonly", C["fg"])],
              selectbackground=[("readonly", C["field"])], selectforeground=[("readonly", C["fg"])])
        self.root.option_add("*TCombobox*Listbox.background", "white"); self.root.option_add("*TCombobox*Listbox.foreground", C["fg"])
        s.configure("TEntry", fieldbackground=C["field"], foreground=C["fg"], insertcolor=C["fg"], padding=6)
        s.configure("Vertical.TScrollbar", background=C["btn"], troughcolor=C["bg"], arrowcolor=C["dim"], borderwidth=0)
        self.accent("home")

    def accent(self, key):
        """Colour the main button, step numbers and tiles for this page."""
        a = PAGE_COL.get(key, COL["acc"]); CUR["acc"] = a; s = self.s; F = self.F
        s.configure("Big.TButton", background=a, foreground="white", padding=(22, 12), font=(F, 11, "bold"), borderwidth=0, focuscolor=a)
        s.map("Big.TButton", background=[("active", shade(a, 0.15))])
        s.configure("Num.TLabel", background=tint(a, 0.85), foreground=shade(a, 0.2), font=(F, 10, "bold"))
        s.configure("Tile.TButton", background=COL["panel2"], foreground=COL["fg"], padding=(16, 18), anchor="w", font=(F, 10), justify="left")
        s.map("Tile.TButton", background=[("active", tint(a, 0.88))])

    def build_shell(self):
        side = tk.Frame(self.root, bg=COL["side"], width=250); side.pack(side="left", fill="y"); side.pack_propagate(False)
        bh = tk.Frame(side, bg=COL["side"]); bh.pack(fill="x", padx=16, pady=(18, 16))
        tk.Label(bh, text="◆", bg=COL["side"], fg="#ffb020", font=(self.F, 20)).pack(side="left", padx=(0, 10))
        bt = tk.Frame(bh, bg=COL["side"]); bt.pack(side="left")
        ttk.Label(bt, text="Micromouse", style="Brand.TLabel").pack(anchor="w")
        ttk.Label(bt, text="Control Center", style="BrandSub.TLabel").pack(anchor="w")
        self.nav = {}
        for key, label in self.PAGES:
            icon, text = label.split(None, 1)
            col = PAGE_COL.get(key, COL["acc"])
            r = tk.Frame(side, bg=COL["side"], cursor="hand2"); r.pack(fill="x", padx=10, pady=1)
            bar = tk.Frame(r, bg=COL["side"], width=4); bar.pack(side="left", fill="y")
            chip = tk.Label(r, text=icon, bg=col, fg="white", width=2, font=(self.F, 10, "bold")); chip.pack(side="left", padx=(8, 10), pady=7)
            lab = tk.Label(r, text=text, bg=COL["side"], fg=COL["sidedim"], font=(self.F, 10), anchor="w"); lab.pack(side="left", fill="x", expand=True)
            for w in (r, chip, lab, bar): w.bind("<Button-1>", lambda e, k=key: self.show(k))
            for w in (r, lab): 
                w.bind("<Enter>", lambda e, k=key: self.nav_hover(k, True)); w.bind("<Leave>", lambda e, k=key: self.nav_hover(k, False))
            self.nav[key] = (r, bar, lab)
        ttk.Label(side, text="F11 full screen  ·  All in mm", style="BrandSub.TLabel").pack(side="bottom", anchor="w", padx=16, pady=12)
        self.body = ttk.Frame(self.root, style="Bg.TFrame"); self.body.pack(side="left", fill="both", expand=True)
        self.cur = None

    def nav_hover(self, k, on):
        if k == self.cur: return
        r, bar, lab = self.nav[k]; bg = COL["side2"] if on else COL["side"]
        r.configure(bg=bg); lab.configure(bg=bg, fg="white" if on else COL["sidedim"]); bar.configure(bg=bg)

    def show(self, key):
        self.cur = key; self.accent(key)
        for k, (r, bar, lab) in self.nav.items():
            on = k == key; bg = COL["side2"] if on else COL["side"]
            r.configure(bg=bg); bar.configure(bg=PAGE_COL.get(k, COL["acc"]) if on else bg)
            lab.configure(bg=bg, fg="white" if on else COL["sidedim"], font=(self.F, 10, "bold" if on else "normal"))
        for w in self.body.winfo_children(): w.destroy()
        sc = Scroll(self.body); sc.pack(fill="both", expand=True)
        page = ttk.Frame(sc.inner, style="Bg.TFrame", padding=(26, 18)); page.pack(fill="both", expand=True)
        WRAP.clear()
        page.bind("<Configure>", lambda e: [l.configure(wraplength=max(360, e.width - used)) for l, used in WRAP if l.winfo_exists()])
        if not self.p and key != "help": self.page_nofolder(page); return
        getattr(self, "page_" + key)(page)

    def header(self, page, title, sub):
        ttk.Label(page, text=title, style="H1.TLabel").pack(anchor="w")
        tk.Frame(page, bg=CUR["acc"], width=64, height=4).pack(anchor="w", pady=(2, 6))
        wrap(ttk.Label(page, text=sub, style="Sub.TLabel", wraplength=820, justify="left"), 40).pack(anchor="w", pady=(2, 8))

    # ---------------------------------------------------------- no folder
    def page_nofolder(self, page):
        self.header(page, "Find the MM Python folder", "The app needs the folder with maze_simulator and sensor_test in it.")
        c = card(page)
        note(c, "Put this app inside your MM Python folder (next to maze_simulator and sensor_test), or choose the folder:", "Card.TLabel")
        ttk.Button(c, text="Choose MM Python folder…", style="Big.TButton", command=self.choose_root).pack(anchor="w", pady=10)

    def choose_root(self):
        d = filedialog.askdirectory(title="Choose the MM Python folder")
        if not d: return
        if not looks_like_root(d):
            messagebox.showerror(APP_NAME, "That folder doesn't have maze_simulator and sensor_test in it."); return
        self.cfg["root"] = d; save_cfg(self.cfg); self.p = Paths(d); self.show("home")

    # ---------------------------------------------------------- HOME
    def page_home(self, page):
        self.header(page, "Welcome", "Everything for simulating and testing the micromouse, in one place. "
                    "Pick a task on the left or below. Each page has the steps and the options.")
        c = card(page, "What do you want to do?")
        grid = ttk.Frame(c, style="Card.TFrame"); grid.pack(fill="x")
        tiles = [("maze", "See the mouse solve a maze", "No robot needed"),
                 ("builder", "Make a custom maze", "Any size, start and goal - draw the walls"),
                 ("fw", "Test the mouse code on the PC", "Runs the real .ino on a fake ESP32"),
                 ("sensor", "Check sensors, motors, encoders", "Real mouse over Bluetooth or USB"),
                 ("flash", "Put code on the mouse", "Arduino IDE steps"),
                 ("settings", "Change settings", "Open the .ino / settings files")]
        icons = dict(self.PAGES)
        for i, (k, t, sub) in enumerate(tiles):
            col = PAGE_COL[k]; bg = tint(col, 0.9); bgh = tint(col, 0.8)
            tile = tk.Frame(grid, bg=bg, cursor="hand2", highlightthickness=1, highlightbackground=tint(col, 0.7))
            tile.grid(row=i // 3, column=i % 3, sticky="nsew", padx=6, pady=6)
            chip = tk.Label(tile, text=icons[k].split()[0], bg=col, fg="white", width=3, font=(self.F, 14, "bold"))
            chip.pack(side="left", padx=14, pady=16, ipady=6)
            tx = tk.Frame(tile, bg=bg); tx.pack(side="left", fill="x", expand=True, pady=12)
            l1 = tk.Label(tx, text=t, bg=bg, fg=COL["fg"], font=(self.F, 11, "bold"), anchor="w", justify="left", wraplength=240); l1.pack(anchor="w")
            l2 = tk.Label(tx, text=sub, bg=bg, fg=shade(col, 0.35), font=(self.F, 9), anchor="w", justify="left", wraplength=240); l2.pack(anchor="w")
            ws = (tile, tx, l1, l2)
            for w in ws + (chip,):
                w.bind("<Button-1>", lambda e, k=k: self.show(k))
                w.bind("<Enter>", lambda e, ws=ws, c=bgh: [x.configure(bg=c) for x in ws])
                w.bind("<Leave>", lambda e, ws=ws, c=bg: [x.configure(bg=c) for x in ws])
        for i in range(3): grid.columnconfigure(i, weight=1, uniform="tile")

        c = card(page, "System check")
        self.check_frame = ttk.Frame(c, style="Card.TFrame"); self.check_frame.pack(fill="x")
        self.run_checks()
        br = ttk.Frame(c, style="Card.TFrame"); br.pack(fill="x", pady=(8, 0))
        ttk.Button(br, text="Check again", command=self.run_checks).pack(side="left")
        ttk.Button(br, text="Create desktop shortcut", command=self.make_shortcut).pack(side="left", padx=8)
        ttk.Button(br, text="⟳ Check for updates", command=self.check_updates).pack(side="left")

        c = card(page, "First time on this computer")
        steps(c, ["Python packages (Bluetooth, USB serial) - already inside the .exe (Micromouse.bat). Running from Python instead? Click Install below once.",
                  "C++ compiler - only for the firmware simulator. Get w64devkit and unzip it to C:\\ (so C:\\w64devkit\\bin\\g++.exe exists).",
                  "Windows 11: turn off Smart App Control, or Windows blocks the firmware simulator (it builds an unsigned program each time). Windows Security → App & browser control → Smart App Control settings → Off.",
                  "Arduino IDE + ESP32 boards - only for putting code on the real mouse. See 'Flash the mouse'."])
        br = ttk.Frame(c, style="Card.TFrame"); br.pack(fill="x", pady=(8, 0))
        if not FROZEN: ttk.Button(br, text="Install Python packages", command=self.pip_install).pack(side="left", padx=(0, 8))
        ttk.Button(br, text="Get w64devkit (compiler)", command=lambda: webbrowser.open("https://github.com/skeeto/w64devkit/releases")).pack(side="left")
        ttk.Button(br, text="Get Arduino IDE", command=lambda: webbrowser.open("https://www.arduino.cc/en/software")).pack(side="left", padx=8)
        if os.name == "nt": ttk.Button(br, text="Open Smart App Control settings", command=open_sac).pack(side="left")

        c = card(page, "Folders")
        for name, path in [("MM Python", self.p.root), ("Maze firmware", self.p.mouse), ("Sensor test sketch", self.p.test), ("Mazes", self.p.mazes)]:
            r = ttk.Frame(c, style="Card.TFrame"); r.pack(fill="x", pady=2)
            ttk.Label(r, text=name, style="Card.TLabel", width=20).pack(side="left")
            ttk.Label(r, text=path, style="Dim.TLabel").pack(side="left", fill="x", expand=True)
            ttk.Button(r, text="Open", command=lambda p=path: open_path(p)).pack(side="right")

    def run_checks(self):
        f = self.check_frame
        for w in f.winfo_children(): w.destroy()
        gxx, ard, ports = find_gxx(self.p), find_arduino(), com_ports()
        pk = lambda m: ("included" if FROZEN else ("installed" if has_module(m) else "missing - click Install Python packages"))
        checks = [("Project folder", True, self.p.root, "bad"),
                  ("Bluetooth support (bleak)", FROZEN or has_module("bleak"), pk("bleak"), "bad"),
                  ("USB serial support (pyserial)", FROZEN or has_module("serial"), pk("serial"), "bad"),
                  ("C++ compiler (firmware sim)", bool(gxx), gxx or "not found - get w64devkit (only needed for the firmware sim)", "warn"),
                  ("Arduino IDE (flashing)", bool(ard), ard or "not found here - fine if it's installed somewhere else", "warn"),
                  ("Mouse COM ports", bool(ports), ", ".join(ports) or "none right now (plug the mouse in by USB)", "warn")]
        repo, ver = self.update_info()
        checks.append(("Automatic updates", bool(repo), (f"from github.com/{repo}" + (f"  ·  version {ver[:7]}" if ver else "")) if repo
                       else "off - put your GitHub repo in files\\update_source.txt", "warn"))
        for r, (name, ok, detail, lvl) in enumerate(checks):
            ttk.Label(f, text="✔" if ok else "✖", style="Ok.TLabel" if ok else ("Warn.TLabel" if lvl == "warn" else "Bad.TLabel")).grid(
                row=r, column=0, sticky="w", padx=(0, 10), pady=2)
            ttk.Label(f, text=name, style="Card.TLabel").grid(row=r, column=1, sticky="w", padx=(0, 16))
            ttk.Label(f, text=detail, style="Dim.TLabel", wraplength=560).grid(row=r, column=2, sticky="w")

    def update_info(self):
        repo, ver = "", ""
        try:
            for l in open(os.path.join(self.p.root, "update_source.txt")):
                if l.strip() and not l.strip().startswith("#"): repo = l.split()[0]; break
        except OSError: pass
        try: ver = open(os.path.join(self.p.root, ".installed_version")).read().strip()
        except OSError: pass
        return repo, ver

    def check_updates(self):
        bat = os.path.join(os.path.dirname(self.p.root), "Micromouse.bat")
        if not os.path.exists(bat) or os.name != "nt":
            messagebox.showinfo(APP_NAME, "Updates are checked by Micromouse.bat every time it starts."); return
        if not self.update_info()[0]:
            messagebox.showinfo(APP_NAME, "Automatic updates are off.\n\nPut the GitHub repo (owner/repo) in:\n" +
                                os.path.join(self.p.root, "update_source.txt")); open_path(os.path.join(self.p.root, "update_source.txt")); return
        if not messagebox.askyesno(APP_NAME, "Close the app, check GitHub for a newer version, and reopen?"): return
        subprocess.Popen(["cmd", "/c", bat], cwd=os.path.dirname(bat)); self.root.destroy()

    def pip_install(self):
        def go():
            subprocess.call([sys.executable, "-m", "pip", "install", "bleak", "pyserial"], creationflags=NOWIN)
            self.root.after(0, lambda: (messagebox.showinfo(APP_NAME, "Packages installed."), self.show("home")))
        threading.Thread(target=go, daemon=True).start()
        messagebox.showinfo(APP_NAME, "Installing bleak and pyserial in the background (about a minute)…")

    def make_shortcut(self):
        if os.name != "nt": messagebox.showinfo(APP_NAME, "Desktop shortcuts are made on Windows."); return
        target = os.path.join(os.path.dirname(self.p.root), "Micromouse.bat")      # goes through the updater
        if not os.path.exists(target): target = sys.executable
        desk = os.path.join(os.path.expanduser("~"), "Desktop")
        od = os.path.join(os.path.expanduser("~"), "OneDrive", "Desktop")
        if os.path.isdir(od): desk = od
        lnk = os.path.join(desk, APP_NAME + ".lnk")
        ico = os.path.join(self.p.root, "app", "micromouse.ico")
        ps = (f"$s=(New-Object -ComObject WScript.Shell).CreateShortcut('{lnk}');$s.TargetPath='{target}';"
              f"$s.WorkingDirectory='{os.path.dirname(target)}';$s.IconLocation='{ico}';$s.WindowStyle=7;$s.Save()")
        subprocess.call(["powershell", "-NoProfile", "-Command", ps], creationflags=NOWIN)
        messagebox.showinfo(APP_NAME, f"Shortcut made on your desktop:\n{lnk}")

    # ---------------------------------------------------------- MAZE SIMULATOR
    def maze_files(self):
        fs = sorted(glob.glob(os.path.join(self.p.mazes, "*.json")) + glob.glob(os.path.join(self.p.mazes, "*.txt")))
        return {os.path.basename(f): f for f in fs}

    def default_maze(self, mz):
        m = self.cfg.get("maze")
        return m if m in mz else ("example_16x16.json" if "example_16x16.json" in mz else next(iter(mz), ""))

    def page_maze(self, page):
        self.header(page, "Maze simulator", "Shows the mouse at real size in a maze, with live wheel speeds and all six sensors. "
                    "Use it with no robot (Demo / Firmware sim) or watch the real mouse over Bluetooth, WiFi or USB.")
        c = card(page, "Options")
        mz = self.maze_files()
        self.v_maze = tk.StringVar(value=self.default_maze(mz))
        row(c, "Maze", lambda r: ttk.Combobox(r, textvariable=self.v_maze, values=list(mz), state="readonly", width=40))
        modes = ["Demo", "Firmware sim", "Bluetooth (BLE)", "WiFi UDP", "WiFi TCP", "USB Serial"]
        self.v_mode = tk.StringVar(value=self.cfg.get("maze_mode", "Demo"))
        _, mcb = row(c, "Input", lambda r: ttk.Combobox(r, textvariable=self.v_mode, values=modes, state="readonly", width=40))
        self.mode_help = ttk.Label(c, text="", style="Dim.TLabel"); self.mode_help.pack(anchor="w", pady=(2, 6))
        mcb.bind("<<ComboboxSelected>>", lambda e: self.update_mode_help())
        self.v_ble = tk.StringVar(value=self.cfg.get("ble", "Micromouse"))
        row(c, "Bluetooth name", lambda r: ttk.Entry(r, textvariable=self.v_ble, width=42))
        self.v_mport = tk.StringVar(value=self.cfg.get("maze_port", ""))
        row(c, "COM port / UDP port", lambda r: ttk.Combobox(r, textvariable=self.v_mport, values=com_ports() + ["4210"], width=40))
        self.v_auto = tk.BooleanVar(value=self.cfg.get("auto", True))
        ttk.Checkbutton(c, text="Connect as soon as it opens", variable=self.v_auto).pack(anchor="w", pady=(6, 0))
        self.update_mode_help()
        br = ttk.Frame(c, style="Card.TFrame"); br.pack(fill="x", pady=(12, 0))
        ttk.Button(br, text="▶  Open Maze Simulator", style="Big.TButton", command=self.open_maze).pack(side="left")
        ttk.Button(br, text="✎  Make a custom maze…", command=lambda: self.show("builder")).pack(side="left", padx=10)

        c = card(page, "How to use it")
        steps(c, ["Pick a maze and an Input above, then click Open. (You can change both in the window too.)",
                  "Demo: a fake mouse drives the maze - nothing else needed.",
                  "Edit the maze: tick Edit maze, click edges to add/remove walls (red = wall). Set the Start and Goal cells. "
                  "Save / Open mazes as .json or .txt - or use the Maze builder page.",
                  "Real mouse: flash esp32_telemetry_ble (Bluetooth) or esp32_telemetry (WiFi), or the maze firmware, then pick that Input.",
                  "Reset puts the mouse back at the start; Record CSV logs a run."])
        table(c, ["Input", "Use it when"], [
            ("Demo", "No robot - fake mouse follows the left wall"),
            ("Firmware sim", "No robot - runs the real mouse code (see Firmware simulator)"),
            ("Bluetooth (BLE)", "Real mouse, name Micromouse. Don't pair it in Windows settings."),
            ("WiFi UDP", "Mouse running esp32_telemetry.ino - join its Micromouse WiFi, port 4210"),
            ("USB Serial", "Mouse on a cable - pick its COM port")], widths=[160, 560])

    def update_mode_help(self):
        h = {"Demo": "A fake mouse follows the left-hand wall. Nothing else needed.",
             "Firmware sim": "Runs the maze firmware on a simulated ESP32. Pick which code on the Firmware simulator page. Needs the C++ compiler.",
             "Bluetooth (BLE)": "Real mouse over Bluetooth. Uses the Bluetooth name below.",
             "WiFi UDP": "Join the mouse's Micromouse WiFi first. Port 4210.",
             "WiFi TCP": "Mouse runs a TCP server. Set its IP in the window, port below.",
             "USB Serial": "Mouse on a USB cable. Pick its COM port below (close the Arduino Serial Monitor first)."}
        self.mode_help.configure(text=h.get(self.v_mode.get(), ""))

    def open_maze(self, mode=None, sketch=None, auto=None, maze=None):
        if hasattr(self, "v_mode") and mode is None:
            self.cfg.update(maze=self.v_maze.get(), maze_mode=self.v_mode.get(), ble=self.v_ble.get(),
                            maze_port=self.v_mport.get(), auto=self.v_auto.get()); save_cfg(self.cfg)
        env = {"MM_ROOT": self.p.root, "MM_MODE": mode or self.v_mode.get(),
               "MM_AUTOCONNECT": "1" if (auto if auto is not None else self.v_auto.get()) else "0"}
        if hasattr(self, "v_ble"): env["MM_BLE"] = self.v_ble.get()
        if getattr(self, "v_mport", None) and self.v_mport.get(): env["MM_PORT"] = self.v_mport.get()
        if sketch: env["MM_SKETCH"] = sketch
        mp = maze or self.maze_files().get(self.v_maze.get())
        launch("maze", [mp] if mp else [], env)

    # ---------------------------------------------------------- MAZE BUILDER
    def maze_lib(self):
        if not hasattr(self, "_mlib"):
            self._mlib = load_module("maze_sim_lib", os.path.join(self.p.mazesim, "maze_sim.py"))
        return self._mlib

    def page_builder(self, page):
        self.header(page, "Maze builder", "Make your own maze: pick the size, start and goal, start empty, random or full of walls, "
                    "then click the drawing to add or remove walls. Save it and it shows up in every maze list.")
        M = self.maze_lib().Maze
        if not getattr(self, "bm", None): self.bm = M.random(16, 16, 180.0, seed=1); self.bm.name = "my_maze"
        body = ttk.Frame(page, style="Bg.TFrame"); body.pack(fill="both", expand=True)
        left = card(body, "Options"); left.box.pack_configure(side="left", fill="y", anchor="n", padx=(0, 12))
        b = self.bm
        self.bv = {k: tk.StringVar(value=v) for k, v in dict(name=b.name, w=b.w, h=b.h, mm=f"{b.cell_mm:g}", kind="Random (solvable)",
                                                                  loops="8", seed="", sx=b.start[0], sy=b.start[1], sdir=b.start_dir,
                                                                  goal="center").items()}
        def ent(lbl, key, w=10, vals=None):
            r = ttk.Frame(left, style="Card.TFrame"); r.pack(fill="x", pady=3)
            ttk.Label(r, text=lbl, style="Card.TLabel", width=16).pack(side="left")
            (ttk.Combobox(r, textvariable=self.bv[key], values=vals, width=w, state="readonly") if vals else
             ttk.Entry(r, textvariable=self.bv[key], width=w)).pack(side="left")
        ent("Name", "name", 20)
        ent("Width (cells)", "w"); ent("Height (cells)", "h"); ent("Cell size (mm)", "mm")
        ent("Start with", "kind", 18, ["Random (solvable)", "Empty (border only)", "All walls (carve it)"])
        ent("Extra openings %", "loops"); ent("Random seed", "seed")
        ttk.Label(left, text="Seed: blank = new maze every time;\na number = the same maze again.", style="Dim.TLabel").pack(anchor="w")
        ttk.Label(left, text="START", style="Th.TLabel").pack(anchor="w", pady=(10, 0))
        ent("Start x", "sx", 5); ent("Start y", "sy", 5); ent("Facing", "sdir", 5, ["N", "E", "S", "W"])
        ttk.Label(left, text="GOAL", style="Th.TLabel").pack(anchor="w", pady=(10, 0))
        ent("Goal cells", "goal", 20)
        ttk.Label(left, text="'center' = middle 2×2 (or 1 cell),\nor list cells like  7,7 7,8 8,7 8,8", style="Dim.TLabel").pack(anchor="w")
        ttk.Button(left, text="⟳  Make maze", style="Big.TButton", command=self.build_maze).pack(fill="x", pady=(12, 4))
        ttk.Button(left, text="Apply start / goal only", command=self.apply_start_goal).pack(fill="x", pady=2)

        right = card(body, "Draw"); right.box.pack_configure(side="left", fill="both", expand=True)
        tools = ttk.Frame(right, style="Card.TFrame"); tools.pack(fill="x")
        self.btool = tk.StringVar(value="walls")
        for v, t in [("walls", "Walls"), ("start", "Start cell"), ("goal", "Goal cells")]:
            ttk.Radiobutton(tools, text=t, value=v, variable=self.btool).pack(side="left", padx=(0, 14))
        self.binfo = ttk.Label(right, text="", style="Dim.TLabel"); self.binfo.pack(anchor="w", pady=(6, 0))
        self.bcv = tk.Canvas(right, bg="#0f172a", highlightthickness=0, height=520, width=520); self.bcv.pack(fill="both", expand=True, pady=8)
        self.bcv.bind("<Configure>", lambda e: self.draw_bmaze()); self.bcv.bind("<Button-1>", self.bclick)
        ttk.Label(right, text="Walls: click a line to add/remove it (red = wall).  Start / Goal: click a cell.  The outside border stays.",
                  style="Dim.TLabel", wraplength=560, justify="left").pack(anchor="w")
        br = ttk.Frame(right, style="Card.TFrame"); br.pack(fill="x", pady=(10, 0))
        ttk.Button(br, text="💾  Save to mazes folder", style="Big.TButton", command=self.save_bmaze).grid(row=0, column=0, sticky="ew", padx=(0, 6), pady=3)
        ttk.Button(br, text="▶  Save + open in Maze Simulator", command=lambda: self.save_bmaze(open_it=True)).grid(row=0, column=1, sticky="ew", pady=3)
        ttk.Button(br, text="Open a maze…", command=self.load_bmaze).grid(row=1, column=0, sticky="ew", padx=(0, 6), pady=3)
        ttk.Button(br, text="Open mazes folder", command=lambda: open_path(self.p.mazes)).grid(row=1, column=1, sticky="ew", pady=3)
        br.columnconfigure(0, weight=1); br.columnconfigure(1, weight=1)

    def _bint(self, k, lo, hi, d):
        try: return max(lo, min(hi, int(float(self.bv[k].get()))))
        except ValueError: return d

    def _bgoal(self, m):
        txt = self.bv["goal"].get().strip().lower()
        if txt in ("", "center", "centre"): m.default_goal(); return
        cells = {c for c in {(int(a), int(b_)) for a, b_ in re.findall(r"(\d+)\s*,\s*(\d+)", txt)} if m.in_bounds(*c)}
        if cells: m.goal = cells
        else: m.default_goal()

    def build_maze(self):
        M = self.maze_lib().Maze
        w, h = self._bint("w", 1, 32, 16), self._bint("h", 1, 32, 16)
        try: mm = float(self.bv["mm"].get())
        except ValueError: mm = 180.0
        kind, seed = self.bv["kind"].get(), (self.bv["seed"].get().strip() or None)
        if kind.startswith("Random"):
            m = M.random(w, h, mm, loops=self._bint("loops", 0, 100, 8) / 100, seed=seed)
        else:
            m = M(w, h, mm); m.default_goal()
            if kind.startswith("All"):
                m.hw = {(i, j) for i in range(w) for j in range(h + 1)}; m.vw = {(i, j) for i in range(w + 1) for j in range(h)}
        if not kind.startswith("Random") or self.bv["goal"].get().strip().lower() not in ("", "center", "centre"): self._bgoal(m)
        m.start = (self._bint("sx", 0, w - 1, 0), self._bint("sy", 0, h - 1, 0)); m.start_dir = self.bv["sdir"].get() or "N"
        m.name = self.bv["name"].get().strip() or f"maze_{w}x{h}"
        self.bm = m; self.bv["w"].set(w); self.bv["h"].set(h); self.draw_bmaze()

    def apply_start_goal(self):
        m = self.bm
        m.start = (self._bint("sx", 0, m.w - 1, 0), self._bint("sy", 0, m.h - 1, 0)); m.start_dir = self.bv["sdir"].get() or "N"
        self._bgoal(m); self.draw_bmaze()

    def _bgeom(self):
        cv, m = self.bcv, self.bm
        W, H = max(cv.winfo_width(), 100), max(cv.winfo_height(), 100)
        s = min((W - 40) / m.w, (H - 40) / m.h)
        return s, (W - s * m.w) / 2, (H - s * m.h) / 2

    def draw_bmaze(self):
        if not hasattr(self, "bcv") or not self.bcv.winfo_exists(): return
        cv, m = self.bcv, self.bm; cv.delete("all")
        s, ox, oy = self._bgeom()
        X = lambda i: ox + i * s; Y = lambda j: oy + (m.h - j) * s
        for (i, j) in m.goal: cv.create_rectangle(X(i), Y(j + 1), X(i + 1), Y(j), fill="#14532d", width=0)
        si, sj = m.start; cv.create_rectangle(X(si), Y(sj + 1), X(si + 1), Y(sj), fill="#1e3a8a", width=0)
        cx, cy = X(si + .5), Y(sj + .5); d = {"N": (0, -1), "S": (0, 1), "E": (1, 0), "W": (-1, 0)}.get(m.start_dir, (0, -1))
        cv.create_line(cx - d[0] * s * .25, cy - d[1] * s * .25, cx + d[0] * s * .3, cy + d[1] * s * .3, fill="white", width=max(2, s / 10), arrow="last")
        for i in range(m.w):
            for j in range(m.h + 1):
                if (i, j) not in m.hw: cv.create_line(X(i), Y(j), X(i + 1), Y(j), fill="#1f3a2a", dash=(2, 4))
        for i in range(m.w + 1):
            for j in range(m.h):
                if (i, j) not in m.vw: cv.create_line(X(i), Y(j), X(i), Y(j + 1), fill="#1f3a2a", dash=(2, 4))
        lw = max(2, s / 9)
        for (i, j) in m.hw: cv.create_line(X(i), Y(j), X(i + 1), Y(j), fill="#ef4444", width=lw, capstyle="round")
        for (i, j) in m.vw: cv.create_line(X(i), Y(j), X(i), Y(j + 1), fill="#ef4444", width=lw, capstyle="round")
        if s > 22:
            for i in range(m.w): cv.create_text(X(i + .5), Y(0) + 10, text=str(i), fill="#4b5563", font=(self.F, 8))
            for j in range(m.h): cv.create_text(X(0) - 10, Y(j + .5), text=str(j), fill="#4b5563", font=(self.F, 8))
        self.binfo.configure(text=f"{m.w} × {m.h} cells  ·  {m.w * m.cell_mm / 1000:.2f} × {m.h * m.cell_mm / 1000:.2f} m  ·  "
                                  f"{len(m.hw) + len(m.vw)} walls  ·  start {m.start}  ·  {len(m.goal)} goal cell(s)")

    def bclick(self, e):
        m = self.bm; s, ox, oy = self._bgeom()
        wx, wy = (e.x - ox) / s, m.h - (e.y - oy) / s
        if self.btool.get() != "walls":
            c = (int(wx), int(wy))
            if not m.in_bounds(*c): return
            if self.btool.get() == "start": m.start = c; self.bv["sx"].set(c[0]); self.bv["sy"].set(c[1])
            else: m.goal ^= {c}; self.bv["goal"].set(" ".join(f"{a},{b_}" for a, b_ in sorted(m.goal)))
            self.draw_bmaze(); return
        fx, fy = wx - round(wx), wy - round(wy)
        if abs(fy) < abs(fx) and abs(fy) < 0.3:              # near a horizontal line
            k = (int(wx), round(wy))
            if 0 <= k[0] < m.w and 0 < k[1] < m.h: m.hw ^= {k}
        elif abs(fx) < 0.3:
            k = (round(wx), int(wy))
            if 0 < k[0] < m.w and 0 <= k[1] < m.h: m.vw ^= {k}
        self.draw_bmaze()

    def save_bmaze(self, open_it=False):
        m = self.bm; m.name = re.sub(r"[^\w\-]+", "_", self.bv["name"].get().strip() or f"maze_{m.w}x{m.h}")
        path = os.path.join(self.p.mazes, m.name + ".json")
        if os.path.exists(path) and not open_it and not messagebox.askyesno(APP_NAME, f"{m.name}.json already exists. Replace it?"): return
        m.save(path)
        self.cfg["maze"] = m.name + ".json"; save_cfg(self.cfg)
        if open_it:
            launch("maze", [path], {"MM_ROOT": self.p.root, "MM_MODE": self.cfg.get("maze_mode", "Demo"), "MM_EDIT": "1", "MM_AUTOCONNECT": "0"})
        else:
            messagebox.showinfo(APP_NAME, f"Saved {m.name}.json in the mazes folder.\nIt's now in the maze lists on the other pages.")

    def load_bmaze(self):
        f = filedialog.askopenfilename(initialdir=self.p.mazes, filetypes=[("Maze", "*.json *.txt"), ("All", "*.*")])
        if not f: return
        try: m = self.maze_lib().Maze.load(f)
        except Exception as e: messagebox.showerror(APP_NAME, f"Couldn't read that maze:\n{e}"); return
        m.name = os.path.splitext(os.path.basename(f))[0]; self.bm = m
        for k, v in dict(name=m.name, w=m.w, h=m.h, mm=f"{m.cell_mm:g}", sx=m.start[0], sy=m.start[1], sdir=m.start_dir,
                         goal=" ".join(f"{a},{b_}" for a, b_ in sorted(m.goal))).items(): self.bv[k].set(v)
        self.draw_bmaze()

    # ---------------------------------------------------------- FIRMWARE SIM
    def sketch_path(self):
        return self.p.sketches(self.cfg.get("extra_sketches", [])).get(self.v_sketch.get(), self.p.mouse)

    def page_fw(self, page):
        self.header(page, "Firmware simulator", "Runs your real Arduino sketch on the PC against a simulated ESP32-S3 wired exactly like the schematic "
                    "(motors, ×4 encoders, six VL53L1X through the mux, buttons, LEDs, battery). If it works here, flash the same code.")
        gxx = find_gxx(self.p)
        c = card(page, "Compiler")
        ttk.Label(c, text=("✔  Found: " + gxx) if gxx else "✖  No C++ compiler found. Get w64devkit and unzip it to C:\\ (so C:\\w64devkit\\bin\\g++.exe exists).",
                  style="Ok.TLabel" if gxx else "Bad.TLabel").pack(anchor="w")
        if not gxx: ttk.Button(c, text="Get w64devkit", command=lambda: webbrowser.open("https://github.com/skeeto/w64devkit/releases")).pack(anchor="w", pady=6)
        note(c, "Windows 11: Smart App Control must be Off, or Windows blocks the simulator with "
                "\"An Application Control policy has blocked this file\". Windows Security → App & browser control → Smart App Control settings → Off.")
        if os.name == "nt": ttk.Button(c, text="Open Smart App Control settings", command=open_sac).pack(anchor="w", pady=(6, 0))

        c = card(page, "Which code")
        sk = self.p.sketches(self.cfg.get("extra_sketches", []))
        if self.cfg.get("sketch") not in sk: self.cfg["sketch"] = next(iter(sk))
        self.v_sketch = tk.StringVar(value=self.cfg["sketch"])
        _, scb = row(c, "Sketch", lambda r: ttk.Combobox(r, textvariable=self.v_sketch, values=list(sk), state="readonly", width=46))
        scb.bind("<<ComboboxSelected>>", lambda e: (self.cfg.update(sketch=self.v_sketch.get()), save_cfg(self.cfg), self.show("fw")))
        br = ttk.Frame(c, style="Card.TFrame"); br.pack(fill="x", pady=(8, 0))
        ttk.Button(br, text="＋ Make my own copy…", command=self.copy_sketch).pack(side="left")
        ttk.Button(br, text="⇩ Import folder…", command=self.import_sketches).pack(side="left", padx=8)
        ttk.Button(br, text="🗑 Delete…", command=self.delete_sketch).pack(side="left")
        br = ttk.Frame(c, style="Card.TFrame"); br.pack(fill="x", pady=(6, 0))
        ttk.Button(br, text="Open code (Arduino IDE)", command=self.open_sketch_ino).pack(side="left")
        ttk.Button(br, text="Open folder", command=lambda: open_path(self.sketch_path())).pack(side="left", padx=8)
        ttk.Button(br, text="Link outside folder…", command=self.browse_sketch).pack(side="left")
        note(c, "Everything the mouse does is set in the sketch's own files - change them in the Arduino IDE (or any editor), save, then Run it:")
        table(c, ["File", "What's in it"], [
            ("settings_maze.h", "Maze size, start, goal, search algorithm (0 flood fill, 1 modified flood fill, 2 weighted, 3 left wall, 4 right wall), "
                                "speeds, smooth turns, exploring (random_mouse adds 5 = random explorer)"),
            ("settings_drive.h", "Wheels, ×4 encoders, motor directions, driving gains, fan"),
            ("settings_sensors.h / settings_power.h", "Sensor calibration and wall distances / battery levels"),
            ("settings_comms.h", "Bluetooth to the phone's Maze Tracker / WiFi to the PC simulator (TELEMETRY_LINK)"),
            ("solver.h · motion.h · speedrun.h", "The algorithms · driving straight and turning · the speed run")], widths=[260, 520])
        note(c, "A copy is your own version of the maze firmware; the original stays untouched. Import folder copies every .ino in a folder "
                "(one sketch, a folder of sketches, or loose .ino files) in as your own sketches, with the .h files next to each one. "
                "Delete sends one of your sketches to the Recycle Bin (the built-in ones can't be deleted).")

        c = card(page, "Run it")
        mz = self.maze_files()
        self.v_fmaze = tk.StringVar(value=self.default_maze(mz))
        row(c, "Maze", lambda r: ttk.Combobox(r, textvariable=self.v_fmaze, values=list(mz), state="readonly", width=46))
        br = ttk.Frame(c, style="Card.TFrame"); br.pack(fill="x", pady=(12, 0))
        ttk.Button(br, text="▶  Run it", style="Big.TButton", command=self.run_fw).pack(side="left")
        ttk.Button(br, text="Build only (check for errors)", command=self.build_only).pack(side="left", padx=10)
        ttk.Button(br, text="✎ Make a custom maze…", command=lambda: self.show("builder")).pack(side="left")
        note(c, "Maze firmware and copies open in the Maze Simulator: S1 search, S3 speed run, S5 switches algorithm while it runs, "
                "Reset rebuilds after you change code. The sensor + motor test opens in the Sensor & Motor Test window.")
        self.build_log = tk.Text(c, height=10, bg="#0f172a", fg="#e2e8f0", insertbackground="#e2e8f0", relief="flat",
                                 font=("Consolas" if os.name == "nt" else "DejaVu Sans Mono", 9), wrap="word")
        self.build_log.pack(fill="x", pady=(10, 0)); self.build_log.insert("end", "Build output shows here.\n")

        c = card(page, "Rules for sim code")
        note(c, "Declare a function above where you use it, and every waiting loop must call millis(), delay() or read a sensor - "
                "simulated time only moves when the code touches the hardware.", "Card.TLabel")

    def copy_sketch(self):
        from tkinter import simpledialog
        src = self.sketch_path() if os.path.exists(os.path.join(self.sketch_path(), "settings_maze.h")) else self.p.mouse
        name = simpledialog.askstring(APP_NAME, f"Name for your copy of {os.path.basename(src)}\n(letters, numbers, _ only):",
                                      initialvalue="my_mouse", parent=self.root)
        if not name: return
        name = re.sub(r"\W+", "_", name.strip()).strip("_") or "my_mouse"
        dst = os.path.join(self.p.fw, "firmware", name)
        if os.path.exists(dst): messagebox.showerror(APP_NAME, f"{name} already exists."); return
        shutil.copytree(src, dst, ignore=shutil.ignore_patterns("*.bak"))
        os.rename(os.path.join(dst, os.path.basename(src) + ".ino"), os.path.join(dst, name + ".ino"))
        self.cfg["sketch"] = f"My sketch: {name}"; save_cfg(self.cfg)
        messagebox.showinfo(APP_NAME, f"Made {name}. It's selected now - change its files, then Run it.\n\n{dst}")
        self.show("fw")

    def import_sketches(self):
        d = filedialog.askdirectory(title="Choose a folder with .ino files in it (one sketch, a group of sketches, or loose .ino files)")
        if not d: return
        inos = sorted(glob.glob(os.path.join(d, "**", "*.ino"), recursive=True))
        inos = [i for i in inos if "build" not in os.path.relpath(i, d).split(os.sep)[:-1]]
        if not inos: messagebox.showerror(APP_NAME, "No .ino files in that folder (or its subfolders)."); return
        if len(inos) > 1 and not messagebox.askyesno(APP_NAME, f"Import {len(inos)} sketches?\n\n" +
                "\n".join(os.path.relpath(i, d) for i in inos[:20]) + ("\n…" if len(inos) > 20 else "")): return
        made, fwdir = [], os.path.join(self.p.fw, "firmware")
        for ino in inos:
            src = os.path.dirname(ino)
            name = re.sub(r"\W+", "_", os.path.splitext(os.path.basename(ino))[0]).strip("_") or "sketch"
            base, k = name, 2
            while os.path.exists(os.path.join(fwdir, name)): name, k = f"{base}_{k}", k + 1
            dst = os.path.join(fwdir, name); os.makedirs(dst)
            shutil.copy2(ino, os.path.join(dst, name + ".ino"))
            for f in os.listdir(src):                      # the .h/.cpp/etc next to it (not other .ino files)
                fp = os.path.join(src, f)
                if os.path.isfile(fp) and not f.endswith(".ino"): shutil.copy2(fp, os.path.join(dst, f))
            sub = os.path.join(src, "src")                 # Arduino's optional src/ folder
            if os.path.isdir(sub): shutil.copytree(sub, os.path.join(dst, "src"))
            made.append(name)
        self.cfg["sketch"] = f"My sketch: {made[0]}"; save_cfg(self.cfg)
        messagebox.showinfo(APP_NAME, f"Imported {len(made)} sketch(es):\n" + "\n".join(made) +
                            "\n\nThey're in the Sketch list now. Click Build only to check them.")
        self.show("fw")

    def delete_sketch(self):
        key, sp = self.v_sketch.get(), self.sketch_path()
        if key.startswith("Other: "):
            if messagebox.askyesno(APP_NAME, f"Remove {os.path.basename(sp)} from the list?\n(Its folder stays where it is: {sp})"):
                self.cfg["extra_sketches"] = [x for x in self.cfg.get("extra_sketches", []) if os.path.normpath(x) != os.path.normpath(sp)]
                self.cfg["sketch"] = ""; save_cfg(self.cfg); self.show("fw")
            return
        if not key.startswith("My sketch: "):
            messagebox.showinfo(APP_NAME, "That one is built in and can't be deleted.\nPick one of your sketches (My sketch: …) in the list first."); return
        name = os.path.basename(sp)
        if not messagebox.askyesno(APP_NAME, f"Delete the sketch {name}?\n\nThe whole folder goes to the Recycle Bin:\n{sp}", icon="warning"): return
        ok = False
        if os.name == "nt":
            ps = ("Add-Type -AssemblyName Microsoft.VisualBasic; [Microsoft.VisualBasic.FileIO.FileSystem]::DeleteDirectory("
                  f"'{sp}', 'OnlyErrorDialogs', 'SendToRecycleBin')")
            ok = subprocess.call(["powershell", "-NoProfile", "-Command", ps], creationflags=NOWIN) == 0 and not os.path.exists(sp)
        if not ok:
            try: shutil.rmtree(sp); ok = True
            except Exception as e: messagebox.showerror(APP_NAME, f"Couldn't delete it: {e}"); return
        for ext in ("", ".exe"):                           # its old simulator build
            b = os.path.join(self.p.fw, "build", name + "_sim" + ext)
            if os.path.isfile(b):
                try: os.remove(b)
                except Exception: pass
        self.cfg["sketch"] = ""; save_cfg(self.cfg)
        messagebox.showinfo(APP_NAME, f"Deleted {name}."); self.show("fw")

    def browse_sketch(self):
        d = filedialog.askdirectory(title="Choose a sketch folder (the folder with the .ino in it)")
        if not d: return
        if not glob.glob(os.path.join(d, "*.ino")): messagebox.showerror(APP_NAME, "No .ino file in that folder."); return
        ex = self.cfg.setdefault("extra_sketches", [])
        if d not in ex: ex.append(d)
        self.cfg["sketch"] = f"Other: {os.path.basename(d)}"; save_cfg(self.cfg); self.show("fw")

    def open_sketch_ino(self):
        sp = self.sketch_path(); ino = os.path.join(sp, os.path.basename(sp) + ".ino")
        open_path(ino if os.path.exists(ino) else sp)

    def run_fw(self):
        self.cfg.update(sketch=self.v_sketch.get(), maze=self.v_fmaze.get()); save_cfg(self.cfg)
        sp = self.sketch_path()
        if os.path.normpath(sp) == os.path.normpath(self.p.test):
            self.open_sensor(source="Firmware sim", auto=True); return
        self.open_maze(mode="Firmware sim", sketch=sp, auto=True, maze=self.maze_files().get(self.v_fmaze.get()))

    def build_only(self):
        sp = self.sketch_path(); log = self.build_log
        log.delete("1.0", "end"); log.insert("end", f"Building {os.path.basename(sp)} …\n")
        def out(t): self.root.after(0, lambda: (log.insert("end", t.rstrip() + "\n"), log.see("end")))
        def go():
            try:
                spec = importlib.util.spec_from_file_location("build_sim", os.path.join(self.p.fw, "build_sim.py"))
                m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
                ok, res = m.build(sp, force=True, log=out)
                out(("✔ Built OK: " if ok else "✖ Build failed:\n") + str(res))
            except Exception as e: out(f"✖ {e}")
        threading.Thread(target=go, daemon=True).start()

    # ---------------------------------------------------------- SENSOR TEST
    def page_sensor(self, page):
        self.header(page, "Sensor & motor test", "Checks the real hardware: all six distance sensors, both motors, the ×4 encoders and the fan. "
                    "Do this before running the maze firmware.")
        c = card(page, "Options")
        self.v_src = tk.StringVar(value=self.cfg.get("src", "Bluetooth (BLE)"))
        row(c, "Connect with", lambda r: ttk.Combobox(r, textvariable=self.v_src, state="readonly", width=40,
                                                      values=["Bluetooth (BLE)", "USB Serial", "Simulated", "Firmware sim"]))
        self.v_sble = tk.StringVar(value=self.cfg.get("ble", "Micromouse"))
        row(c, "Bluetooth name", lambda r: ttk.Entry(r, textvariable=self.v_sble, width=42))
        self.v_sport = tk.StringVar(value=self.cfg.get("sport", (com_ports() or [""])[0]))
        _, pcb = row(c, "COM port", lambda r: ttk.Combobox(r, textvariable=self.v_sport, values=com_ports(), width=40))
        pcb.bind("<Button-1>", lambda e: pcb.configure(values=com_ports()))
        self.v_sauto = tk.BooleanVar(value=self.cfg.get("sauto", True))
        ttk.Checkbutton(c, text="Connect as soon as it opens", variable=self.v_sauto).pack(anchor="w", pady=(6, 0))
        note(c, "Simulated and Firmware sim work with no robot.")
        ttk.Button(c, text="▶  Open Sensor & Motor Test", style="Big.TButton", command=self.open_sensor).pack(anchor="w", pady=(12, 0))

        c = card(page, "Before you start")
        steps(c, ["Flash the sensor test sketch (Flash the mouse page → Open sensor test sketch → Upload).",
                  "Close the Arduino Serial Monitor - it holds the COM port.",
                  "Bluetooth: don't pair Micromouse in Windows settings - the app connects by itself. The green LED turns on when connected."])
        c = card(page, "Checklist")
        table(c, ["Test", "Pass if"], [
            ("Hand in front of each sensor", "Its number changes smoothly; the right sensor on the drawing reacts"),
            ("Hold still", "± column about 1–3 mm"),
            ("Battery in, wheels lifted, Duty 30 % → Forward", "Both wheels forward, both speeds positive (≈140 mm/s)"),
            ("Spin left", "Left wheel back, right wheel forward"),
            ("Zero encoders, turn a wheel one full turn by hand", "≈ 2800 counts (see Encoder calculator)"),
            ("Fan on / STOP", "Fan spins / everything stops"),
            ("On the floor: Turn test 90° right / left", "It really turns 90°. Short → make TRACK_MM bigger, long → smaller (settings_drive.h)")], widths=[330, 420])
        table(c, ["If you see…", "Change in the sensor test's settings_drive.h"], [
            ("Wheel spins backward on Forward", "Flip LEFT_ / RIGHT_MOTOR_REVERSED"),
            ("Wheel forward but speed negative", "Flip LEFT_ / RIGHT_ENCODER_REVERSED"),
            ("Speed stays 0", "Encoder wiring: 16/17 left, 18/8 right, 3.3 V, GND")], widths=[330, 420])
        c = card(page, "Calibrate the sensors")
        steps(c, ["Put a flat wall exactly 100 mm from every sensor face.",
                  "Type  cal 100  in the window's command box.",
                  "Paste the printed SENSOR_OFFSET_MM line into settings_sensors.h of the sensor test AND the maze firmware (Settings files page)."])

    def open_sensor(self, source=None, auto=None):
        if not source:
            self.cfg.update(src=self.v_src.get(), ble=self.v_sble.get(), sport=self.v_sport.get(), sauto=self.v_sauto.get()); save_cfg(self.cfg)
        env = {"MM_ROOT": self.p.root, "MM_SOURCE": source or self.v_src.get(),
               "MM_AUTOCONNECT": "1" if (auto if auto is not None else self.v_sauto.get()) else "0"}
        if hasattr(self, "v_sble"): env["MM_BLE"] = self.v_sble.get()
        if getattr(self, "v_sport", None) and self.v_sport.get(): env["MM_PORT"] = self.v_sport.get()
        launch("sensor", [], env)

    # ---------------------------------------------------------- FLASH
    def page_flash(self, page):
        self.header(page, "Flash the mouse", "Put a sketch on the ESP32-S3 with the Arduino IDE.")
        c = card(page, "One-time setup")
        steps(c, ["Install Arduino IDE 2.",
                  "File → Preferences → Additional boards manager URLs → paste the ESP32 URL (Copy button below).",
                  "Boards Manager → install  esp32 by Espressif Systems.",
                  "Library Manager → install  VL53L1X by Pololu  (not SparkFun / Adafruit / STM32duino).",
                  "Maze firmware only: Library Manager → install  ESP32Encoder by Kevin Harrington.",
                  "Don't install ESP32 BLE Arduino or ArduinoBLE - Bluetooth and WiFi are built in."])
        br = ttk.Frame(c, style="Card.TFrame"); br.pack(fill="x", pady=(8, 0))
        ttk.Button(br, text="Get Arduino IDE", command=lambda: webbrowser.open("https://www.arduino.cc/en/software")).pack(side="left")
        ttk.Button(br, text="Copy ESP32 boards URL", command=self.copy_url).pack(side="left", padx=8)
        c = card(page, "Tools menu (every sketch)")
        table(c, ["Setting", "Set to"], [("Board", "ESP32S3 Dev Module"), ("Port", "The COM port that appears when the mouse is plugged in"),
                                         ("USB CDC On Boot", "Enabled"), ("Partition Scheme", "Huge APP (3MB No OTA/1MB SPIFFS)"),
                                         ("Flash Size", "4MB (32Mb)")], widths=[200, 520])
        c = card(page, "Open a sketch")
        for name, path, what in [("Maze firmware", os.path.join(self.p.mouse, "micromouse.ino"), "Search + speed run. S1 search, S3 speed run, S2 stop."),
                                 ("Sensor + motor test", os.path.join(self.p.test, "micromouse_sensor_test.ino"), "PC window over Bluetooth or USB."),
                                 ("BLE telemetry example", os.path.join(self.p.mazesim, "esp32_telemetry_ble", "esp32_telemetry_ble.ino"), "Sends position + sensors to the maze simulator."),
                                 ("WiFi telemetry example", os.path.join(self.p.mazesim, "esp32_telemetry", "esp32_telemetry.ino"), "Same over WiFi UDP.")]:
            r = ttk.Frame(c, style="Card.TFrame"); r.pack(fill="x", pady=4)
            ttk.Button(r, text="Open in Arduino IDE", command=lambda p=path: open_path(p)).pack(side="left")
            ttk.Label(r, text=name, style="Card.TLabel", width=24).pack(side="left", padx=10)
            ttk.Label(r, text=what, style="Dim.TLabel").pack(side="left")
        c = card(page, "Upload")
        steps(c, ["Plug in the mouse, pick the COM port, click Upload (→). The first build takes several minutes.",
                  "Stuck at 'Connecting…': hold BOOT, tap RST, let go of BOOT. Tap RST after 'Hard resetting'.",
                  "Serial Monitor at 115200 to check it started. Close it before using the PC apps."])

    def copy_url(self):
        self.root.clipboard_clear(); self.root.clipboard_append("https://espressif.github.io/arduino-esp32/package_esp32_index.json")
        messagebox.showinfo(APP_NAME, "Copied. Paste it into Arduino IDE → File → Preferences → Additional boards manager URLs.")

    # ---------------------------------------------------------- SETTINGS FILES (open only)
    def page_settings(self, page):
        self.header(page, "Settings files", "Every setting lives in the sketch's own files - one per subsystem, each a tab in the Arduino IDE. "
                    "Change them there, save, then Upload (or Reset the simulator). This app only opens them.")
        sk = self.p.sketches(self.cfg.get("extra_sketches", []))
        for label, folder in sk.items():
            if label.startswith("Small test"): continue
            files = sorted(glob.glob(os.path.join(folder, "settings_*.h")))
            ino = os.path.join(folder, os.path.basename(folder) + ".ino")
            c = card(page, label)
            r = ttk.Frame(c, style="Card.TFrame"); r.pack(fill="x", pady=(0, 6))
            ttk.Button(r, text="Open sketch in Arduino IDE", style="Big.TButton", command=lambda p=ino: open_path(p)).pack(side="left")
            ttk.Button(r, text="Open folder", command=lambda p=folder: open_path(p)).pack(side="left", padx=8)
            for f in files:
                r = ttk.Frame(c, style="Card.TFrame"); r.pack(fill="x", pady=2)
                ttk.Button(r, text="Open", command=lambda p=f: open_in_editor(p)).pack(side="left")
                ttk.Label(r, text=os.path.basename(f), style="Card.TLabel", width=22).pack(side="left", padx=10)
                wrap(ttk.Label(r, text=file_summary(f), style="Dim.TLabel", wraplength=600, justify="left"), 380).pack(side="left")
            if not files: note(c, "No settings_*.h files - the settings are in the .ino itself.")
        c = card(page, "Tips")
        steps(c, ["Open makes a quick edit in Notepad; Open sketch in Arduino IDE shows every file as a tab.",
                  "Calibration from the sensor test (SENSOR_OFFSET_MM, motor / encoder directions) uses the same names in the maze firmware - "
                  "paste the same values into both.",
                  "Your own copies (Firmware simulator → Make my own copy) have their own settings files, listed above."])

    # ---------------------------------------------------------- ENCODER CALCULATOR
    def page_enc(self, page):
        self.header(page, "Encoder calculator", "×4 quadrature: every edge on both A and B is one count. Starts from the maze firmware's "
                    "settings_drive.h - change the numbers here to try other wheels or gearboxes (nothing is saved).")
        v = read_values(os.path.join(self.p.mouse, "settings_drive.h"))
        c = card(page, "Inputs")
        self.ev = {}
        for key, label, d in [("ppr", "Encoder PPR (per motor turn, per channel)", num(v.get("ENCODER_PPR_SET"), 7)),
                              ("quad", "Counting mode (×4 / ×2 / ×1)", num(v.get("ENCODER_QUAD_MODE"), 4)),
                              ("gear", "Gear ratio", num(v.get("GEAR_RATIO_SET"), 100)),
                              ("wheel", "Wheel diameter (mm)", num(v.get("WHEEL_DIA_MM_SET"), 36)),
                              ("track", "Track - wheel centre to centre (mm)", num(v.get("TRACK_MM_SET"), 82)),
                              ("cell", "Cell size (mm)", 180)]:
            var = tk.StringVar(value=f"{d:g}"); self.ev[key] = var
            row(c, label, lambda r, var=var: ttk.Entry(r, textvariable=var, width=12), width=36)
            var.trace_add("write", lambda *a: self.calc_enc())
        c = card(page, "Results")
        self.enc_out = ttk.Frame(c, style="Card.TFrame"); self.enc_out.pack(fill="x")
        c2 = card(page, "Check it on the mouse")
        steps(c2, ["Sensor & motor test → Zero encoders.", "Mark a wheel, turn it exactly one full turn forward by hand.",
                   "Read that wheel's count: it should match 'Counts per wheel turn' above."])
        table(c2, ["You see", "Meaning / fix"], [("≈ +2800", "Correct ×4 counting"), ("≈ −2800", "Right count, wrong direction → flip *_ENCODER_REVERSED"),
                                                 ("≈ 1400", "Only one channel counting → check the A/B wires"), ("≈ 700", "Only one edge → check ENCODER_QUAD_MODE = 4"),
                                                 ("0", "No signal → 3.3 V, GND, A/B pins")], widths=[160, 560])
        self.calc_enc()

    def calc_enc(self):
        try:
            g = {k: float(v.get()) for k, v in self.ev.items()}
            cpm = g["ppr"] * g["quad"]; cpw = cpm * g["gear"]; circ = math.pi * g["wheel"]
            mmpc, cpmm, arc90 = circ / cpw, cpw / circ, math.pi * g["track"] / 4
            res = [("Counts per motor turn", f"{cpm:g}", f"{g['ppr']:g} × {g['quad']:g}"),
                   ("Counts per wheel turn", f"{cpw:,.0f}", f"× {g['gear']:g} gearbox"),
                   ("Wheel circumference", f"{circ:.1f} mm", f"π × {g['wheel']:g}"),
                   ("mm per count", f"{mmpc:.4f} mm", ""),
                   ("Counts per mm", f"{cpmm:.2f}", ""),
                   ("Counts per cell", f"{g['cell'] * cpmm:,.0f}", f"{g['cell']:g} mm"),
                   ("Counts per wheel, 90° spin in place", f"{arc90 * cpmm:,.0f}", f"π × {g['track']:g} ÷ 4 = {arc90:.1f} mm (one wheel +, one −)"),
                   ("Counts per wheel, 180° spin", f"{2 * arc90 * cpmm:,.0f}", ""),
                   ("Speed at 1000 counts/s", f"{1000 * mmpc:.1f} mm/s", "")]
        except (ValueError, ZeroDivisionError):
            res = [("Enter numbers above", "", "")]
        for w in self.enc_out.winfo_children(): w.destroy()
        for r, (a, b, cmt) in enumerate(res):
            ttk.Label(self.enc_out, text=a, style="Card.TLabel").grid(row=r, column=0, sticky="w", padx=(0, 20), pady=3)
            ttk.Label(self.enc_out, text=b, style="Ok.TLabel").grid(row=r, column=1, sticky="e", padx=(0, 20))
            ttk.Label(self.enc_out, text=cmt, style="Dim.TLabel").grid(row=r, column=2, sticky="w")

    # ---------------------------------------------------------- HELP
    def page_help(self, page):
        self.header(page, "Help", "Fixes for common problems, plus the full guide.")
        c = card(page, "Guides")
        br = ttk.Frame(c, style="Card.TFrame"); br.pack(fill="x")
        if self.p and os.path.exists(self.p.guide): ttk.Button(br, text="Open the full guide (Word)", command=lambda: open_path(self.p.guide)).pack(side="left", padx=(0, 8))
        if self.p:
            ttk.Button(br, text="Maze sim README", command=lambda: open_in_editor(os.path.join(self.p.mazesim, "README.md"))).pack(side="left")
            ttk.Button(br, text="Firmware sim README", command=lambda: open_in_editor(os.path.join(self.p.fw, "README.md"))).pack(side="left", padx=8)
            ttk.Button(br, text="Sensor test README", command=lambda: open_in_editor(os.path.join(self.p.sensor, "README.md"))).pack(side="left")
        c = card(page, "Troubleshooting")
        table(c, ["Problem", "Fix"], [
            ("Firmware sim: compiler not found", "Get w64devkit, unzip to C:\\ (Home → Get w64devkit)"),
            ("Firmware sim: 'Application Control policy has blocked this file'", "Smart App Control is on. Windows Security → App & browser control → Smart App Control settings → Off"),
            ("Firmware sim freezes", "A loop that never calls millis(), delay() or reads a sensor"),
            ("Firmware sim: 'x' was not declared", "Move the function above where it's used, or add a prototype"),
            ("Firmware sim: UDP port busy", "Close the other simulator window, wait 5 s, try again"),
            ("Window can't find Micromouse", "Bluetooth on, not paired in Windows, sketch running (green LED off = not connected)"),
            ("Can't open COM port", "Close the Arduino Serial Monitor"),
            ("BLEDevice.h: No such file", "Use the sketches in this folder (they support esp32 4.x)"),
            ("Sketch too big", "Tools → Partition Scheme → Huge APP"),
            ("ESP32Encoder won't compile", "Boards Manager → install esp32 3.x"),
            ("Upload: Failed to connect", "Hold BOOT, tap RST, release BOOT; try another data cable"),
            ("Serial Monitor blank", "USB CDC On Boot: Enabled, 115200 baud, press RST"),
            ("0 of 6 sensors", "Check SDA 13 / SCL 14 and the mux's 3.3 V / GND"),
            ("Motors don't move", "Plug in the 2S battery and switch on"),
            ("Mouse hits walls", "Calibrate sensors, check FRONT_STOP_MM_SET, lower SLOW_RUN_SPEED")], widths=[300, 450])
        c = card(page, "Wiring (ESP32-S3 GPIO)")
        table(c, ["Signal", "Pin"], [("I2C SDA / SCL → TCA9548A 0x70", "13 / 14"), ("Mux ch 0–5", "front, left, right, left45, right45, rear"),
                                     ("Left motor AIN1 / AIN2", "4 / 5"), ("Right motor BIN1 / BIN2", "6 / 7"), ("Fan", "15"),
                                     ("Left encoder A / B", "16 / 17"), ("Right encoder A / B", "18 / 8"),
                                     ("LED green / yellow / red", "9 / 10 / 11"), ("Battery divider 100k / 47k", "2"),
                                     ("Buttons S1–S8", "1, 42, 41, 40, 12, 47, 21, 39")], widths=[300, 450])


def main():
    if len(sys.argv) > 2 and sys.argv[1] == "--tool":
        run_tool(sys.argv[2], sys.argv[3:]); return
    root = tk.Tk()
    try: root.tk.call("tk", "scaling", 1.25)
    except tk.TclError: pass
    ico = os.path.join(getattr(sys, "_MEIPASS", SELF_DIR), "micromouse.ico")
    if os.name == "nt" and os.path.exists(ico):
        try: root.iconbitmap(ico)
        except tk.TclError: pass
    App(root)
    fit_screen(root)
    root.mainloop()


if __name__ == "__main__":
    main()
