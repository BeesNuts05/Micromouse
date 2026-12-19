#!/usr/bin/env python3
"""
Micromouse live maze simulator + telemetry dashboard.

- Shows where the mouse is in a maze, live, from ESP32 telemetry
  (WiFi UDP, WiFi TCP, Bluetooth LE, USB serial) or a built-in demo mouse.
- Maze editor: any size (10x6, 16x16, ...). Click walls on/off
  (red = wall, green = open), mark the start cell and goal cell(s).
- Dashboard: left/right/fan motor speeds, speed history, and the
  distance from all six VL53L1X sensors to the wall.

Only needs the Python standard library (tkinter).
Bluetooth (BLE) needs: pip install bleak      USB serial needs: pip install pyserial
Run:  python maze_sim.py            (optionally: python maze_sim.py mazes/example_16x16.json)
"""
import json, math, os, queue, random, socket, sys, threading, time, csv
from collections import deque
import tkinter as tk
from tkinter import ttk, filedialog, messagebox, simpledialog

# ----------------------------------------------------------------- settings
DEFAULT_UDP_PORT = 4210
SENSOR_MAX_MM = 2000          # bars and rays are capped at this distance
# ---- robot geometry (mm), from the Micromouse CAD drawing --------------------------
# Mouse frame: origin = point the ESP32 reports as x/y (wheel axle centre),
# +y = forward (rounded nose), +x = right side.
BOT_WIDTH_MM   = 90.16
BOT_LENGTH_MM  = 118.84
AXLE_FROM_FRONT_MM = 69.6          # nose to wheel axle; the rest is behind the axle
NOSE_ROUND_MM  = 32.0              # length of the rounded front section
WHEEL_DIA_MM, WHEEL_W_MM = 34.0, 8.0
FAN_DIA_MM, FAN_FROM_FRONT_MM = 30.0, 42.0
SENSORS = [   # (key, label, angle rel. to heading deg, sensor position (x, y) mm in mouse frame)
    ("front",   "Front",    0,   (0.0,   69.6)),
    ("left45",  "Left 45",  -45, (-33.0, 60.0)),
    ("right45", "Right 45", 45,  (33.0,  60.0)),
    ("left",    "Left",     -90, (-45.0, 38.0)),
    ("right",   "Right",    90,  (45.0,  38.0)),
    ("rear",    "Rear",     180, (0.0,  -49.2)),
]
ALIASES = {  # accepted names in telemetry -> internal key
    "x": "x", "y": "y", "xmm": "xmm", "ymm": "ymm",
    "h": "h", "heading": "h", "hdg": "h", "dir": "dir",
    "ml": "ml", "left_motor": "ml", "lm": "ml", "rpm_l": "ml",
    "mr": "mr", "right_motor": "mr", "rm": "mr", "rpm_r": "mr",
    "fan": "fan",
    "front": "front", "f": "front",
    "left": "left", "l": "left",
    "right": "right", "r": "right",
    "left45": "left45", "l45": "left45", "fl": "left45",
    "right45": "right45", "r45": "right45", "fr": "right45",
    "rear": "rear", "b": "rear", "back": "rear",
}
CSV_ORDER = ["x", "y", "h", "ml", "mr", "fan",
             "front", "left", "right", "left45", "right45", "rear"]
DIRS = {"N": 0, "E": 90, "S": 180, "W": 270}

COL = dict(bg="#101010", floor="#000000", wall="#e0262b", open="#1f9d3a",
           post="#bbbbbb", start="#1d4f91", goal="#1b6e2f", visited="#14233a",
           mouse="#ffd23f", trail="#ffd23f", panel="#1b1b1b", text="#eeeeee",
           dim="#888888", left="#4fc3f7", right="#ff8a65", fanc="#ba68c8")


# ===================================================================== MAZE

SAC_MSG = ("Windows Smart App Control blocked the simulator program that was just built (it isn't digitally signed, "
           "so Windows won't run it). Fix: Windows Security > App & browser control > Smart App Control settings > Off. "
           "Everything else (real mouse over Bluetooth/USB, Demo) still works.")


def blocked_by_windows(e):
    return getattr(e, "winerror", None) in (4551, 1260) or "Application Control" in str(e)

class Maze:
    """Cells are (i, j): i = column 0..W-1 left->right, j = row 0..H-1 bottom->top.
    hw: horizontal wall segments (i, j) = line y=j, spanning column i  (j in 0..H)
    vw: vertical wall segments   (i, j) = line x=i, spanning row j     (i in 0..W)"""

    def __init__(self, w=16, h=16, cell_mm=180.0):
        self.w, self.h, self.cell_mm = w, h, float(cell_mm)
        self.hw, self.vw = set(), set()
        self.start, self.start_dir = (0, 0), "N"
        self.goal = set()
        self.name = f"{w}x{h}"
        self.add_border()

    def add_border(self):
        for i in range(self.w):
            self.hw.add((i, 0)); self.hw.add((i, self.h))
        for j in range(self.h):
            self.vw.add((0, j)); self.vw.add((self.w, j))

    def default_goal(self):
        cx, cy = self.w // 2, self.h // 2
        if self.w % 2 == 0 and self.h % 2 == 0:
            self.goal = {(cx - 1, cy - 1), (cx, cy - 1), (cx - 1, cy), (cx, cy)}
        else:
            self.goal = {(cx, cy)}

    # walls between neighbouring cells / on the side of a cell
    def wall_side(self, i, j, side):
        if side == "N": return (i, j + 1) in self.hw
        if side == "S": return (i, j) in self.hw
        if side == "W": return (i, j) in self.vw
        if side == "E": return (i + 1, j) in self.vw

    def in_bounds(self, i, j):
        return 0 <= i < self.w and 0 <= j < self.h

    @staticmethod
    def random(w, h, cell_mm=180.0, loops=0.08, seed=None):
        rnd = random.Random(seed)
        m = Maze(w, h, cell_mm)
        m.hw = {(i, j) for i in range(w) for j in range(h + 1)}
        m.vw = {(i, j) for i in range(w + 1) for j in range(h)}
        m.default_goal()
        goal = set(m.goal)
        def edge(a, b):
            (x1, y1), (x2, y2) = a, b
            return ("h", (x1, max(y1, y2))) if x1 == x2 else ("v", (max(x1, x2), y1))
        def rm(e): (m.hw if e[0] == "h" else m.vw).discard(e[1])
        startwall = edge((0, 0), (1, 0)) if w > 1 and h > 1 else None
        seen = {(0, 0)} | goal; stack = [(0, 0)]
        while stack:
            c = stack[-1]
            opts = [(c[0] + dx, c[1] + dy) for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1))]
            opts = [n for n in opts if m.in_bounds(*n) and n not in seen and edge(c, n) != startwall]
            if not opts: stack.pop(); continue
            n = rnd.choice(opts); rm(edge(c, n)); seen.add(n); stack.append(n)
        gl = sorted(goal)
        for a in gl:
            for b in gl:
                if a < b and abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1: rm(edge(a, b))
        # one entrance into the goal: open the first goal-boundary edge that leads to a normal cell
        for g in gl:
            for dx, dy in ((0, 1), (-1, 0), (1, 0), (0, -1)):
                n = (g[0] + dx, g[1] + dy)
                if m.in_bounds(*n) and n not in goal:
                    rm(edge(g, n)); break
            else: continue
            break
        inner = [("h", k) for k in m.hw if 0 < k[1] < h] + [("v", k) for k in m.vw if 0 < k[0] < w]
        rnd.shuffle(inner)
        def post_ok(px, py):   # every post keeps at least one wall touching it
            return any(k in m.hw for k in ((px - 1, py), (px, py))) or any(k in m.vw for k in ((px, py - 1), (px, py)))
        for t, (i, j) in inner[: int(len(inner) * loops)]:
            cells = [(i, j - 1), (i, j)] if t == "h" else [(i - 1, j), (i, j)]
            if any(c in goal for c in cells) or (t, (i, j)) == startwall: continue
            s_ = m.hw if t == "h" else m.vw; s_.discard((i, j))
            ends = [(i, j), (i + 1, j)] if t == "h" else [(i, j), (i, j + 1)]
            if not all(post_ok(*p) for p in ends): s_.add((i, j))
        m.start, m.start_dir, m.name = (0, 0), "N", f"random {w}x{h}"
        return m

    # ---------------------------------------------------------- file I/O
    def to_json(self):
        return {"name": self.name, "width": self.w, "height": self.h, "cell_mm": self.cell_mm,
                "start": list(self.start), "start_dir": self.start_dir,
                "goal": sorted([list(g) for g in self.goal]),
                "walls_h": sorted([list(k) for k in self.hw]),
                "walls_v": sorted([list(k) for k in self.vw])}

    @staticmethod
    def from_json(d):
        m = Maze(int(d["width"]), int(d["height"]), d.get("cell_mm", 180))
        m.hw = {tuple(k) for k in d.get("walls_h", [])}
        m.vw = {tuple(k) for k in d.get("walls_v", [])}
        m.start = tuple(d.get("start", [0, 0])); m.start_dir = d.get("start_dir", "N")
        m.goal = {tuple(g) for g in d.get("goal", [])}
        m.name = d.get("name", f"{m.w}x{m.h}")
        return m

    def to_ascii(self):
        lines = []
        for row in range(self.h, -1, -1):
            s = "+"
            for i in range(self.w):
                s += ("---" if (i, row) in self.hw else "   ") + "+"
            lines.append(s)
            if row == 0: break
            j = row - 1; s = ""
            for i in range(self.w + 1):
                s += "|" if (i, j) in self.vw else " "
                if i < self.w:
                    s += " S " if (i, j) == self.start else (" G " if (i, j) in self.goal else "   ")
            lines.append(s)
        return "\n".join(lines) + "\n"

    @staticmethod
    def from_ascii(text, cell_mm=180.0):
        rows = [l.rstrip("\n") for l in text.splitlines() if l.strip()]
        rows = [r for r in rows if r.lstrip()[:1] in "+|o."] or rows
        H = (len(rows) - 1) // 2
        W = (len(rows[0].rstrip()) - 1) // 4
        m = Maze(W, H, cell_mm); m.hw, m.vw, m.goal = set(), set(), set()
        for k in range(H + 1):
            line = rows[2 * k].ljust(4 * W + 1); y = H - k
            for i in range(W):
                if line[4 * i + 1: 4 * i + 4].strip("-") == "" and "-" in line[4 * i + 1: 4 * i + 4]:
                    m.hw.add((i, y))
        for k in range(H):
            line = rows[2 * k + 1].ljust(4 * W + 1); y = H - 1 - k
            for i in range(W + 1):
                if line[4 * i] == "|": m.vw.add((i, y))
            for i in range(W):
                c = line[4 * i + 1: 4 * i + 4].upper()
                if "S" in c: m.start = (i, y)
                if "G" in c: m.goal.add((i, y))
        if not m.goal: m.default_goal()
        return m

    def save(self, path):
        if path.lower().endswith(".txt"):
            open(path, "w").write(self.to_ascii())
        else:
            json.dump(self.to_json(), open(path, "w"), indent=1)

    @staticmethod
    def load(path):
        txt = open(path).read()
        if txt.lstrip().startswith("{"):
            return Maze.from_json(json.loads(txt))
        return Maze.from_ascii(txt)

    # ---------------------------------------------------------- geometry
    def raycast(self, x, y, ang_deg, max_cells):
        """x, y in cell units (cell centres at i+0.5). Returns distance in cells to first wall."""
        dx, dy = math.sin(math.radians(ang_deg)), math.cos(math.radians(ang_deg))
        step, d = 0.01, 0.0
        ci, cj = math.floor(x), math.floor(y)
        while d < max_cells:
            d += step
            nx, ny = x + dx * d, y + dy * d
            ni, nj = math.floor(nx), math.floor(ny)
            if ni != ci:
                if (max(ci, ni), cj) in self.vw or not (0 <= ni < self.w): return d
                ci = ni
            if nj != cj:
                if (ci, max(cj, nj)) in self.hw or not (0 <= nj < self.h): return d
                cj = nj
        return max_cells


# =============================================================== TELEMETRY
def parse_line(line):
    """JSON {"x":..}, key=value pairs, or CSV in CSV_ORDER. Returns dict or None."""
    line = line.strip()
    if not line: return None
    out = {}
    try:
        if line.startswith("{"):
            raw = json.loads(line)
            if isinstance(raw.get("s"), dict): raw.update(raw.pop("s"))
            if isinstance(raw.get("sensors"), dict): raw.update(raw.pop("sensors"))
        elif "=" in line or ":" in line:
            raw = {}
            for part in line.replace(";", ",").split(","):
                if "=" in part: k, v = part.split("=", 1)
                elif ":" in part: k, v = part.split(":", 1)
                else: continue
                raw[k.strip()] = v.strip()
        else:
            vals = [v.strip() for v in line.split(",")]
            raw = {k: v for k, v in zip(CSV_ORDER, vals) if v != ""}
        for k, v in raw.items():
            key = ALIASES.get(str(k).strip().lower())
            if not key: continue
            if key == "dir": out["h"] = DIRS.get(str(v).strip().upper()[:1], 0); continue
            out[key] = float(v)
    except (ValueError, TypeError, json.JSONDecodeError):
        return None
    return out or None


class Source(threading.Thread):
    """Background reader. Puts (timestamp, raw_line) onto a queue."""
    def __init__(self, q, status_cb):
        super().__init__(daemon=True); self.q, self.status, self.stop_ev = q, status_cb, threading.Event()
    def stop(self): self.stop_ev.set()
    def feed(self, buf):
        *lines, rest = buf.split("\n")
        for l in lines:
            if l.strip(): self.q.put((time.time(), l.strip()))
        return rest

class UDPSource(Source):
    def __init__(self, q, status_cb, port):
        super().__init__(q, status_cb); self.port = port
    def run(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try: s.bind(("0.0.0.0", self.port))
        except OSError as e: self.status(f"UDP bind failed: {e}"); return
        s.settimeout(0.3); self.status(f"Listening UDP :{self.port}")
        while not self.stop_ev.is_set():
            try: data, addr = s.recvfrom(4096)
            except socket.timeout: continue
            self.feed(data.decode(errors="ignore") + "\n")
        s.close()

class TCPSource(Source):
    def __init__(self, q, status_cb, host, port):
        super().__init__(q, status_cb); self.host, self.port = host, port
    def run(self):
        while not self.stop_ev.is_set():
            try:
                s = socket.create_connection((self.host, self.port), timeout=3)
            except OSError as e:
                self.status(f"TCP {self.host}:{self.port} - {e}, retrying"); time.sleep(1.5); continue
            s.settimeout(0.3); self.status(f"Connected TCP {self.host}:{self.port}"); buf = ""
            while not self.stop_ev.is_set():
                try: data = s.recv(4096)
                except socket.timeout: continue
                except OSError: break
                if not data: break
                buf = self.feed(buf + data.decode(errors="ignore"))
            s.close()
            if not self.stop_ev.is_set(): self.status("TCP closed, reconnecting")

class SerialSource(Source):
    def __init__(self, q, status_cb, port, baud):
        super().__init__(q, status_cb); self.port, self.baud = port, baud
    def run(self):
        try:
            import serial
        except ImportError:
            self.status("pyserial missing: pip install pyserial"); return
        try: ser = serial.Serial(self.port, self.baud, timeout=0.3)
        except Exception as e: self.status(f"Serial: {e}"); return
        self.status(f"Serial {self.port} @ {self.baud}")
        buf = ""
        while not self.stop_ev.is_set():
            data = ser.read(ser.in_waiting or 1)
            if data: buf = self.feed(buf + data.decode(errors="ignore"))
        ser.close()

NUS_TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"   # Nordic UART Service: ESP32 -> PC notifications

class BLESource(Source):
    """Bluetooth Low Energy (ESP32-S3 has BLE only). Needs: pip install bleak"""
    def __init__(self, q, status_cb, name):
        super().__init__(q, status_cb); self.name = name
    def run(self):
        try:
            import asyncio
            from bleak import BleakScanner, BleakClient
        except ImportError:
            self.status("bleak missing: pip install bleak"); return
        async def main():
            buf = [""]
            def on_data(_, data):
                buf[0] = self.feed(buf[0] + bytes(data).decode(errors="ignore"))
            while not self.stop_ev.is_set():
                self.status(f"BLE: scanning for '{self.name}'...")
                try:
                    dev = await BleakScanner.find_device_by_filter(
                        lambda d, ad: (d.name or ad.local_name or "") == self.name, timeout=5.0)
                except Exception as e:
                    self.status(f"BLE scan failed (is Bluetooth on?): {e}"); await asyncio.sleep(2); continue
                if not dev: continue
                try:
                    async with BleakClient(dev) as client:
                        await client.start_notify(NUS_TX, on_data)
                        self.status(f"BLE connected: {self.name}")
                        while client.is_connected and not self.stop_ev.is_set():
                            await asyncio.sleep(0.2)
                except Exception as e:
                    self.status(f"BLE: {e}"); await asyncio.sleep(1)
            self.status("BLE stopped")
        asyncio.run(main())


class DemoSource(Source):
    """Fake mouse: left-hand wall follower, produces the same JSON the ESP32 would."""
    def __init__(self, q, status_cb, maze_getter):
        super().__init__(q, status_cb); self.get_maze = maze_getter
    def run(self):
        self.status("Demo mouse running")
        m = self.get_maze(); cell = m.start; hdg = DIRS.get(m.start_dir, 0)
        pos = [cell[0] + .5, cell[1] + .5]; target = None; cur_h = float(hdg); goal_pause = 0
        order = {0: "N", 90: "E", 180: "S", 270: "W"}; vec = {0: (0, 1), 90: (1, 0), 180: (0, -1), 270: (-1, 0)}
        dt = 0.05
        while not self.stop_ev.is_set():
            m = self.get_maze()
            ml = mr = 0.0
            if goal_pause > 0:
                goal_pause -= dt
                if goal_pause <= 0:
                    cell = m.start; hdg = DIRS.get(m.start_dir, 0); pos = [cell[0] + .5, cell[1] + .5]; cur_h = hdg; target = None
            elif target is None:
                if cell in m.goal: goal_pause = 2.0
                else:
                    for turn in (-90, 0, 90, 180):          # left-hand rule
                        nh = (hdg + turn) % 360
                        if not m.wall_side(cell[0], cell[1], order[nh]):
                            hdg = nh; d = vec[nh]; target = (cell[0] + d[0], cell[1] + d[1]); break
            else:
                diff = (hdg - cur_h + 540) % 360 - 180
                if abs(diff) > 2:                            # turn in place
                    stepang = math.copysign(min(abs(diff), 360 * dt), diff); cur_h = (cur_h + stepang) % 360
                    ml, mr = (220, -220) if diff > 0 else (-220, 220)
                else:
                    cur_h = hdg
                    tx, ty = target[0] + .5, target[1] + .5
                    dx, dy = tx - pos[0], ty - pos[1]; dist = math.hypot(dx, dy); sp = 2.2 * dt
                    if dist <= sp: pos = [tx, ty]; cell = target; target = None
                    else: pos[0] += dx / dist * sp; pos[1] += dy / dist * sp
                    ml = mr = 310 + random.uniform(-8, 8)
            msg = {"x": round(pos[0] - .5, 3), "y": round(pos[1] - .5, 3), "h": round(cur_h, 1),
                   "ml": round(ml, 1), "mr": round(mr, 1), "fan": 75 if goal_pause <= 0 else 0}
            for key, _, off, sp_ in SENSORS:
                sx, sy = local_to_world(pos[0], pos[1], cur_h, sp_[0], sp_[1], m.cell_mm)
                dc = m.raycast(sx, sy, cur_h + off, SENSOR_MAX_MM / m.cell_mm)
                msg[key] = round(min(SENSOR_MAX_MM, max(0, dc * m.cell_mm - 6 + random.uniform(-3, 3))))
            self.q.put((time.time(), json.dumps(msg)))
            time.sleep(dt)


FW_DIR = os.environ.get("MM_FW_DIR") or os.path.join(os.path.dirname(os.path.abspath(__file__)), "firmware_sim")
FW_SKETCH = os.path.join(FW_DIR, "firmware", "micromouse")
FW_VIEWER_PORT, FW_CMD_PORT = 4310, 4311

class FirmwareSource(Source):
    """Builds your Arduino sketch against the fake ESP32 and runs it on the simulated mouse."""
    def __init__(self, q, status_cb, serial_q, sketch, maze_json_getter, speed, vbat):
        super().__init__(q, status_cb)
        self.serial_q, self.sketch, self.get_maze = serial_q, sketch, maze_json_getter
        self.speed, self.vbat = speed, vbat
        self.proc = None; self.sock = None; self.restart_ev = threading.Event()

    def send(self, line):
        if self.sock:
            try: self.sock.sendto((line + "\n").encode(), ("127.0.0.1", FW_CMD_PORT))
            except OSError: pass

    def restart(self): self.restart_ev.set(); self._kill()

    def stop(self):
        self.stop_ev.set(); self._kill()

    def _kill(self):
        p = self.proc
        if p and p.poll() is None:
            try: p.kill()
            except OSError: pass

    def _build(self):
        if FW_DIR not in sys.path: sys.path.insert(0, FW_DIR)
        import build_sim
        self.status("Building firmware...")
        ok, res = build_sim.build(self.sketch, log=lambda t: self.serial_q.put(("info", t)))
        if not ok:
            self.serial_q.put(("err", res)); self.status("Build failed - see the Serial monitor"); return None
        return res

    def run(self):
        import subprocess, tempfile
        exe = self._build()
        if not exe: return
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try: s.bind(("127.0.0.1", FW_VIEWER_PORT))
        except OSError as e: self.status(f"Port {FW_VIEWER_PORT} busy: {e}"); return
        s.settimeout(0.2); self.sock = s
        mazefile = os.path.join(tempfile.gettempdir(), "micromouse_sim_maze.json")
        while not self.stop_ev.is_set():
            self.restart_ev.clear()
            if self.proc is not None:                      # restarting: rebuild if the sketch changed
                exe = self._build()
                if not exe: break
            open(mazefile, "w").write(self.get_maze())
            flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
            try:
                self.proc = subprocess.Popen([exe, "--maze", mazefile, "--viewer-port", str(FW_VIEWER_PORT),
                                              "--cmd-port", str(FW_CMD_PORT), "--speed", str(self.speed), "--vbat", str(self.vbat)],
                                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1,
                                             creationflags=flags)
            except OSError as e:
                self.status(SAC_MSG if blocked_by_windows(e) else f"Could not start the firmware: {e}")
                if blocked_by_windows(e): self.serial_q.put(("err", SAC_MSG))
                break
            self.serial_q.put(("clear", ""))
            threading.Thread(target=self._pump, args=(self.proc,), daemon=True).start()
            self.status("Firmware running (simulated ESP32-S3)")
            last_ping = 0
            while not self.stop_ev.is_set() and self.proc.poll() is None:
                if time.time() - last_ping > 1: self.send("ping"); last_ping = time.time()
                try: data, _ = s.recvfrom(65536)
                except socket.timeout: continue
                except OSError: continue
                for l in data.decode(errors="ignore").splitlines():
                    if l.strip(): self.q.put((time.time(), l.strip()))
            code = self.proc.poll()
            if self.stop_ev.is_set(): break
            if self.restart_ev.is_set() or code == 42:
                self.serial_q.put(("info", "--- restarting firmware ---")); continue
            self.status(f"Firmware stopped (exit code {code})"); break
        self._kill(); s.close(); self.sock = None

    def _pump(self, proc):
        for line in proc.stdout:
            self.serial_q.put(("out", line.rstrip("\n")))


# ===================================================================== APP
class App:
    def __init__(self, root, maze_path=None):
        self.root = root; root.title("Micromouse Maze Simulator"); root.configure(bg=COL["bg"])
        root.geometry("1450x880")
        self.maze = Maze.load(maze_path) if maze_path else Maze.random(16, 16, seed=1)
        self.maze_path = maze_path
        self.q = queue.Queue(); self.source = None
        self.state = {}; self.trail = deque(maxlen=6000); self.visited = set()
        self.speed_hist = deque(maxlen=240); self.msg_times = deque(maxlen=200)
        self.max_motor = 100.0; self.last_raw = ""; self.status_text = "Not connected"
        self.log_file = None; self.log_writer = None
        self.dirty_maze = True
        self.s, self.ox, self.oy = 20.0, 0.0, 0.0      # set properly on first redraw
        self.fw_state, self.fw_map, self.sim_extra = {}, None, {}
        self.serial_q = queue.Queue()
        self.build_ui()
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.after(30, self.tick)

    # ------------------------------------------------------------- layout
    def build_ui(self):
        st = ttk.Style(); st.theme_use("clam")
        for w in ("TFrame", "TLabelframe", "TLabelframe.Label", "TLabel", "TCheckbutton", "TRadiobutton"):
            st.configure(w, background=COL["panel"], foreground=COL["text"])
        st.configure("TButton", padding=4)

        top = ttk.Frame(self.root, padding=6); top.pack(side="top", fill="x")
        ttk.Label(top, text="Input:").pack(side="left")
        self.mode = tk.StringVar(value="Demo")
        cb = ttk.Combobox(top, textvariable=self.mode, width=11, state="readonly",
                          values=["Demo", "WiFi UDP", "WiFi TCP", "Bluetooth (BLE)", "USB Serial", "Firmware sim"])
        cb.pack(side="left", padx=4); cb.bind("<<ComboboxSelected>>", lambda e: self.update_conn_fields())
        self.host_lbl = ttk.Label(top, text="ESP32 IP:"); self.host = tk.StringVar(value="192.168.4.1")
        self.host_ent = ttk.Entry(top, textvariable=self.host, width=14)
        self.port_lbl = ttk.Label(top, text="Port:"); self.port = tk.StringVar(value=str(DEFAULT_UDP_PORT))
        self.port_ent = ttk.Entry(top, textvariable=self.port, width=8)
        self.baud_lbl = ttk.Label(top, text="Baud:"); self.baud = tk.StringVar(value="115200")
        self.baud_ent = ttk.Entry(top, textvariable=self.baud, width=8)
        self.ble_lbl = ttk.Label(top, text="BLE name:"); self.ble_name = tk.StringVar(value="Micromouse")
        self.ble_ent = ttk.Entry(top, textvariable=self.ble_name, width=14)
        self.sk_lbl = ttk.Label(top, text="Sketch:"); self.sketch = tk.StringVar(value=FW_SKETCH)
        self.sk_ent = ttk.Entry(top, textvariable=self.sketch, width=18)
        self.sk_btn = ttk.Button(top, text="...", width=3, command=self.pick_sketch)
        self.spd_lbl = ttk.Label(top, text="Speed:"); self.sim_speed = tk.StringVar(value="1x")
        self.spd_cb = ttk.Combobox(top, textvariable=self.sim_speed, width=5, state="readonly",
                                   values=["0.25x", "0.5x", "1x", "2x", "4x", "10x"])
        self.spd_cb.bind("<<ComboboxSelected>>", lambda e: self.fw_send(f"speed {self.speed_factor()}"))
        self.conn_widgets = [self.host_lbl, self.host_ent, self.port_lbl, self.port_ent, self.baud_lbl, self.baud_ent,
                             self.ble_lbl, self.ble_ent, self.sk_lbl, self.sk_ent, self.sk_btn, self.spd_lbl, self.spd_cb]
        self.conn_btn = ttk.Button(top, text="Connect", command=self.toggle_conn, width=11)
        self.conn_anchor = ttk.Frame(top); self.conn_anchor.pack(side="left")
        self.conn_btn.pack(side="left", padx=6)
        self.rec = tk.BooleanVar(value=False)
        ttk.Checkbutton(top, text="Record CSV", variable=self.rec, command=self.toggle_log).pack(side="left", padx=6)
        ttk.Button(top, text="Reset", command=self.reset, width=9).pack(side="left", padx=2)
        ttk.Button(top, text="Clear trail", command=self.clear_trail, width=9).pack(side="left", padx=2)
        self.update_conn_fields()


        body = ttk.Frame(self.root); body.pack(fill="both", expand=True)
        dash = ttk.Frame(body, padding=8, width=390); dash.pack(side="right", fill="y"); dash.pack_propagate(False)
        left = ttk.Frame(body); left.pack(side="left", fill="both", expand=True)

        ed = ttk.Frame(left, padding=(6, 2)); ed.pack(side="top", fill="x")
        self.edit = tk.BooleanVar(value=False)
        ttk.Checkbutton(ed, text="Edit maze", variable=self.edit, command=self.redraw_maze).pack(side="left")
        ttk.Label(ed, text="  Tool:").pack(side="left")
        self.tool = tk.StringVar(value="walls")
        for val, txt in (("walls", "Walls"), ("start", "Start cell"), ("goal", "Goal cells")):
            ttk.Radiobutton(ed, text=txt, value=val, variable=self.tool).pack(side="left", padx=3)
        ttk.Label(ed, text="  Start faces:").pack(side="left")
        self.sdir = tk.StringVar(value=self.maze.start_dir)
        sd = ttk.Combobox(ed, textvariable=self.sdir, values=list(DIRS), width=3, state="readonly")
        sd.pack(side="left"); sd.bind("<<ComboboxSelected>>", lambda e: self.set_start_dir())
        self.show_open = tk.BooleanVar(value=True)
        ttk.Checkbutton(ed, text="Show open edges (green)", variable=self.show_open,
                        command=self.redraw_maze).pack(side="left", padx=10)
        self.show_rays = tk.BooleanVar(value=True)
        ttk.Checkbutton(ed, text="Sensor rays", variable=self.show_rays).pack(side="left")
        self.show_fwmap = tk.BooleanVar(value=True)
        ttk.Checkbutton(ed, text="Mouse's map", variable=self.show_fwmap).pack(side="left", padx=8)
        info_row = ttk.Frame(left, padding=(6, 0)); info_row.pack(side="top", fill="x")
        mb = ttk.Frame(info_row); mb.pack(side="right")
        for t, c in (("New maze", self.new_maze), ("Open", self.open_maze), ("Save", self.save_maze),
                     ("Save as", lambda: self.save_maze(True))):
            ttk.Button(mb, text=t, command=c, width=8).pack(side="left", padx=2)
        self.maze_info = ttk.Label(info_row, text="", foreground=COL["dim"]); self.maze_info.pack(side="left", padx=2)

        # serial monitor (Firmware sim) - packed at the bottom only in that mode
        self.ser_frame = ttk.Frame(left, padding=(6, 0, 6, 6))
        sh = ttk.Frame(self.ser_frame); sh.pack(fill="x")
        ttk.Label(sh, text="Serial monitor").pack(side="left")
        self.ser_in = tk.StringVar()
        ent = ttk.Entry(sh, textvariable=self.ser_in, width=30); ent.pack(side="right")
        ent.bind("<Return>", lambda e: self.send_serial())
        ttk.Button(sh, text="Send", width=6, command=self.send_serial).pack(side="right", padx=4)
        ttk.Button(sh, text="Clear", width=6, command=lambda: self.ser_txt.delete("1.0", "end")).pack(side="right")
        self.ser_txt = tk.Text(self.ser_frame, height=9, bg="#0b0b0b", fg="#d0d0d0", insertbackground="white",
                               font=("Consolas", 9), relief="flat", wrap="none")
        self.ser_txt.pack(fill="x")
        self.ser_txt.tag_config("err", foreground="#ff6b6b"); self.ser_txt.tag_config("sim", foreground="#ffb000")
        self.ser_txt.tag_config("info", foreground="#7aa7ff")

        self.cv = tk.Canvas(left, bg=COL["bg"], highlightthickness=0)
        self.cv.pack(fill="both", expand=True, padx=6, pady=6)
        self.cv.bind("<Configure>", lambda e: self.redraw_maze())
        self.cv.bind("<Button-1>", self.on_click)
        self.cv.bind("<B1-Motion>", self.on_drag)
        self.drag_set = None

        # ------------------------------ dashboard
        self.status_lbl = ttk.Label(dash, text="", wraplength=360, font=("Segoe UI", 10, "bold")); self.status_lbl.pack(anchor="w")
        self.rate_lbl = ttk.Label(dash, text="", foreground=COL["dim"]); self.rate_lbl.pack(anchor="w")
        self.pos_lbl = ttk.Label(dash, text="", font=("Consolas", 11)); self.pos_lbl.pack(anchor="w", pady=(4, 6))

        mf = ttk.LabelFrame(dash, text=" Wheel speed (mm/s)  ·  fan (%) ", padding=6); mf.pack(fill="x")
        self.mcv = tk.Canvas(mf, height=104, bg=COL["panel"], highlightthickness=0); self.mcv.pack(fill="x")
        self.hcv = tk.Canvas(mf, height=80, bg="#111111", highlightthickness=0); self.hcv.pack(fill="x", pady=(6, 0))

        sf = ttk.LabelFrame(dash, text=" Distance to wall (mm) ", padding=6); sf.pack(fill="x", pady=8)
        self.scv = tk.Canvas(sf, height=196, bg=COL["panel"], highlightthickness=0); self.scv.pack(fill="x")

        bf = ttk.LabelFrame(dash, text=" Mouse board (Firmware sim) ", padding=6); bf.pack(fill="x")
        br = ttk.Frame(bf); br.pack(fill="x")
        names = {1: "S1 go", 2: "S2 stop", 3: "S3 run", 4: "S4 clr"}
        for n in range(1, 9):
            b = tk.Button(br, text=names.get(n, f"S{n}"), width=6, bg="#2b2b2b", fg="white", activebackground="#555",
                          relief="raised", bd=1, font=("Segoe UI", 8), pady=0)
            b.grid(row=(n - 1) // 4, column=(n - 1) % 4, padx=2, pady=2, sticky="ew")
            b.bind("<ButtonPress-1>", lambda e, n=n: self.fw_send(f"btn {n} 1"))
            b.bind("<ButtonRelease-1>", lambda e, n=n: self.fw_send(f"btn {n} 0"))
        lr = ttk.Frame(bf); lr.pack(fill="x", pady=(6, 0))
        self.ledcv = tk.Canvas(lr, width=96, height=26, bg=COL["panel"], highlightthickness=0); self.ledcv.pack(side="left")
        ttk.Label(lr, text="Battery V").pack(side="left", padx=(8, 2))
        self.vbat = tk.DoubleVar(value=7.8)
        tk.Spinbox(lr, from_=5.5, to=8.4, increment=0.1, textvariable=self.vbat, width=5,
                   command=lambda: self.fw_send(f"vbat {self.vbat.get():.2f}")).pack(side="left")
        self.paused = tk.BooleanVar(value=False)
        ttk.Checkbutton(lr, text="Pause", variable=self.paused,
                        command=lambda: self.fw_send(f"pause {int(self.paused.get())}")).pack(side="left", padx=8)
        self.board_lbl = ttk.Label(bf, text="", foreground=COL["dim"], font=("Consolas", 9)); self.board_lbl.pack(anchor="w", pady=(4, 0))
        self.raw_lbl = ttk.Label(dash, text="", wraplength=360, foreground=COL["dim"], font=("Consolas", 8))
        self.raw_lbl.pack(anchor="w", side="bottom")
        ttk.Label(dash, text="Edit maze: pick a tool, click the maze (red = wall).",
                  foreground=COL["dim"], justify="left").pack(anchor="w", side="bottom", pady=4)

    def update_conn_fields(self):
        for w in self.conn_widgets: w.pack_forget()
        mode = self.mode.get()
        show = {"WiFi UDP": [self.port_lbl, self.port_ent],
                "WiFi TCP": [self.host_lbl, self.host_ent, self.port_lbl, self.port_ent],
                "USB Serial": [self.port_lbl, self.port_ent, self.baud_lbl, self.baud_ent],
                "Bluetooth (BLE)": [self.ble_lbl, self.ble_ent],
                "Firmware sim": [self.sk_lbl, self.sk_ent, self.sk_btn, self.spd_lbl, self.spd_cb]}.get(mode, [])
        if hasattr(self, "ser_frame"):
            if mode == "Firmware sim": self.ser_frame.pack(side="bottom", fill="x", before=self.cv)
            else: self.ser_frame.pack_forget()
        if mode == "USB Serial":
            self.port_lbl.config(text="COM:")
            if self.port.get().isdigit(): self.port.set("COM3")
        else:
            self.port_lbl.config(text="Port:")
            if not self.port.get().isdigit(): self.port.set(str(DEFAULT_UDP_PORT if mode != "WiFi TCP" else 23))
            elif mode == "WiFi TCP" and self.port.get() == str(DEFAULT_UDP_PORT): self.port.set("23")
            elif mode == "WiFi UDP" and self.port.get() == "23": self.port.set(str(DEFAULT_UDP_PORT))
        for w in show: w.pack(side="left", padx=2, before=self.conn_btn)

    def pick_sketch(self):
        d = filedialog.askdirectory(initialdir=self.sketch.get() or FW_DIR, title="Choose the sketch folder (with the .ino)")
        if d: self.sketch.set(d)

    def speed_factor(self):
        try: return float(self.sim_speed.get().rstrip("x"))
        except ValueError: return 1.0

    def fw_send(self, line):
        if isinstance(self.source, FirmwareSource): self.source.send(line)

    def send_serial(self):
        t = self.ser_in.get()
        if not t: return
        self.fw_send("serial " + t); self.ser_in.set("")
        self.ser_txt.insert("end", "> " + t + "\n", "info"); self.ser_txt.see("end")

    def maze_changed(self, resized=False):
        """Tell a running firmware simulation about maze edits."""
        if isinstance(self.source, FirmwareSource):
            if resized: self.source.restart()
            else: self.source.send("maze " + json.dumps(self.maze.to_json()))

    def on_close(self):
        if self.source: self.source.stop()
        self.root.destroy()

    # --------------------------------------------------------- connection
    def set_status(self, s): self.status_text = s
    def toggle_conn(self):
        if self.source:
            self.source.stop(); self.source = None; self.conn_btn.config(text="Connect"); self.paused.set(False)
            self.status_text = "Disconnected"; return
        mode = self.mode.get()
        try:
            if mode == "Demo": self.source = DemoSource(self.q, self.set_status, lambda: self.maze)
            elif mode == "WiFi UDP": self.source = UDPSource(self.q, self.set_status, int(self.port.get()))
            elif mode == "Bluetooth (BLE)": self.source = BLESource(self.q, self.set_status, self.ble_name.get().strip())
            elif mode == "Firmware sim":
                self.reset_display()
                self.source = FirmwareSource(self.q, self.set_status, self.serial_q, self.sketch.get().strip(),
                                             lambda: json.dumps(self.maze.to_json()), self.speed_factor(), self.vbat.get())
            elif mode == "WiFi TCP": self.source = TCPSource(self.q, self.set_status, self.host.get().strip(), int(self.port.get()))
            else: self.source = SerialSource(self.q, self.set_status, self.port.get().strip(), int(self.baud.get()))
        except ValueError:
            messagebox.showerror("Connect", "Check the port / baud number."); return
        self.source.start(); self.conn_btn.config(text="Disconnect")

    def toggle_log(self):
        if self.rec.get():
            path = filedialog.asksaveasfilename(defaultextension=".csv", initialfile=time.strftime("run_%Y%m%d_%H%M%S.csv"))
            if not path: self.rec.set(False); return
            self.log_file = open(path, "w", newline=""); self.log_writer = csv.writer(self.log_file)
            self.log_writer.writerow(["t"] + CSV_ORDER)
        elif self.log_file:
            self.log_file.close(); self.log_file = self.log_writer = None

    def clear_trail(self): self.trail.clear(); self.visited.clear(); self.draw_visited(); self.draw_dynamic()

    def reset(self):
        """Mouse back to the start cell, clear trail, graphs and readings. Restarts the demo mouse."""
        if isinstance(self.source, FirmwareSource):
            self.reset_display(); self.source.restart(); return
        restart_demo = isinstance(self.source, DemoSource)
        if restart_demo:
            self.source.stop(); self.source = None
        while not self.q.empty():
            try: self.q.get_nowait()
            except queue.Empty: break
        self.trail.clear(); self.visited.clear(); self.speed_hist.clear(); self.msg_times.clear()
        self.max_motor = 100.0; self.last_raw = ""
        i, j = self.maze.start
        self.state = {"x": float(i), "y": float(j), "h": float(DIRS.get(self.maze.start_dir, 0))}
        self.draw_visited(); self.draw_dynamic()
        if restart_demo:
            self.source = DemoSource(self.q, self.set_status, lambda: self.maze); self.source.start()
        else:
            self.status_text = "Reset" if not self.source else self.status_text

    def reset_display(self):
        while not self.q.empty():
            try: self.q.get_nowait()
            except queue.Empty: break
        self.trail.clear(); self.visited.clear(); self.speed_hist.clear(); self.msg_times.clear()
        self.fw_state, self.fw_map, self.sim_extra = {}, None, {}
        i, j = self.maze.start
        self.state = {"x": float(i), "y": float(j), "h": float(DIRS.get(self.maze.start_dir, 0))}
        self.draw_visited(); self.draw_dynamic()

    # --------------------------------------------------------- maze files
    def new_maze(self):
        dlg = NewMazeDialog(self.root)
        if not dlg.result: return
        w, h, mm, kind = dlg.result
        if kind == "random": m = Maze.random(w, h, mm)
        else:
            m = Maze(w, h, mm); m.default_goal()
            if kind == "grid":
                m.hw = {(i, j) for i in range(w) for j in range(h + 1)}
                m.vw = {(i, j) for i in range(w + 1) for j in range(h)}
        self.maze, self.maze_path = m, None; self.sdir.set(m.start_dir); self.clear_trail(); self.redraw_maze()
        self.maze_changed(resized=True)

    def open_maze(self):
        p = filedialog.askopenfilename(filetypes=[("Maze files", "*.json *.txt"), ("All", "*.*")])
        if not p: return
        try: self.maze = Maze.load(p)
        except Exception as e: messagebox.showerror("Open maze", f"Couldn't read that maze:\n{e}"); return
        self.maze_path = p; self.sdir.set(self.maze.start_dir); self.clear_trail(); self.redraw_maze()
        self.maze_changed(resized=True)

    def save_maze(self, ask=False):
        p = self.maze_path
        if ask or not p or not p.lower().endswith((".json", ".txt")):
            p = filedialog.asksaveasfilename(defaultextension=".json", initialfile=f"maze_{self.maze.w}x{self.maze.h}.json",
                                             filetypes=[("Maze JSON", "*.json"), ("ASCII maze", "*.txt")])
            if not p: return
        self.maze.name = os.path.splitext(os.path.basename(p))[0]
        self.maze.save(p); self.maze_path = p; self.set_status(f"Saved {os.path.basename(p)}")

    def set_start_dir(self): self.maze.start_dir = self.sdir.get(); self.redraw_maze(); self.maze_changed()

    # ------------------------------------------------------------ editing
    def to_world(self, px, py):
        return (px - self.ox) / self.s, self.maze.h - (py - self.oy) / self.s
    def X(self, wx): return self.ox + wx * self.s
    def Y(self, wy): return self.oy + (self.maze.h - wy) * self.s

    def edge_at(self, px, py):
        wx, wy = self.to_world(px, py); m = self.maze
        dv, dh = abs(wx - round(wx)), abs(wy - round(wy))
        if min(dv, dh) > 0.22: return None
        if dv < dh:
            i, j = round(wx), math.floor(wy)
            if 0 <= i <= m.w and 0 <= j < m.h: return ("v", (i, j))
        else:
            i, j = math.floor(wx), round(wy)
            if 0 <= i < m.w and 0 <= j <= m.h: return ("h", (i, j))
        return None

    def on_click(self, e):
        if not self.edit.get(): return
        m = self.maze; tool = self.tool.get()
        if tool == "walls":
            ed = self.edge_at(e.x, e.y)
            if not ed: self.drag_set = None; return
            s = m.hw if ed[0] == "h" else m.vw
            self.drag_set = ed[1] not in s          # dragging paints the same state
            (s.add if self.drag_set else s.discard)(ed[1])
        else:
            wx, wy = self.to_world(e.x, e.y); c = (math.floor(wx), math.floor(wy))
            if not m.in_bounds(*c): return
            if tool == "start": m.start = c
            else: m.goal.symmetric_difference_update({c})
        self.redraw_maze(); self.maze_changed()

    def on_drag(self, e):
        if not self.edit.get() or self.tool.get() != "walls" or self.drag_set is None: return
        ed = self.edge_at(e.x, e.y)
        if not ed: return
        s = self.maze.hw if ed[0] == "h" else self.maze.vw
        if (ed[1] in s) != self.drag_set:
            (s.add if self.drag_set else s.discard)(ed[1]); self.redraw_maze(); self.maze_changed()

    # ------------------------------------------------------------ drawing
    def redraw_maze(self):
        cv, m = self.cv, self.maze
        W, H = max(cv.winfo_width(), 50), max(cv.winfo_height(), 50); pad = 22
        self.s = min((W - 2 * pad) / m.w, (H - 2 * pad) / m.h)
        self.ox = (W - self.s * m.w) / 2; self.oy = (H - self.s * m.h) / 2
        cv.delete("maze"); X, Y, s = self.X, self.Y, self.s
        cv.create_rectangle(X(0), Y(m.h), X(m.w), Y(0), fill=COL["floor"], outline="", tags="maze")
        for (i, j) in m.goal:
            cv.create_rectangle(X(i), Y(j + 1), X(i + 1), Y(j), fill=COL["goal"], outline="", tags="maze")
        i, j = m.start
        cv.create_rectangle(X(i), Y(j + 1), X(i + 1), Y(j), fill=COL["start"], outline="", tags="maze")
        a = math.radians(DIRS.get(m.start_dir, 0)); cx, cy = X(i + .5), Y(j + .5); r = s * .28
        cv.create_line(cx - math.sin(a) * r, cy + math.cos(a) * r, cx + math.sin(a) * r, cy - math.cos(a) * r,
                       arrow="last", fill="white", width=max(1, s * .06), tags="maze")
        fs = max(7, min(12, int(s * .16)))
        cv.create_text(X(i + .5), Y(j + .15), text="START", fill="white", font=("Segoe UI", fs), tags="maze")
        if m.goal:
            gx = sum(g[0] for g in m.goal) / len(m.goal) + .5; gy = sum(g[1] for g in m.goal) / len(m.goal) + .5
            cv.create_text(X(gx), Y(gy), text="GOAL", fill="white", font=("Segoe UI", fs + 2, "bold"), tags="maze")
        wt = max(2, s * .1); show_open = self.show_open.get()
        for i in range(m.w):
            for j in range(m.h + 1):
                on = (i, j) in m.hw
                if on or show_open:
                    cv.create_line(X(i), Y(j), X(i + 1), Y(j), fill=COL["wall"] if on else COL["open"],
                                   width=wt if on else 1, dash=() if on else (3, 4), tags="maze")
        for i in range(m.w + 1):
            for j in range(m.h):
                on = (i, j) in m.vw
                if on or show_open:
                    cv.create_line(X(i), Y(j), X(i), Y(j + 1), fill=COL["wall"] if on else COL["open"],
                                   width=wt if on else 1, dash=() if on else (3, 4), tags="maze")
        ps = max(1.5, s * .06)
        for i in range(m.w + 1):
            for j in range(m.h + 1):
                touching = ((i - 1, j) in m.hw or (i, j) in m.hw or (i, j - 1) in m.vw or (i, j) in m.vw)
                if not touching and not self.edit.get(): continue   # e.g. no post in the middle of the goal
                cv.create_rectangle(X(i) - ps, Y(j) - ps, X(i) + ps, Y(j) + ps, fill=COL["post"], outline="", tags="maze")
        if self.edit.get():
            cv.create_rectangle(X(0) - 4, Y(m.h) - 4, X(m.w) + 4, Y(0) + 4, outline="#ffd23f", width=2, dash=(6, 4), tags="maze")
        for it in cv.find_withtag("maze"):
            if cv.type(it) == "text": cv.tag_raise(it)
        cv.tag_lower("maze")
        nw = len(m.hw) + len(m.vw)
        self.maze_info.config(text=f"{m.name}  |  {m.w} x {m.h}  |  {int(m.cell_mm)} mm cells  |  {nw} walls  |  {len(m.goal)} goal cells")
        self.draw_visited()

    def draw_visited(self):
        self.cv.delete("visit")
        X, Y, m = self.X, self.Y, self.maze
        for (i, j) in self.visited:
            if (i, j) in m.goal or (i, j) == m.start: continue
            self.cv.create_rectangle(X(i) + 2, Y(j + 1) + 2, X(i + 1) - 2, Y(j) - 2, fill=COL["visited"], outline="", tags="visit")
        self.cv.tag_raise("visit", "maze")
        # keep walls on top of the visited shading
        for it in self.cv.find_withtag("maze"):
            if self.cv.type(it) == "line": self.cv.tag_raise(it)

    def mouse_world(self):
        st, m = self.state, self.maze
        if "xmm" in st and "ymm" in st: return st["xmm"] / m.cell_mm, st["ymm"] / m.cell_mm
        if "x" in st and "y" in st: return st["x"] + .5, st["y"] + .5
        return None

    def draw_dynamic(self):
        cv = self.cv; cv.delete("dyn"); X, Y, s, m = self.X, self.Y, self.s, self.maze
        if len(self.trail) > 1:
            seg, prev = [], None
            for wx, wy in self.trail:                      # break the line where the mouse jumped (reset/teleport)
                if prev and math.hypot(wx - prev[0], wy - prev[1]) > 0.6:
                    if len(seg) >= 4: cv.create_line(*seg, fill=COL["trail"], width=max(1, s * .04), tags="dyn")
                    seg = []
                seg += [X(wx), Y(wy)]; prev = (wx, wy)
            if len(seg) >= 4: cv.create_line(*seg, fill=COL["trail"], width=max(1, s * .04), tags="dyn")
        self.draw_fw_map()
        fws = self.fw_state
        if fws and ("xmm" in fws or "x" in fws) and isinstance(self.source, FirmwareSource):
            if "xmm" in fws: gx, gy = fws["xmm"] / m.cell_mm, fws["ymm"] / m.cell_mm
            else: gx, gy = fws["x"] + .5, fws["y"] + .5
            gh = fws.get("h", 0.0)
            gp = self.body_outline(gx, gy, gh)
            cv.create_polygon(*gp, fill="", outline="#ffffff", width=1.5, dash=(4, 3), tags="dyn")
        p = self.mouse_world()
        if not p: return
        wx, wy = p; h = self.state.get("h", 0.0); cx, cy = X(wx), Y(wy)
        cm = m.cell_mm
        def P(lx, ly):
            ax, ay = local_to_world(wx, wy, h, lx, ly, cm); return X(ax), Y(ay)
        # body outline: flat back, straight sides, rounded nose
        hw = BOT_WIDTH_MM / 2; front = AXLE_FROM_FRONT_MM; back = front - BOT_LENGTH_MM
        pts = [P(-hw, back), P(hw, back), P(hw, front - NOSE_ROUND_MM)]
        for k in range(1, 18):
            t = math.pi * k / 18
            pts.append(P(hw * math.cos(t), front - NOSE_ROUND_MM + NOSE_ROUND_MM * math.sin(t)))
        pts.append(P(-hw, front - NOSE_ROUND_MM))
        cv.create_polygon(*[c for p_ in pts for c in p_], fill="#2a6f97", outline=COL["mouse"], width=2, tags="dyn")
        # wheels (on the axle, at the sides)
        for sx_ in (-1, 1):
            x0 = sx_ * (hw - WHEEL_W_MM / 2)
            corners = [P(x0 - WHEEL_W_MM / 2, -WHEEL_DIA_MM / 2), P(x0 + WHEEL_W_MM / 2, -WHEEL_DIA_MM / 2),
                       P(x0 + WHEEL_W_MM / 2, WHEEL_DIA_MM / 2), P(x0 - WHEEL_W_MM / 2, WHEEL_DIA_MM / 2)]
            cv.create_polygon(*[c for p_ in corners for c in p_], fill="#111111", outline="#666", tags="dyn")
        fx, fy = P(0, front - FAN_FROM_FRONT_MM); fr = FAN_DIA_MM / 2 / cm * s
        cv.create_oval(fx - fr, fy - fr, fx + fr, fy + fr, outline="#dddddd", width=1, tags="dyn")
        nx_, ny_ = P(0, front - 10); ax_, ay_ = P(0, front - 30)
        cv.create_line(ax_, ay_, nx_, ny_, arrow="last", fill=COL["mouse"], width=2, tags="dyn")
        if self.show_rays.get():
            for key, label, off, spos in SENSORS:
                d = self.state.get(key)
                if d is None: continue
                ox, oy = P(*spos)
                a = math.radians(h + off); L = min(d, SENSOR_MAX_MM) / cm * s
                col = dist_color(d)
                ex, ey = ox + math.sin(a) * L, oy - math.cos(a) * L
                cv.create_line(ox, oy, ex, ey, fill=col, width=1.5,
                               dash=(2, 2) if d >= SENSOR_MAX_MM else (), tags="dyn")
                cv.create_oval(ox - 2.5, oy - 2.5, ox + 2.5, oy + 2.5, fill="white", outline="", tags="dyn")
                if d < SENSOR_MAX_MM:
                    cv.create_oval(ex - 3, ey - 3, ex + 3, ey + 3, fill=col, outline="", tags="dyn")

    def body_outline(self, wx, wy, h):
        X, Y, cm = self.X, self.Y, self.maze.cell_mm
        def P(lx, ly):
            ax, ay = local_to_world(wx, wy, h, lx, ly, cm); return X(ax), Y(ay)
        hw = BOT_WIDTH_MM / 2; front = AXLE_FROM_FRONT_MM; back = front - BOT_LENGTH_MM
        pts = [P(-hw, back), P(hw, back), P(hw, front - NOSE_ROUND_MM)]
        for k in range(1, 18):
            t = math.pi * k / 18
            pts.append(P(hw * math.cos(t), front - NOSE_ROUND_MM + NOSE_ROUND_MM * math.sin(t)))
        pts.append(P(-hw, front - NOSE_ROUND_MM))
        return [c for p_ in pts for c in p_]

    def draw_fw_map(self):
        """The firmware's own map: walls it has found (white) and its flood-fill numbers."""
        fm, m = self.fw_map, self.maze
        if not fm or not self.show_fwmap.get() or not self.source: return
        W, H = int(fm.get("w", 0)), int(fm.get("h", 0)); walls = fm.get("walls", ""); dists = fm.get("dist", "")
        if W != m.w or H != m.h or len(walls) < W * H * 2: return
        X, Y, s, cv = self.X, self.Y, self.s, self.cv
        fs = max(6, min(11, int(s * .2))); lw = max(1.5, s * .035)
        for y in range(H):
            for x in range(W):
                k = (y * W + x) * 2
                b = int(walls[k:k + 2], 16)
                if len(dists) >= k + 2:
                    dv = int(dists[k:k + 2], 16)
                    if dv != 255:
                        cv.create_text(X(x + .5), Y(y + .5), text=str(dv), fill="#8fa3bf", font=("Consolas", fs), tags="dyn")
                for d, (x0, y0, x1, y1) in ((0, (x, y + 1, x + 1, y + 1)), (1, (x + 1, y, x + 1, y + 1)),
                                            (2, (x, y, x + 1, y)), (3, (x, y, x, y + 1))):
                    if (b >> d) & 1:
                        cv.create_line(X(x0), Y(y0), X(x1), Y(y1), fill="#ffffff", width=lw, tags="dyn")

    def draw_dashboard(self):
        st = self.state
        now = time.time(); rate = 0
        while self.msg_times and now - self.msg_times[0] > 2: self.msg_times.popleft()
        if len(self.msg_times) > 1: rate = len(self.msg_times) / max(.001, now - self.msg_times[0])
        age = now - self.msg_times[-1] if self.msg_times else None
        self.status_lbl.config(text=self.status_text,
                               foreground="#7CFC7C" if self.source and age is not None and age < 1 else COL["text"])
        self.rate_lbl.config(text=f"{rate:4.1f} msgs/s" + (f"   last {age:4.1f}s ago" if age is not None else "   no data yet"))
        p = self.mouse_world()
        if p:
            ci, cj = math.floor(p[0]), math.floor(p[1])
            cmm = self.maze.cell_mm
            self.pos_lbl.config(text=f"Cell ({ci},{cj})   x {p[0] * cmm:6.0f} mm  y {p[1] * cmm:6.0f} mm\nHeading {st.get('h', 0):6.1f}°")
        else: self.pos_lbl.config(text="Cell  --\nHeading --")
        self.raw_lbl.config(text="last: " + self.last_raw[:220])
        c = self.ledcv; c.delete("all"); ex = self.sim_extra
        led = ex.get("led", "000") if isinstance(self.source, FirmwareSource) else "000"
        for k, (on_col, name) in enumerate((("#ff3030", "R"), ("#ffd000", "Y"), ("#30ff60", "G"))):
            on = len(led) > k and led[k] == "1"
            c.create_oval(4 + k * 30, 3, 24 + k * 30, 23, fill=on_col if on else "#333", outline="#666")
        if isinstance(self.source, FirmwareSource) and ex:
            self.board_lbl.config(text=f"t {ex.get('t', 0):7.2f}s  bumps {ex.get('crash', 0)}  "
                                       f"enc L {ex.get('encl', 0)} R {ex.get('encr', 0)}")
        else:
            self.board_lbl.config(text="Choose Input: Firmware sim, then Connect")

        # motor bars
        c = self.mcv; c.delete("all"); w = max(c.winfo_width(), 300)
        vals = [("Left", st.get("ml"), COL["left"]), ("Right", st.get("mr"), COL["right"]), ("Fan", st.get("fan"), COL["fanc"])]
        for v in (st.get("ml"), st.get("mr"), st.get("fan")):
            if v is not None: self.max_motor = max(self.max_motor, abs(v) * 1.1)
        mid = 70 + (w - 150) / 2; half = (w - 150) / 2
        for k, (name, v, col) in enumerate(vals):
            y = 8 + k * 32
            c.create_text(6, y + 10, text=name, anchor="w", fill=COL["text"], font=("Segoe UI", 10))
            c.create_rectangle(70, y, w - 80, y + 20, outline="#444")
            c.create_line(mid, y - 2, mid, y + 22, fill="#666")
            if v is not None:
                L = max(-1, min(1, v / self.max_motor)) * half
                c.create_rectangle(mid, y + 2, mid + L, y + 18, fill=col, outline="")
                c.create_text(w - 6, y + 10, text=f"{v:7.1f}", anchor="e", fill=COL["text"], font=("Consolas", 10))
        # speed history
        c = self.hcv; c.delete("all"); w = max(c.winfo_width(), 300); hgt = 120
        c.create_line(0, hgt / 2, w, hgt / 2, fill="#333")
        c.create_text(4, 4, text=f"±{self.max_motor:.0f}", anchor="nw", fill=COL["dim"], font=("Consolas", 8))
        c.create_text(w - 4, 4, text="left", anchor="ne", fill=COL["left"], font=("Consolas", 8))
        c.create_text(w - 4, 16, text="right", anchor="ne", fill=COL["right"], font=("Consolas", 8))
        n = len(self.speed_hist)
        if n > 1:
            for idx, col in ((0, COL["left"]), (1, COL["right"])):
                pts = []
                for k, sp in enumerate(self.speed_hist):
                    pts += [k * w / (self.speed_hist.maxlen - 1), hgt / 2 - (sp[idx] / self.max_motor) * (hgt / 2 - 4)]
                c.create_line(*pts, fill=col, width=1.5)
        # sensors
        c = self.scv; c.delete("all"); w = max(c.winfo_width(), 300)
        for k, (key, label, off, _p) in enumerate(SENSORS):
            y = 6 + k * 32; d = st.get(key)
            c.create_text(6, y + 10, text=label, anchor="w", fill=COL["text"], font=("Segoe UI", 10))
            c.create_rectangle(80, y, w - 80, y + 20, outline="#444")
            if d is not None:
                L = min(d, SENSOR_MAX_MM) / SENSOR_MAX_MM * (w - 160)
                c.create_rectangle(80, y + 2, 80 + L, y + 18, fill=dist_color(d), outline="")
                txt = f"{d:6.0f}" if d < SENSOR_MAX_MM else "  max"
                c.create_text(w - 6, y + 10, text=txt, anchor="e", fill=COL["text"], font=("Consolas", 11))
            else:
                c.create_text(w - 6, y + 10, text="  --", anchor="e", fill=COL["dim"], font=("Consolas", 11))

    # --------------------------------------------------------------- loop
    def tick(self):
        try:
            self._tick()
        except Exception:
            import traceback; traceback.print_exc()
        finally:
            self.root.after(33, self.tick)        # keep running even if one frame fails

    def _tick(self):
        got = False
        try:
            while True:
                t, raw = self.q.get_nowait()
                if raw.startswith("FW "):
                    try: j = json.loads(raw[3:])
                    except ValueError: continue
                    if j.get("map"): self.fw_map = j
                    else: self.fw_state = j
                    got = True; continue
                if raw.startswith("{") and '"map"' in raw[:12]:      # the mouse's own map (real mouse or sim)
                    try: self.fw_map = json.loads(raw); got = True
                    except ValueError: pass
                    continue
                if '"sim"' in raw:
                    try: self.sim_extra = json.loads(raw)
                    except ValueError: pass
                d = parse_line(raw); self.last_raw = raw
                if not d: continue
                got = True; self.state.update(d); self.msg_times.append(t)
                p = self.mouse_world()
                if p:
                    if not self.trail or math.hypot(p[0] - self.trail[-1][0], p[1] - self.trail[-1][1]) > .02:
                        self.trail.append(p)
                    c = (math.floor(p[0]), math.floor(p[1]))
                    if self.maze.in_bounds(*c) and c not in self.visited:
                        self.visited.add(c); self.draw_visited()
                if "ml" in d or "mr" in d:
                    self.speed_hist.append((self.state.get("ml", 0.0), self.state.get("mr", 0.0)))
                if self.log_writer:
                    self.log_writer.writerow([f"{t:.3f}"] + [self.state.get(k, "") for k in CSV_ORDER])
        except queue.Empty:
            pass
        n = 0
        while not self.serial_q.empty() and n < 300:
            kind, text = self.serial_q.get_nowait(); n += 1
            if kind == "clear": self.ser_txt.delete("1.0", "end"); continue
            tag = "err" if kind == "err" else "info" if kind == "info" else ("sim" if text.startswith("[sim]") else "")
            self.ser_txt.insert("end", text + "\n", tag)
        if n:
            lines = int(self.ser_txt.index("end-1c").split(".")[0])
            if lines > 3000: self.ser_txt.delete("1.0", f"{lines - 3000}.0")
            self.ser_txt.see("end")
        if not getattr(self, "_maze_drawn", False) and self.cv.winfo_width() > 50:
            self._maze_drawn = True; self.redraw_maze()
        if got or not hasattr(self, "_drawn_once"):
            self._drawn_once = True
            self.draw_dynamic()
        self.draw_dashboard()


def local_to_world(wx, wy, h_deg, lx, ly, cell_mm):
    """Mouse-frame point (mm, +y forward, +x right) -> maze coords (cells)."""
    a = math.radians(h_deg); c, sn = math.cos(a), math.sin(a)
    return wx + (lx * c + ly * sn) / cell_mm, wy + (-lx * sn + ly * c) / cell_mm


def dist_color(d):
    if d < 60: return "#ff3b3b"
    if d < 150: return "#ffb000"
    if d < 400: return "#7CFC7C"
    return "#4fc3f7"


class NewMazeDialog(simpledialog.Dialog):
    def body(self, f):
        self.title("New maze")
        self.wv, self.hv, self.mm = tk.StringVar(value="16"), tk.StringVar(value="16"), tk.StringVar(value="180")
        self.kind = tk.StringVar(value="empty")
        for r, (t, v) in enumerate((("Width (cells)", self.wv), ("Height (cells)", self.hv), ("Cell size (mm)", self.mm))):
            tk.Label(f, text=t).grid(row=r, column=0, sticky="w"); tk.Entry(f, textvariable=v, width=8).grid(row=r, column=1)
        for r, (val, t) in enumerate((("empty", "Border only"), ("grid", "Every wall on (carve it out)"),
                                      ("random", "Random solvable maze")), start=3):
            tk.Radiobutton(f, text=t, value=val, variable=self.kind).grid(row=r, column=0, columnspan=2, sticky="w")
        return f
    def validate(self):
        try:
            w, h, mm = int(self.wv.get()), int(self.hv.get()), float(self.mm.get())
            assert 1 <= w <= 64 and 1 <= h <= 64 and mm > 0
        except Exception:
            messagebox.showerror("New maze", "Width/height 1-64, cell size > 0."); return False
        self.result = (w, h, mm, self.kind.get()); return True
    def apply(self): pass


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


def apply_presets(app, root):
    """Options passed in by the Control Center (environment variables)."""
    e = os.environ.get
    if e("MM_MODE"): app.mode.set(e("MM_MODE")); app.update_conn_fields()
    if e("MM_SKETCH"): app.sketch.set(e("MM_SKETCH"))
    if e("MM_BLE"): app.ble_name.set(e("MM_BLE"))
    if e("MM_PORT"): app.port.set(e("MM_PORT"))
    if e("MM_AUTOCONNECT") == "1": root.after(600, app.toggle_conn)
    if e("MM_EDIT") == "1": app.edit.set(True)


def main(maze_path=None):
    root = tk.Tk()
    app = App(root, maze_path)
    fit_screen(root)
    apply_presets(app, root)
    root.mainloop()


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else None)
