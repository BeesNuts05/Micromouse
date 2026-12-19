#!/usr/bin/env python3
"""Micromouse - sensor + motor test window (everything in mm).

Shows the mouse from above with all six distance sensors, their beams and readings,
both wheel speeds / encoder counts with motor + fan test buttons, and the settings.h
values the mouse is running with.

Sources (pick at the top):
  Simulated       - a fake mouse sitting in a dead-end cell, wobbling a little. No hardware.
  Firmware sim    - runs the REAL ESP32 sketch (micromouse_sensor_test.ino) in the Micromouse firmware
                    simulator, wired like the schematic.
  Bluetooth (BLE) - the real mouse running micromouse_sensor_test.ino.   needs: pip install bleak
  USB Serial      - same, over the USB cable.                       needs: pip install pyserial

All settings (calibration, wall thresholds, wheel/encoder setup, motor directions, sensor
positions) live in micromouse_sensor_test/settings.h on the mouse. The mouse sends them to this window,
which shows them in the settings.h box - nothing to set here.
"""
import glob, importlib.util, json, math, os, queue, random, re, shutil, socket, subprocess, sys, threading, time
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

HERE = os.environ.get("MM_SENSOR_DIR") or os.path.dirname(os.path.abspath(__file__))
SETTINGS_FILE = os.path.join(HERE, "sensor_test_settings.json")
SKETCH_DIR = os.path.join(HERE, "micromouse_sensor_test")

NAMES = ["front", "left", "right", "left45", "right45", "rear"]
LABELS = ["Front", "Left", "Right", "Left 45", "Right 45", "Rear"]
VALID = {0, 3, 6}                       # VL53L1X range status codes that are usable
STATUS_TEXT = {0: "ok", 1: "sigma fail", 2: "no target", 3: "ok (close)", 4: "out of bounds",
               5: "hw fail", 6: "ok", 7: "wrap fail", 255: "MISSING"}
MODE_MAX = {"S": 1300, "M": 3000, "L": 4000}

CELL, WALL = 180.0, 12.0
MM_PER_COUNT = math.pi * 36.0 / (7 * 4 * 100)        # only used by the Simulated source
BOT_W, BOT_L, AXLE_FRONT, NOSE = 90.16, 118.84, 69.6, 32.0     # from the CAD (same as the simulator)
TRACK, WHEEL_D = 82.0, 36.0

DEFAULTS = {
    "mount": [[0.0, 69.6, 0], [-45.0, 38.0, -90], [45.0, 38.0, 90],
              [-33.0, 60.0, -45], [33.0, 60.0, 45], [0.0, -49.2, 180]],
    "thr": [100, 120, 120, 200, 200, 100],          # replaced by the mouse's sensor_config.h when it connects
    "display_max": 300, "mode": "S", "budget": 20, "rate": 50,
    "ble_name": "Micromouse", "port": "", "baud": 115200,
    "avg_n": 20, "sim_noise": 2.0, "source": "Simulated",
}

C_BG, C_PANEL, C_FG, C_DIM = "#15171c", "#1e2128", "#e6e6e6", "#8a8f98"
C_WALLHIT, C_OPEN, C_BAD, C_WALL, C_BOT = "#4ade80", "#38bdf8", "#6b7280", "#ef4444", "#e5e7eb"


def threshold_for(st, i):
    return st["thr"][i]


# ======================================================================= maze patch (simulation)
class World:
    """3x3 cells of maze around the mouse. Walls use the simulator's numbering:
    walls_h (i, j) = horizontal wall on line y = j*CELL over column i;  walls_v (i, j) = vertical at x = i*CELL over row j."""
    def __init__(self):
        self.w = self.h = 3
        self.hw, self.vw = set(), set()
        self.x, self.y, self.th = 1.5 * CELL, 1.5 * CELL, 0.0          # mm, mm, degrees (0 = north, clockwise +)
        self.preset("deadend")

    def preset(self, name):
        hw = {(i, 0) for i in range(3)} | {(i, 3) for i in range(3)}
        vw = {(0, j) for j in range(3)} | {(3, j) for j in range(3)}
        if name in ("deadend", "corridor"):
            vw |= {(1, 1), (2, 1)}
        if name == "deadend":
            hw |= {(1, 2)}
        if name == "random":
            for i in range(3):
                for j in range(1, 3):
                    if random.random() < 0.4: hw.add((i, j))
            for i in range(1, 3):
                for j in range(3):
                    if random.random() < 0.4: vw.add((i, j))
        self.hw, self.vw = hw, vw

    def to_json(self):
        return json.dumps({"width": 3, "height": 3, "cell_mm": CELL, "start": [1, 1], "start_dir": "N", "goal": [[1, 1]],
                           "walls_h": sorted(map(list, self.hw)), "walls_v": sorted(map(list, self.vw))})

    def boxes(self):
        h = WALL / 2
        for (i, j) in self.hw: yield (i * CELL - h, j * CELL - h, (i + 1) * CELL + h, j * CELL + h)
        for (i, j) in self.vw: yield (i * CELL - h, j * CELL - h, i * CELL + h, (j + 1) * CELL + h)
        for i in range(4):
            for j in range(4): yield (i * CELL - h, j * CELL - h, i * CELL + h, j * CELL + h)      # posts

    def raycast(self, sx, sy, ang_deg, maxr=4000.0):
        a = math.radians(ang_deg); dx, dy = math.sin(a), math.cos(a)
        best = maxr
        for (x0, y0, x1, y1) in self.boxes():
            if x0 <= sx <= x1 and y0 <= sy <= y1: return 0.0
            tmin, tmax = 0.0, best
            ok = True
            for p, d, lo, hi in ((sx, dx, x0, x1), (sy, dy, y0, y1)):
                if abs(d) < 1e-9:
                    if p < lo or p > hi: ok = False; break
                else:
                    t1, t2 = (lo - p) / d, (hi - p) / d
                    if t1 > t2: t1, t2 = t2, t1
                    tmin, tmax = max(tmin, t1), min(tmax, t2)
                    if tmin > tmax: ok = False; break
            if ok and tmin < best: best = tmin
        return best

    def toggle_near(self, x, y, tol=25.0):
        """Toggle the wall segment nearest to (x, y) if it is close enough. Outer walls stay."""
        best, cand = tol, None
        for i in range(3):
            for j in range(1, 3):                                  # inner horizontal lines
                if i * CELL <= x <= (i + 1) * CELL and abs(y - j * CELL) < best: best, cand = abs(y - j * CELL), ("h", i, j)
        for i in range(1, 3):
            for j in range(3):
                if j * CELL <= y <= (j + 1) * CELL and abs(x - i * CELL) < best: best, cand = abs(x - i * CELL), ("v", i, j)
        if not cand: return False
        s = self.hw if cand[0] == "h" else self.vw
        k = (cand[1], cand[2])
        s.symmetric_difference_update({k})
        return True


def to_world(bx, by, x, y, th_deg):
    t = math.radians(th_deg)
    return x + bx * math.cos(t) + by * math.sin(t), y - bx * math.sin(t) + by * math.cos(t)


# ======================================================================= data sources
class Source(threading.Thread):
    def __init__(self, q):
        super().__init__(daemon=True); self.q = q; self.stop_ev = threading.Event()
    def status(self, s): self.q.put(("status", s))
    def stop(self): self.stop_ev.set()
    def send(self, cmd): pass
    def feed(self, buf):
        while "\n" in buf:
            line, buf = buf.split("\n", 1); line = line.strip()
            if not line: continue
            if line.startswith("{"):
                try: obj = json.loads(line)
                except ValueError: self.q.put(("log", line)); continue
                if "raw" in obj: self.q.put(("data", obj))
                elif "cfg" in obj: self.q.put(("cfg", obj["cfg"]))
                elif "msg" in obj: self.q.put(("log", "mouse: " + str(obj["msg"])))
                elif "sim" in obj: pass
                else: self.q.put(("log", line))
            else: self.q.put(("log", line))
        return buf


class SimSource(Source):
    """Pure-Python fake mouse: perfect VL53L1X sensors with a bit of noise."""
    def __init__(self, q, world, settings):
        super().__init__(q); self.world, self.st = world, settings
        self.rate, self.mode, self.budget = settings["rate"], settings["mode"], settings["budget"]
        self.cmds = queue.Queue()
        self.duty = [0, 0, 0]; self.spd = [0.0, 0.0]; self.enc = [0.0, 0.0]; self.motor_t = 0.0
        self.turn = None                                   # [deg, duty, startL, startR, target, state, t_stop]
    def send(self, cmd): self.cmds.put(cmd)
    def run(self):
        self.status("Simulated mouse running"); t0 = time.time(); last = time.time()
        self.q.put(("log", "mouse: simulated sensor test ready: 6 of 6 sensors"))
        self.q.put(("cfg", {"thr": list(DEFAULTS["thr"]), "mount": DEFAULTS["mount"], "info": {
            "DEVICE_NAME": "(simulated)", "SENSOR_OFFSET_MM": "0 0 0 0 0 0", "SENSOR_SCALE": "1.00 1.00 1.00 1.00 1.00 1.00",
            "WALL_THRESHOLD_MM": " ".join(str(v) for v in DEFAULTS["thr"]), "DIST_MODE": self.mode, "TIMING_BUDGET_MS": self.budget,
            "SEND_EVERY_MS": self.rate, "WHEEL_DIA_MM": 36.0, "GEAR_RATIO": 100, "ENCODER_PPR": 7, "mm per count": MM_PER_COUNT,
            "TRACK_MM": 82.0, "MOTOR_REVERSED L/R": "no / yes", "ENCODER_REVERSED L/R": "no / yes", "MOTOR_TEST_MAX_MS": 5000}}))
        while not self.stop_ev.is_set():
            while not self.cmds.empty():
                c = self.cmds.get().split()
                if not c: continue
                if c[0] == "rate" and len(c) > 1: self.rate = max(20, min(1000, int(float(c[1])))); m = f"send rate {self.rate} ms"
                elif c[0] == "mode" and len(c) > 1:
                    self.mode = c[1][0].upper() if c[1][0].upper() in "SML" else "S"
                    if self.mode != "S": self.budget = max(self.budget, 33)
                    m = f"distance mode {self.mode}, budget {self.budget} ms"
                elif c[0] == "budget" and len(c) > 1: self.budget = max(20 if self.mode == "S" else 33, min(500, int(float(c[1])))); m = f"timing budget {self.budget} ms"
                elif c[0] == "info": m = f"6 of 6 sensors, mode {self.mode}, budget {self.budget} ms, rate {self.rate} ms"
                elif c[0] == "motor" and len(c) > 2:
                    self.duty[0], self.duty[1] = [max(-100, min(100, int(float(v)))) for v in c[1:3]]; self.motor_t = time.time()
                    m = f"motors L {self.duty[0]}% R {self.duty[1]}% (stops in 5000 ms)"
                elif c[0] == "fan" and len(c) > 1: self.duty[2] = max(0, min(100, int(float(c[1])))); self.motor_t = time.time(); m = f"fan {self.duty[2]}%"
                elif c[0] == "turn" and len(c) > 1:
                    deg = max(-720, min(720, int(float(c[1])))); duty = max(10, min(100, abs(int(float(c[2]))) if len(c) > 2 else 30))
                    target = round(math.pi * 82.0 * abs(deg) / 360.0 / MM_PER_COUNT); sg = 1 if deg > 0 else -1
                    self.turn = [deg, duty, self.enc[0], self.enc[1], target, 1, 0.0]
                    self.duty[0], self.duty[1] = sg * duty, -sg * duty; self.motor_t = time.time()
                    m = f"turning {abs(deg)} deg {'right' if deg > 0 else 'left'} at {duty}%: target {target} counts per wheel"
                elif c[0] == "stop": self.duty = [0, 0, 0]; self.turn = None; m = "motors and fan stopped"
                elif c[0] == "zero": self.enc = [0.0, 0.0]; m = "encoder counts zeroed"
                else: m = "unknown command: " + " ".join(c)
                self.q.put(("log", "mouse: " + m))
            now = time.time(); dt = now - last; last = now
            if any(self.duty) and now - self.motor_t > 5.0:
                self.duty = [0, 0, 0]; self.q.put(("log", "mouse: motor test stopped"))
            if self.turn:                                       # same turn logic as the sketch
                deg, duty, sl, sr, target, state, tstop = self.turn; sg = 1 if deg > 0 else -1
                done = (abs(self.enc[0] - sl) + abs(self.enc[1] - sr)) / 2
                if state == 1 and done >= target: self.duty[0] = self.duty[1] = 0; self.turn[5] = 2; self.turn[6] = now
                elif state == 1 and done > target * 0.75: slow = max(12, duty // 2); self.duty[0], self.duty[1] = sg * slow, -sg * slow
                elif state == 2 and now - tstop > 0.4:
                    dl, dr = int(self.enc[0] - sl), int(self.enc[1] - sr)
                    ang = (abs(dl) + abs(dr)) / 2 * MM_PER_COUNT * 360 / (math.pi * 82.0)
                    self.q.put(("log", f"mouse: turn {deg} deg done: L {dl:+d} R {dr:+d} counts (target {target}) = {ang:.1f} deg by the encoders, overshoot {ang - abs(deg):.1f} deg"))
                    self.turn = None
            for k in (0, 1):                                    # N20 + 36 mm wheel: ~480 mm/s at 100 %, ~0.1 s lag
                self.spd[k] += (self.duty[k] / 100.0 * 480.0 - self.spd[k]) * min(1.0, dt / 0.1)
                self.enc[k] += self.spd[k] * dt / MM_PER_COUNT
            w = self.world; raw, st = [], []
            noise = float(self.st.get("sim_noise", 2.0)) * (20.0 / max(self.budget, 20)) ** 0.5
            for i in range(6):
                mx, my, ma = self.st["mount"][i]
                sx, sy = to_world(mx, my, w.x, w.y, w.th)
                d = w.raycast(sx, sy, w.th + ma, MODE_MAX[self.mode] + 100)
                if d > MODE_MAX[self.mode]: raw.append(MODE_MAX[self.mode] + random.randint(150, 400)); st.append(2)
                else: raw.append(max(0, int(round(d + random.gauss(0, noise + d * 0.004))))); st.append(3 if d < 30 else 0)
            self.q.put(("data", {"t": int((time.time() - t0) * 1000), "raw": raw, "mm": list(raw), "st": st,
                                 "wall": "".join("1" if st[i] in VALID and raw[i] < DEFAULTS["thr"][i] else "0" for i in range(6)), "vbat": round(7.8 + random.gauss(0, 0.01), 2),
                                 "btn": "00000000", "mode": self.mode,
                                 "encL": int(self.enc[0]), "encR": int(self.enc[1]), "spdL": round(self.spd[0] + random.gauss(0, 2) * bool(self.duty[0]), 1),
                                 "spdR": round(self.spd[1] + random.gauss(0, 2) * bool(self.duty[1]), 1), "duty": list(self.duty), "budget": self.budget, "rate": self.rate}))
            time.sleep(self.rate / 1000.0)
        self.status("Simulation stopped")


def find_build_sim():
    env = os.environ.get("MM_FW_DIR")
    if env and os.path.exists(os.path.join(env, "build_sim.py")): return env
    up = os.path.dirname(HERE)
    for c in [os.path.join(up, "MM Python", "maze_simulator", "mazesim", "firmware_sim"),
              os.path.join(up, "maze_simulator", "mazesim", "firmware_sim"), os.path.join(up, "mazesim", "firmware_sim"),
              os.path.join(HERE, "firmware_sim")] + [g for n in (1, 2, 3) for g in glob.glob(os.path.join(up, *["*"] * n, "firmware_sim"))]:
        if os.path.exists(os.path.join(c, "build_sim.py")): return c
    return None


class FirmwareSimSource(Source):
    """Compiles micromouse_sensor_test.ino with the Micromouse fake ESP32 and runs it. Its Serial output is the data."""
    VIEW_PORT, CMD_PORT = 4320, 4321
    def __init__(self, q, world):
        super().__init__(q); self.world = world; self.proc = None
        self.sock = None; self.lock = threading.Lock()
    def udp(self, s):
        sk = self.sock
        if sk:
            try: sk.sendto((s + "\n").encode(), ("127.0.0.1", self.CMD_PORT))
            except OSError: pass
    def send(self, cmd): self.udp("serial " + cmd)
    def send_pose(self): self.udp(f"pose {self.world.x:.1f} {self.world.y:.1f} {self.world.th:.2f}")
    def send_maze(self): self.udp("maze " + self.world.to_json())
    def stop(self):
        super().stop()
        if self.proc and self.proc.poll() is None:
            try: self.proc.kill()
            except OSError: pass
        sock, self.sock = self.sock, None              # free the UDP port right away so a reconnect works
        if sock:
            try: sock.close()
            except OSError: pass
    def run(self):
        fs = find_build_sim()
        if not fs: self.status("Firmware sim: can't find maze_simulator\\mazesim\\firmware_sim\\build_sim.py next to this folder"); return
        spec = importlib.util.spec_from_file_location("build_sim", os.path.join(fs, "build_sim.py"))
        bs = importlib.util.module_from_spec(spec); spec.loader.exec_module(bs)
        self.status("Firmware sim: compiling micromouse_sensor_test.ino ...")
        ok, res = bs.build(SKETCH_DIR, log=lambda s: self.q.put(("log", s)))
        if not ok:
            self.status("Firmware sim: build failed (see log)"); self.q.put(("log", res)); return
        maze_path = os.path.join(HERE, "_sensor_test_maze.json")
        with open(maze_path, "w") as f: f.write(self.world.to_json())
        for attempt in range(20):                        # a previous run may still be letting go of the port
            try:
                sk = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                sk.bind(("127.0.0.1", self.VIEW_PORT)); sk.settimeout(0.2); self.sock = sk; break
            except OSError as e:
                sk.close(); err = e
                if self.stop_ev.is_set(): return
                time.sleep(0.15)
        else:
            self.status(f"Firmware sim: UDP port {self.VIEW_PORT} busy ({err}) - is another sensor window open?"); return
        flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
        try:
            self.proc = subprocess.Popen([res, "--maze", maze_path, "--viewer-port", str(self.VIEW_PORT), "--cmd-port", str(self.CMD_PORT),
                                          "--speed", "1", "--vbat", "7.8"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                         stdin=subprocess.DEVNULL, text=True, bufsize=1, creationflags=flags)
        except OSError as e:
            blocked = getattr(e, "winerror", None) in (4551, 1260) or "Application Control" in str(e)
            self.status("Windows Smart App Control blocked the simulator program (it isn't digitally signed). Fix: Windows Security > "
                        "App & browser control > Smart App Control settings > Off. The real mouse still works." if blocked
                        else f"Firmware sim: couldn't start it: {e}")
            return
        threading.Thread(target=self._drain_udp, daemon=True).start()
        self.status("Firmware sim: running micromouse_sensor_test.ino (real sketch, simulated hardware)")
        time.sleep(0.3); self.send_maze(); self.send_pose()
        buf = ""
        for line in self.proc.stdout:
            if self.stop_ev.is_set(): break
            buf = self.feed(buf + line)
        if not self.stop_ev.is_set(): self.status("Firmware sim stopped")
        if self.sock:
            try: self.sock.close()
            except OSError: pass
            self.sock = None
    def _drain_udp(self):
        last_ping = 0
        while not self.stop_ev.is_set() and self.sock:
            if time.time() - last_ping > 1.0: self.udp("ping"); last_ping = time.time()
            try: self.sock.recvfrom(65536)
            except (socket.timeout, OSError, AttributeError): pass


NUS_RX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"   # PC -> ESP32
NUS_TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"   # ESP32 -> PC (notify)


class BLESource(Source):
    def __init__(self, q, name):
        super().__init__(q); self.name = name; self.cmds = queue.Queue()
    def send(self, cmd): self.cmds.put(cmd)
    def run(self):
        try:
            import asyncio
            from bleak import BleakScanner, BleakClient
        except ImportError:
            self.status("Bluetooth needs bleak:  open a terminal and run  pip install bleak"); return
        async def main():
            buf = [""]
            def on_data(_, data): buf[0] = self.feed(buf[0] + bytes(data).decode(errors="ignore"))
            while not self.stop_ev.is_set():
                self.status(f"BLE: looking for '{self.name}' ... (mouse on, sketch running, PC Bluetooth on)")
                try:
                    dev = await BleakScanner.find_device_by_filter(
                        lambda d, ad: (d.name or ad.local_name or "") == self.name, timeout=5.0)
                except Exception as e:
                    self.status(f"BLE scan failed (is Bluetooth on?): {e}"); await asyncio.sleep(2); continue
                if not dev: continue
                try:
                    async with BleakClient(dev) as client:
                        await client.start_notify(NUS_TX, on_data)
                        self.status(f"BLE connected to {self.name}")
                        while client.is_connected and not self.stop_ev.is_set():
                            while not self.cmds.empty():
                                await client.write_gatt_char(NUS_RX, (self.cmds.get() + "\n").encode(), response=True)
                            await asyncio.sleep(0.05)
                except Exception as e:
                    self.status(f"BLE: {e}"); await asyncio.sleep(1)
            self.status("BLE disconnected")
        asyncio.run(main())


class SerialSource(Source):
    def __init__(self, q, port, baud):
        super().__init__(q); self.port, self.baud = port, baud; self.ser = None
    def send(self, cmd):
        if self.ser:
            try: self.ser.write((cmd + "\n").encode())
            except Exception as e: self.status(f"Serial write failed: {e}")
    def run(self):
        try: import serial
        except ImportError: self.status("USB Serial needs pyserial:  pip install pyserial"); return
        try: self.ser = serial.Serial(self.port, self.baud, timeout=0.1)
        except Exception as e: self.status(f"Serial: {e}"); return
        self.status(f"Serial {self.port} @ {self.baud}")
        buf = ""
        while not self.stop_ev.is_set():
            try: data = self.ser.read(self.ser.in_waiting or 1)
            except Exception as e: self.status(f"Serial: {e}"); break
            if data: buf = self.feed(buf + data.decode(errors="ignore"))
        try: self.ser.close()
        except Exception: pass
        self.ser = None


# ======================================================================= the window
class App:
    def __init__(self, root):
        self.root = root
        root.title("Micromouse - Sensor Test"); root.geometry("1560x900"); root.configure(bg=C_BG)
        self.st = json.loads(json.dumps(DEFAULTS))
        if os.path.exists(SETTINGS_FILE):              # only remembers source / BLE name / COM port
            try:
                saved = json.load(open(SETTINGS_FILE))
                self.st.update({k: saved[k] for k in ("source", "ble_name", "port") if k in saved})
            except (OSError, ValueError): pass
        self.q = queue.Queue(); self.src = None; self.world = World()
        self.last = None; self.hist = [[] for _ in range(6)]; self.times = []
        self.last_pose_sent = 0; self.pose_dirty = False; self.t_start = time.time()
        self.build_style(); self.build_ui()
        if self.is_sim(): self.connect()
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.tick()

    # ---------------------------------------------------------------- UI
    def build_style(self):
        s = ttk.Style(); s.theme_use("clam")
        s.configure(".", background=C_BG, foreground=C_FG, fieldbackground=C_PANEL, bordercolor="#333")
        s.configure("TNotebook", background=C_BG); s.configure("TNotebook.Tab", background=C_PANEL, padding=(14, 6))
        s.map("TNotebook.Tab", background=[("selected", "#2b2f38")])
        s.configure("TButton", background="#2b2f38", padding=(10, 4)); s.map("TButton", background=[("active", "#3a3f4b")])
        s.configure("Small.TButton", padding=(6, 2))
        s.configure("Stop.TButton", padding=(14, 2), background="#7f1d1d", foreground="#ffffff", font=("Segoe UI", 10, "bold"))
        s.map("Stop.TButton", background=[("active", "#b91c1c")])
        s.configure("TLabelframe", background=C_BG); s.configure("TLabelframe.Label", background=C_BG, foreground=C_DIM)
        s.configure("TCheckbutton", background=C_BG); s.configure("TCombobox", arrowcolor=C_FG, foreground=C_FG, background="#2b2f38")
        s.map("TCombobox", fieldbackground=[("readonly", C_PANEL)], foreground=[("readonly", C_FG)],
              selectbackground=[("readonly", C_PANEL)], selectforeground=[("readonly", C_FG)])
        s.configure("TEntry", foreground=C_FG, insertcolor=C_FG); s.configure("TSpinbox", foreground=C_FG, arrowcolor=C_FG)
        self.root.option_add("*TCombobox*Listbox.background", C_PANEL); self.root.option_add("*TCombobox*Listbox.foreground", C_FG)

    def build_ui(self):
        top = ttk.Frame(self.root, padding=(10, 8)); top.pack(fill="x")
        ttk.Label(top, text="Source").pack(side="left")
        self.v_src = tk.StringVar(value=self.st.get("source", "Simulated"))
        cb = ttk.Combobox(top, textvariable=self.v_src, state="readonly", width=16,
                          values=["Simulated", "Firmware sim", "Bluetooth (BLE)", "USB Serial"])
        cb.pack(side="left", padx=6); cb.bind("<<ComboboxSelected>>", lambda e: self.source_changed())
        self.f_ble = ttk.Frame(top); ttk.Label(self.f_ble, text="BLE name").pack(side="left")
        self.v_ble = tk.StringVar(value=self.st["ble_name"]); ttk.Entry(self.f_ble, textvariable=self.v_ble, width=14).pack(side="left", padx=4)
        self.f_ser = ttk.Frame(top); ttk.Label(self.f_ser, text="Port").pack(side="left")
        self.v_port = tk.StringVar(value=self.st["port"])
        self.cb_port = ttk.Combobox(self.f_ser, textvariable=self.v_port, width=10); self.cb_port.pack(side="left", padx=4)
        ttk.Button(self.f_ser, text="↻", width=3, command=self.refresh_ports).pack(side="left")
        self.btn_conn = ttk.Button(top, text="Connect", command=self.toggle_connect); self.btn_conn.pack(side="left", padx=10)
        self.l_status = ttk.Label(top, text="Not connected", foreground=C_DIM); self.l_status.pack(side="left", padx=6)

        live = ttk.Frame(self.root); live.pack(fill="both", expand=True, padx=8, pady=(0, 8))
        self.build_live(live)
        self.source_changed(start=False)

    def build_live(self, f):
        side = tk.Frame(f, bg=C_PANEL, width=400); side.pack(side="right", fill="y", padx=(0, 4), pady=4); side.pack_propagate(False)
        right = tk.Frame(f, bg=C_PANEL, width=560); right.pack(side="right", fill="y", padx=(0, 6), pady=4); right.pack_propagate(False)
        left = ttk.Frame(f); left.pack(side="left", fill="both", expand=True)
        self.cv = tk.Canvas(left, bg="#0d0f13", highlightthickness=0); self.cv.pack(side="top", fill="both", expand=True, padx=(4, 4), pady=4)

        # ---- distance sensors
        tk.Label(right, text="Distance sensors (mm)", bg=C_PANEL, fg=C_FG, font=("Segoe UI", 11, "bold")).pack(anchor="w", padx=12, pady=(10, 0))
        hdr = ["Sensor", "Raw", "mm", "Avg", "±", "Status", "Wall"]
        g = tk.Frame(right, bg=C_PANEL); g.pack(fill="x", padx=10, pady=(4, 4))
        for c, h in enumerate(hdr):
            tk.Label(g, text=h, bg=C_PANEL, fg=C_DIM, font=("Segoe UI", 9)).grid(row=0, column=c, sticky="w", padx=4)
        self.rows = []
        for i in range(6):
            r = i * 2 + 1
            cells = [tk.Label(g, text=LABELS[i], bg=C_PANEL, fg=C_FG, font=("Segoe UI", 11, "bold"), width=8, anchor="w")]
            cells += [tk.Label(g, text="-", bg=C_PANEL, fg=C_DIM, font=("Consolas", 10), width=5, anchor="e"),
                      tk.Label(g, text="-", bg=C_PANEL, fg=C_FG, font=("Consolas", 16, "bold"), width=5, anchor="e"),
                      tk.Label(g, text="-", bg=C_PANEL, fg=C_DIM, font=("Consolas", 10), width=5, anchor="e"),
                      tk.Label(g, text="-", bg=C_PANEL, fg=C_DIM, font=("Consolas", 10), width=4, anchor="e"),
                      tk.Label(g, text="-", bg=C_PANEL, fg=C_DIM, font=("Segoe UI", 9), width=10, anchor="w"),
                      tk.Label(g, text="-", bg=C_PANEL, fg=C_DIM, font=("Segoe UI", 10, "bold"), width=5)]
            for c, w in enumerate(cells): w.grid(row=r, column=c, sticky="w", padx=4, pady=(4, 0))
            bar = tk.Canvas(g, height=6, bg="#2a2d35", highlightthickness=0, width=500)
            bar.grid(row=r + 1, column=0, columnspan=7, sticky="we", padx=4, pady=(0, 1))
            self.rows.append((cells, bar))

        # ---- motors
        tk.Label(right, text="Motors (wheel speed mm/s from the encoders)", bg=C_PANEL, fg=C_FG,
                 font=("Segoe UI", 11, "bold")).pack(anchor="w", padx=12, pady=(12, 0))
        self.mcv = tk.Canvas(right, height=118, bg=C_PANEL, highlightthickness=0); self.mcv.pack(fill="x", padx=10, pady=(4, 0))
        mc = tk.Frame(right, bg=C_PANEL); mc.pack(fill="x", padx=12, pady=(4, 0))
        tk.Label(mc, text="Duty %", bg=C_PANEL, fg=C_DIM).pack(side="left")
        self.v_duty = tk.StringVar(value="30"); ttk.Spinbox(mc, from_=5, to=100, increment=5, textvariable=self.v_duty, width=4).pack(side="left", padx=(4, 8))
        for txt, l, r in (("Forward", 1, 1), ("Back", -1, -1), ("Spin left", -1, 1), ("Spin right", 1, -1)):
            ttk.Button(mc, text=txt, width=len(txt) + 1, style="Small.TButton", command=lambda l=l, r=r: self.motor_cmd(l, r)).pack(side="left", padx=2)
        mc3 = tk.Frame(right, bg=C_PANEL); mc3.pack(fill="x", padx=12, pady=(4, 0))
        tk.Label(mc3, text="Turn test", bg=C_PANEL, fg=C_DIM).pack(side="left", padx=(0, 6))
        for txt, deg in (("↺ 90° left", -90), ("90° right ↻", 90), ("↻ 180°", 180), ("↻ 360°", 360)):
            ttk.Button(mc3, text=txt, width=len(txt) + 1, style="Small.TButton", command=lambda d=deg: self.turn_cmd(d)).pack(side="left", padx=2)
        self.l_turn = tk.Label(mc3, text="", bg=C_PANEL, fg=C_GREEN if "C_GREEN" in globals() else "#22c55e", font=("Segoe UI", 10, "bold"))
        self.l_turn.pack(side="left", padx=(10, 0))
        mc2 = tk.Frame(right, bg=C_PANEL); mc2.pack(fill="x", padx=12, pady=(4, 0))
        ttk.Button(mc2, text="STOP", width=6, style="Stop.TButton", command=lambda: self.cmd("stop")).pack(side="left", padx=(0, 12))
        tk.Label(mc2, text="Fan %", bg=C_PANEL, fg=C_DIM).pack(side="left")
        self.v_fan = tk.StringVar(value="50"); ttk.Spinbox(mc2, from_=0, to=100, increment=10, textvariable=self.v_fan, width=4).pack(side="left", padx=(4, 8))
        ttk.Button(mc2, text="Fan on", width=7, style="Small.TButton", command=lambda: self.cmd("fan " + self.v_fan.get())).pack(side="left", padx=2)
        ttk.Button(mc2, text="Fan off", width=7, style="Small.TButton", command=lambda: self.cmd("fan 0")).pack(side="left", padx=2)
        ttk.Button(mc2, text="Zero encoders", width=13, style="Small.TButton", command=lambda: self.cmd("zero")).pack(side="left", padx=(8, 2))
        tk.Label(right, text="Tests stop by themselves after MOTOR_TEST_MAX_MS, on STOP, on S2, or if the PC disconnects. Lift the wheels first! Turn test: put it on the floor; it spins by encoder counts using TRACK_MM, then shows the angle the encoders measured - compare with the real angle (short → make TRACK_MM bigger, long → smaller). Uses Duty %.",
                 bg=C_PANEL, fg=C_DIM, font=("Segoe UI", 8), wraplength=520, justify="left").pack(anchor="w", padx=12, pady=(2, 0))

        # ---- battery / rate / buttons
        info = tk.Frame(right, bg=C_PANEL); info.pack(fill="x", padx=12, pady=(12, 2))
        self.l_batt = tk.Label(info, text="Battery  -", bg=C_PANEL, fg=C_FG, font=("Segoe UI", 12)); self.l_batt.pack(anchor="w")
        self.l_rate = tk.Label(info, text="Updates  -", bg=C_PANEL, fg=C_DIM, font=("Segoe UI", 10)); self.l_rate.pack(anchor="w", pady=(2, 0))
        bf = tk.Frame(right, bg=C_PANEL); bf.pack(fill="x", padx=12, pady=(6, 4))
        tk.Label(bf, text="Buttons", bg=C_PANEL, fg=C_DIM).pack(side="left")
        self.btn_lbls = []
        for k in range(8):
            l = tk.Label(bf, text=f"S{k + 1}", bg="#2a2d35", fg=C_DIM, width=3, font=("Segoe UI", 9)); l.pack(side="left", padx=2)
            self.btn_lbls.append(l)

        # ---- settings.h + log + command box (side column)
        tk.Label(side, text="settings.h  (what the mouse is running)", bg=C_PANEL, fg=C_FG, font=("Segoe UI", 11, "bold")).pack(anchor="w", padx=12, pady=(10, 2))
        self.cfg_txt = tk.Text(side, height=17, bg="#111318", fg="#c8c8c8", font=("Consolas", 9), relief="flat", wrap="word")
        self.cfg_txt.pack(fill="x", padx=10); self.cfg_txt.insert("end", "waiting for the mouse...\n"); self.cfg_txt.configure(state="disabled")
        self.cfg_shown = None
        tk.Label(side, text="Log", bg=C_PANEL, fg=C_DIM).pack(anchor="w", padx=12, pady=(10, 0))
        cf = tk.Frame(side, bg=C_PANEL); cf.pack(side="bottom", fill="x", padx=10, pady=(4, 10))
        self.v_cmd = tk.StringVar()
        e = ttk.Entry(cf, textvariable=self.v_cmd); e.pack(side="left", fill="x", expand=True)
        e.bind("<Return>", lambda ev: self.send_typed())
        ttk.Button(cf, text="Send", command=self.send_typed).pack(side="left", padx=(4, 0))
        tk.Label(side, text="Commands: motor L R · fan N · stop · zero · cal 100 · info · rate/mode/budget",
                 bg=C_PANEL, fg=C_DIM, font=("Segoe UI", 8), wraplength=370, justify="left").pack(side="bottom", anchor="w", padx=12)
        self.log = tk.Text(side, height=10, bg="#111318", fg="#c8c8c8", insertbackground=C_FG, font=("Consolas", 9), relief="flat")
        self.log.pack(fill="both", expand=True, padx=10, pady=(2, 4))

    def cmd(self, c):
        if not self.src: self.status("Connect first"); return
        self.src.send(c); self.logline("> " + c)

    def motor_cmd(self, l, r):
        try: d = max(0, min(100, int(float(self.v_duty.get()))))
        except ValueError: d = 30
        self.cmd(f"motor {l * d} {r * d}")

    def turn_cmd(self, deg):
        try: d = max(10, min(100, int(float(self.v_duty.get()))))
        except ValueError: d = 30
        self.l_turn.configure(text="turning…"); self.cmd(f"turn {deg} {d}")

    def send_typed(self):
        c = self.v_cmd.get().strip()
        if c: self.cmd(c); self.v_cmd.set("")

    def save(self):
        self.st.update(ble_name=self.v_ble.get(), port=self.v_port.get(), source=self.v_src.get())
        try:
            with open(SETTINGS_FILE, "w") as fh: json.dump({k: self.st[k] for k in ("source", "ble_name", "port")}, fh, indent=1)
        except OSError: pass

    # ---------------------------------------------------------------- connection
    def refresh_ports(self):
        try:
            from serial.tools import list_ports
            ports = [p.device for p in list_ports.comports()]
        except ImportError:
            ports = []; self.logline("USB Serial needs pyserial:  pip install pyserial")
        self.cb_port["values"] = ports
        if ports and not self.v_port.get(): self.v_port.set(ports[0])

    def source_changed(self, start=True):
        s = self.v_src.get()
        self.f_ble.pack_forget(); self.f_ser.pack_forget()
        if s == "Bluetooth (BLE)": self.f_ble.pack(side="left", padx=6, before=self.btn_conn)
        if s == "USB Serial": self.f_ser.pack(side="left", padx=6, before=self.btn_conn); self.refresh_ports()
        if self.src: self.disconnect()
        if start and self.is_sim(): self.connect()

    def is_sim(self): return self.v_src.get() in ("Simulated", "Firmware sim")

    def toggle_connect(self):
        if self.src: self.disconnect()
        else: self.connect()

    def connect(self):
        self.save(); s = self.v_src.get()
        self.last = None; self.hist = [[] for _ in range(6)]; self.times = []
        if s == "Simulated": self.src = SimSource(self.q, self.world, self.st)
        elif s == "Firmware sim": self.src = FirmwareSimSource(self.q, self.world)
        elif s == "Bluetooth (BLE)": self.src = BLESource(self.q, self.v_ble.get().strip())
        else:
            if not self.v_port.get(): self.status("Pick a COM port first"); return
            self.src = SerialSource(self.q, self.v_port.get(), 115200)
        self.src.start(); self.btn_conn.configure(text="Disconnect")

    def disconnect(self):
        if self.src: self.src.stop(); self.src = None
        self.btn_conn.configure(text="Connect"); self.status("Not connected")

    # ---------------------------------------------------------------- sim pose (hidden dead-end cell, gentle wobble)
    def wobble(self):
        t = time.time() - self.t_start
        self.world.x = 1.5 * CELL + 6 * math.sin(0.7 * t)
        self.world.y = 1.5 * CELL - 25 + 10 * math.sin(0.45 * t)
        self.world.th = 5 * math.sin(0.6 * t)
        self.pose_dirty = True

    # ---------------------------------------------------------------- loop
    def avg_n(self): return 20                     # readings used for Avg and ±

    def status(self, s): self.l_status.configure(text=s)
    def logline(self, s):
        self.log.insert("end", s + "\n"); self.log.see("end")
        if int(self.log.index("end").split(".")[0]) > 400: self.log.delete("1.0", "100.0")

    def is_wall(self, i, mm):
        w = self.last.get("wall") if self.last else None
        if isinstance(w, str) and len(w) == 6: return w[i] == "1"     # the mouse decides (sensor_config.h)
        return mm < threshold_for(self.st, i)

    def corrected(self, i):
        if not self.last: return None
        st = self.last["st"][i]
        if st not in VALID: return None
        return self.last["mm"][i] if "mm" in self.last else self.last["raw"][i]

    def tick(self):
        try:
            for _ in range(400):
                kind, val = self.q.get_nowait()
                if kind == "data":
                    self.last = val; now = time.time(); self.times.append(now)
                    mmv = val.get("mm", val["raw"])
                    for i in range(6):
                        if val["st"][i] in VALID:
                            self.hist[i].append(mmv[i]); del self.hist[i][:-200]
                elif kind == "cfg":
                    if len(val.get("thr", [])) == 6: self.st["thr"] = val["thr"]
                    if len(val.get("mount", [])) == 6: self.st["mount"] = val["mount"]
                    if isinstance(val.get("info"), dict): self.show_cfg(val["info"])
                elif kind == "status": self.status(val)
                elif kind == "log":
                    self.logline(val)
                    mt = re.search(r"turn (-?\d+) deg done: .*= ([\d.]+) deg by the encoders, overshoot (-?[\d.]+)", val)
                    if mt and hasattr(self, "l_turn"):
                        self.l_turn.configure(text=f"{abs(int(mt.group(1)))}° → {mt.group(2)}°  ({float(mt.group(3)):+.1f}°)")
        except queue.Empty:
            pass
        if self.is_sim() and self.src: self.wobble()
        if self.pose_dirty and time.time() - self.last_pose_sent > 0.05:
            self.pose_dirty = False; self.last_pose_sent = time.time()
            if isinstance(self.src, FirmwareSimSource): self.src.send_pose()
        self.update_panel(); self.draw()
        self.root.after(40, self.tick)

    def show_cfg(self, info):
        if info == self.cfg_shown: return
        self.cfg_shown = info
        w = max(len(k) for k in info) if info else 0
        t = self.cfg_txt; t.configure(state="normal"); t.delete("1.0", "end")
        for k, v in info.items():
            if isinstance(v, float): v = f"{v:g}"
            t.insert("end", f"{k:<{w}}  {v}\n")
        t.configure(state="disabled")

    def draw_motors(self, d):
        c = self.mcv; c.delete("all"); W = max(c.winfo_width(), 400)
        x0, x1 = 70, W - 190; mid = (x0 + x1) / 2; half = (x1 - x0) / 2
        rows = [("Left", d.get("spdL") if d else None, d.get("encL") if d else None, (d.get("duty") or [None] * 3)[0] if d else None),
                ("Right", d.get("spdR") if d else None, d.get("encR") if d else None, (d.get("duty") or [None] * 3)[1] if d else None)]
        vmax = 500.0
        for k, (name, spd, enc, duty) in enumerate(rows):
            y = 6 + k * 38
            c.create_text(4, y + 11, text=name, anchor="w", fill=C_FG, font=("Segoe UI", 11, "bold"))
            c.create_rectangle(x0, y, x1, y + 22, outline="#3a3f4b")
            c.create_line(mid, y - 2, mid, y + 24, fill="#6b7280")
            if spd is not None:
                L = max(-1.0, min(1.0, spd / vmax)) * half
                c.create_rectangle(mid, y + 3, mid + L, y + 19, fill=C_OPEN if spd >= 0 else "#f59e0b", width=0)
                c.create_text(x1 + 8, y + 11, anchor="w", fill=C_FG, font=("Consolas", 13, "bold"), text=f"{spd:6.0f}")
                c.create_text(x1 + 84, y + 5, anchor="w", fill=C_DIM, font=("Consolas", 9), text=f"duty {duty if duty is not None else '-':>4}%")
                c.create_text(x1 + 84, y + 18, anchor="w", fill=C_DIM, font=("Consolas", 9), text=f"enc {enc if enc is not None else '-'}")
            else:
                c.create_text(x1 + 8, y + 11, anchor="w", fill=C_DIM, font=("Consolas", 11), text="no encoder data")
        y = 6 + 2 * 38
        fan = (d.get("duty") or [0, 0, None])[2] if d else None
        c.create_text(4, y + 9, text="Fan", anchor="w", fill=C_FG, font=("Segoe UI", 11, "bold"))
        c.create_rectangle(x0, y + 2, x1, y + 16, outline="#3a3f4b")
        if fan is not None:
            c.create_rectangle(x0, y + 4, x0 + (x1 - x0) * fan / 100.0, y + 14, fill="#c084fc", width=0)
            c.create_text(x1 + 8, y + 9, anchor="w", fill=C_FG, font=("Consolas", 11), text=f"{fan:3d} %")
        c.create_text(mid, y + 28, text=f"-{vmax:.0f}   ←   0   →   +{vmax:.0f} mm/s", fill="#4b5160", font=("Segoe UI", 8))

    def update_panel(self):
        self.times = [t for t in self.times if time.time() - t < 2.0]
        hz = len(self.times) / 2.0
        d = self.last
        for i, (cells, bar) in enumerate(self.rows):
            bar.delete("all"); w = int(bar.winfo_width() or 420)
            if not d:
                for c in cells[1:]: c.configure(text="-", fg=C_DIM)
                continue
            st, raw = d["st"][i], d["raw"][i]; mm = self.corrected(i)
            cells[1].configure(text=str(raw) if st != 255 else "-")
            h = self.hist[i][-self.avg_n():] if self.hist[i] else []
            if h:
                avg = sum(h) / len(h); sd = (sum((x - avg) ** 2 for x in h) / len(h)) ** 0.5
                cells[3].configure(text=f"{avg:.0f}"); cells[4].configure(text=f"{sd:.1f}")
            cells[5].configure(text=STATUS_TEXT.get(st, f"status {st}"), fg=C_DIM if st in VALID else "#f59e0b" if st != 255 else C_WALL)
            if mm is None:
                cells[2].configure(text="---", fg=C_BAD); cells[6].configure(text="no", fg=C_DIM); continue
            wall = self.is_wall(i, mm)
            cells[2].configure(text=f"{mm:.0f}", fg=C_WALLHIT if wall else C_OPEN)
            cells[6].configure(text="WALL" if wall else "open", fg=C_WALLHIT if wall else C_DIM)
            frac = max(0.0, min(1.0, mm / max(self.st["display_max"], 1)))
            bar.create_rectangle(0, 0, w * frac, 6, fill=C_WALLHIT if wall else C_OPEN, width=0)
            tx = w * min(1.0, threshold_for(self.st, i) / max(self.st["display_max"], 1))
            bar.create_line(tx, 0, tx, 6, fill="#ffffff")
        self.draw_motors(d)
        if d:
            v = d.get("vbat", 0)
            col = C_WALL if 3 < v < 6.6 else "#f59e0b" if 3 < v < 7.0 else C_FG
            self.l_batt.configure(text=f"Battery  {v:.2f} V" if v > 3 else "Battery  - (USB power only?)", fg=col)
            self.l_rate.configure(text=f"Updates  {hz:.0f} /s     mode {d.get('mode', '?')}   budget {d.get('budget', '?')} ms   send every {d.get('rate', '?')} ms")
            for k, l in enumerate(self.btn_lbls):
                on = d.get("btn", "0" * 8)[k:k + 1] == "1"
                l.configure(bg="#f59e0b" if on else "#2a2d35", fg="#000" if on else C_DIM)

    # ---------------------------------------------------------------- drawing
    def view(self):
        W, H = max(self.cv.winfo_width(), 100), max(self.cv.winfo_height(), 100)
        span = 2 * max(self.st["display_max"], 150) + 80; cx, cy = 0.0, 0.0
        s = min(W, H) / span
        return s, W / 2 - cx * s, H / 2 + cy * s

    def px(self, x, y):
        s, ox, oy = self._v; return ox + x * s, oy - y * s
    def from_px(self, X, Y):
        s, ox, oy = self.view(); return (X - ox) / s, (oy - Y) / s
    def world_pose(self):
        return 0.0, 0.0, 0.0          # the drawing is always the mouse, centred, facing up

    def draw(self):
        cv = self.cv; cv.delete("all"); self._v = self.view(); s = self._v[0]
        x, y, th = self.world_pose()
        r = self.st["display_max"]
        for rr in range(100, int(r) + 1, 100):       # range rings, 100 mm apart
            c0, c1 = self.px(x - rr, y + rr), self.px(x + rr, y - rr)
            cv.create_oval(*c0, *c1, outline="#1c1f26")
            cv.create_text(self.px(x, y + rr)[0] + 3, self.px(x, y + rr)[1] + 7, text=f"{rr} mm", fill="#3a3f4b", font=("Segoe UI", 8), anchor="w")
        # beams
        for i in range(6):
            mx, my, ma = self.st["mount"][i]
            sx, sy = to_world(mx, my, x, y, th); a = math.radians(th + ma)
            mm = self.corrected(i); missing = not self.last or self.last["st"][i] == 255
            dmax = self.st["display_max"]
            if mm is None:
                L = dmax; col, dash = C_BAD, (3, 5)
            else:
                L = max(0.0, min(mm, dmax)); col = C_WALLHIT if self.is_wall(i, mm) else C_OPEN; dash = None
            ex, ey = sx + L * math.sin(a), sy + L * math.cos(a)
            if not missing:
                cv.create_line(*self.px(sx, sy), *self.px(ex, ey), fill=col, width=2, dash=dash)
                if mm is not None:
                    p = self.px(ex, ey); cv.create_oval(p[0] - 4, p[1] - 4, p[0] + 4, p[1] + 4, fill=col, width=0)
            lx, ly = ex + 26 * math.sin(a), ey + 26 * math.cos(a)
            txt = "MISSING" if missing else ("---" if mm is None else f"{mm:.0f}")
            p = self.px(lx, ly)
            cv.create_rectangle(p[0] - 22, p[1] - 9, p[0] + 22, p[1] + 9, fill="#0d0f13", outline=col if not missing else C_WALL)
            cv.create_text(*p, text=txt, fill=C_FG if not missing else C_WALL, font=("Consolas", 10, "bold"))
        # body
        back = AXLE_FRONT - BOT_L; hw = BOT_W / 2
        pts = [(-hw, back), (hw, back), (hw, AXLE_FRONT - NOSE)]
        for k in range(1, 18):
            t = math.pi * k / 18; pts.append((hw * math.cos(t), AXLE_FRONT - NOSE + NOSE * math.sin(t)))
        pts.append((-hw, AXLE_FRONT - NOSE))
        flat = [c for bx, by in pts for c in self.px(*to_world(bx, by, x, y, th))]
        cv.create_polygon(*flat, fill="#2b2f38", outline=C_BOT, width=2)
        for side in (-1, 1):                                    # wheels
            wp = [(side * (TRACK / 2 - 4), -WHEEL_D / 2), (side * (TRACK / 2 + 6), -WHEEL_D / 2), (side * (TRACK / 2 + 6), WHEEL_D / 2), (side * (TRACK / 2 - 4), WHEEL_D / 2)]
            cv.create_polygon(*[c for bx, by in wp for c in self.px(*to_world(bx, by, x, y, th))], fill="#111", outline="#555")
        for i in range(6):                                      # sensor boxes
            mx, my, ma = self.st["mount"][i]
            box = [(-6, -3), (6, -3), (6, 3), (-6, 3)]; t = math.radians(ma)
            rot = [(mx + bx * math.cos(t) + by * math.sin(t), my - bx * math.sin(t) + by * math.cos(t)) for bx, by in box]
            miss = self.last is not None and self.last["st"][i] == 255
            cv.create_polygon(*[c for bx, by in rot for c in self.px(*to_world(bx, by, x, y, th))], fill=C_WALL if miss else "#facc15", outline="")
        nx, ny = to_world(0, AXLE_FRONT - 12, x, y, th)
        p0, p1 = self.px(x, y), self.px(nx, ny)
        cv.create_line(*p0, *p1, fill="#6b7280", arrow="last", width=2)
        if not self.src:
            cv.create_text(self.cv.winfo_width() / 2, 24, text="Not connected - pick a source and press Connect", fill=C_DIM, font=("Segoe UI", 12))

    def on_close(self):
        self.save()
        if self.src: self.src.stop()
        self.root.after(150, self.root.destroy)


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


def main():
    root = tk.Tk()
    try: root.tk.call("tk", "scaling", 1.25)
    except tk.TclError: pass
    app = App(root)
    fit_screen(root)
    e = os.environ.get                     # options passed in by the Control Center
    if e("MM_BLE"): app.v_ble.set(e("MM_BLE"))
    if e("MM_PORT"): app.v_port.set(e("MM_PORT"))
    if e("MM_SOURCE"):
        app.v_src.set(e("MM_SOURCE"))
        root.after(400, lambda: app.source_changed(start=False))
        if e("MM_AUTOCONNECT") == "1": root.after(800, lambda: None if app.src else app.connect())
    root.mainloop()


if __name__ == "__main__":
    main()
