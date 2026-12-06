#!/usr/bin/env python3
"""
Team 15 - Search & Rescue IoT bridge  (runs on the laptop)

  * receives the robot position from the triangulation script     (UDP JSON, port 4211)
  * talks to the car's Arduino over Wi-Fi                           (UDP text, ports 4210 / 4220)
  * serves the live dashboard                                       (http://localhost:8765)
  * runs the mission: go-to, waypoint routes, search pattern,
    stuck detection, coverage map, pinned locations
  * records every position so you can export a CSV

Standard-library Python 3.8+ only. Nothing to pip install.

    python bridge.py            real car + real positions
    python bridge.py --sim      fake car + fake positions (test the dashboard with no hardware)
"""
import argparse
import collections
import csv
import io
import json
import math
import os
import random
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs

HERE = os.path.dirname(os.path.abspath(__file__))

# ----------------------------------------------------------------- settings
HTTP_PORT = 8765      # dashboard; if busy, the next free port is used (8000 is often taken by other dev servers)
POSE_PORT = 4211       # triangulation script -> bridge
BRIDGE_PORT = 4220     # car                  -> bridge
CAR_PORT = 4210        # bridge               -> car

UNIT_TO_MM = {"mm": 1.0, "cm": 10.0, "m": 1000.0}

CELL_MM = 250          # size of one map square
ARRIVE_MM = 150        # "goal reached" radius
LANE_MM = 500          # gap between search-pattern sweeps (default)
EDGE_MM = 300          # keep the search pattern this far inside the node area
CAR_TIMEOUT_S = 1.5    # no telemetry for this long -> car offline
POSE_STALE_S = 1.0     # no position for this long  -> position lost
PRED_WARN_S = 3.0      # only MCL-predicted positions for this long -> warning
LOW_BATT_MV = 6800     # battery warning threshold
STUCK_TICKS = 40       # wheels turned this many encoder ticks ...
STUCK_MOVE_MM = 60     # ... but the robot moved less than this -> stuck
HEADING_STEP_MM = 80   # move this far before re-estimating heading from positions
ACTIVE = ("goto", "route", "search")


def now():
    return time.time()


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def cell_of(x, y):
    return (int(math.floor(x / CELL_MM)), int(math.floor(y / CELL_MM)))


def local_ip():
    """Best guess at this laptop's Wi-Fi address (no packets are sent)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("10.255.255.255", 1))
        return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        s.close()


CAR_UNIT = "cm"        # unit the car uses in POS / NODES messages


def _num(s):
    s = s.strip()
    if s == "" or s.lower() in ("nan", "na", "-", "none"):
        return None
    return float(s)


def parse_car_position(parts):
    """
    Position messages sent by the car (all numbers in CAR_UNIT, i.e. cm):
        POS,<x>,<y>,<h>,<rms>,<status>,<d1>,<d2>,<d3>...   status = OK | PRED | NOFIX
        NODES,<x1>,<y1>,<x2>,<y2>,<x3>,<y3>...
    Leave a field empty if you don't have it, e.g.  POS,152.4,87.0,,,OK
    """
    if parts[0] == "NODES":
        v = [_num(p) for p in parts[1:]]
        nodes = [[v[i], v[i + 1]] for i in range(0, len(v) - 1, 2) if v[i] is not None and v[i + 1] is not None]
        return {"unit": CAR_UNIT, "nodes": nodes}
    if len(parts) < 3:
        raise ValueError("POS needs at least x and y")
    status = parts[5].strip().upper() if len(parts) > 5 and parts[5].strip() else "OK"
    msg = {
        "unit": CAR_UNIT,
        "h": _num(parts[3]) if len(parts) > 3 else None,
        "rms": _num(parts[4]) if len(parts) > 4 else None,
        "pred": status == "PRED",
        "d": [_num(p) for p in parts[6:]],
    }
    if status != "NOFIX":
        msg["x"], msg["y"] = _num(parts[1]), _num(parts[2])
    return msg


# ----------------------------------------------------------------- setup file (Setup tab)
SETUP_FILE = os.path.join(HERE, "setup.json")
# Aaron's 3D localization simulator (shown in the dashboard's Developer view at /lab).
# lab.html is his built index.html with the Team 15 3-beacon default. If it is missing, fall back to his repo next to this one.
LAB_FILES = [os.path.join(HERE, "lab.html"), os.path.join(HERE, "..", "..", "ese-1110-final-project", "index.html")]
SAMPLE_WINDOW_S = 2.0   # live readouts / accuracy check average over this many seconds
CAL_WINDOW_S = 1.0      # a calibration sample averages only the last second ...
CAL_MAX_STD_MM = 40     # ... and is refused if the readings still wobble more than 4 cm (tag moving)


def default_setup():
    return {"room": None,        # {"w": mm, "h": mm}  (origin = bottom-left)
            "nodes": [],         # [[x_mm, y_mm], ...]  beacon 1, 2, 3 ... in this order = d1, d2, d3
            "cal": [],           # [{"scale": 1.0, "offset": mm, "resid": mm, "n": samples}, ...] per beacon
            "samples": [],       # [{"node": i, "true": mm, "meas": mm, "std": mm, "n": k}, ...]
            "checks": []}        # [{"tx", "ty", "mx", "my", "err"} ...] mm


def load_setup():
    s = default_setup()
    try:
        with open(SETUP_FILE, encoding="utf-8") as f:
            s.update(json.load(f))
    except (OSError, ValueError):
        pass
    return s


def save_setup(s):
    try:
        with open(SETUP_FILE, "w", encoding="utf-8") as f:
            json.dump(s, f, indent=2)
    except OSError as e:
        print("could not save setup.json:", e)


def fit_range(samples):
    """Straight-line fit  true = scale * measured + offset  (1 sample -> offset only)."""
    if not samples:
        return None
    m = [s["meas"] for s in samples]
    t = [s["true"] for s in samples]
    n = len(m)
    mx, my = sum(m) / n, sum(t) / n
    sxx = sum((v - mx) ** 2 for v in m)
    if n == 1 or sxx < 1.0:
        a, b = 1.0, my - mx
    else:
        a = sum((m[i] - mx) * (t[i] - my) for i in range(n)) / sxx
        b = my - a * mx
    resid = math.sqrt(sum((a * m[i] + b - t[i]) ** 2 for i in range(n)) / n)
    return {"scale": round(a, 5), "offset": round(b, 1), "resid": round(resid, 1), "n": n}


class Bridge:
    def __init__(self, sim=False):
        self.lock = threading.RLock()
        self.sim = sim
        self.unit = "mm"
        self.pose = None                      # latest position (mm), see ingest_pose
        self.pred_since = None
        self.nodes = []                       # [[x, y], ...] in mm
        self.trail = collections.deque(maxlen=4000)
        self.heading = None                   # radians, estimated from motion
        self._hdg_anchor = None
        self._odo_anchor = None
        self.pose_times = collections.deque(maxlen=40)
        self.pose_count = 0
        self.car = {}
        self.car_addr = None
        self.car_seen = 0.0
        self.mode = "idle"                    # idle | goto | route | search | manual | stopped | done
        self.resume_mode = None
        self.goal = None
        self.waypoints = []
        self.markers = []
        self._mid = 0
        self.visited = set()
        self.obstacles = set()
        self.events = collections.deque(maxlen=300)
        self._eid = 0
        self.mission_start = None
        self.distance_mm = 0.0
        self.motion = collections.deque(maxlen=120)   # (t, x, y, encoder_total)
        self._last_stuck = 0.0
        self._flags = set()
        self.log = []
        # ---- setup / calibration (Setup tab). Everything in mm here; the car talks cm.
        self.setup = load_setup()
        self.car_nodes = None                         # beacon positions the car last reported (mm)
        self.car_cal = {}                             # beacon index -> (scale, offset_mm) the car confirmed
        self.dist_hist = collections.deque(maxlen=600)   # (t, [raw distances mm])
        self.pose_hist = collections.deque(maxlen=600)   # (t, x, y, pred)
        self.zeroed_at = None
        self.nodes = list(self.setup["nodes"])
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self.sock.bind(("0.0.0.0", BRIDGE_PORT))
        self.simcar = SimCar(self) if sim else None

    # ------------------------------------------------------------ helpers
    def event(self, level, msg):
        with self.lock:
            self._eid += 1
            self.events.append({"id": self._eid, "t": now(), "level": level, "msg": msg})
        print(f"[{time.strftime('%H:%M:%S')}] {level:5} {msg}")

    def flag(self, name, active, level, on_msg, off_msg=None):
        """Raise an alert once when something starts, and an all-clear when it ends."""
        if active and name not in self._flags:
            self._flags.add(name)
            self.event(level, on_msg)
        elif not active and name in self._flags:
            self._flags.discard(name)
            if off_msg:
                self.event("ok", off_msg)

    def send_car(self, line):
        if self.simcar:
            self.simcar.handle(line)
            return
        if self.car_addr:
            try:
                self.sock.sendto(line.encode(), (self.car_addr, CAR_PORT))
            except OSError:
                pass

    # ------------------------------------------------------------ setup / calibration
    def push_setup(self):
        """Send the dashboard's beacon positions and range calibration to the car (cm)."""
        nodes = self.setup["nodes"]
        if nodes:
            self.send_car("SETNODES," + ",".join(f"{v / 10:.1f}" for n in nodes for v in n))
        for i, c in enumerate(self.setup["cal"]):
            if c:
                self.send_car(f"CALRANGE,{i + 1},{c['scale']:.5f},{c['offset'] / 10:.1f}")

    def recent_dist(self, i, window=SAMPLE_WINDOW_S):
        t = now()
        vals = [d[i] for (ts, d) in self.dist_hist if t - ts <= window and i < len(d) and d[i] is not None]
        if not vals:
            return None
        m = sum(vals) / len(vals)
        return {"mean": m, "std": math.sqrt(sum((v - m) ** 2 for v in vals) / len(vals)), "n": len(vals)}

    def recent_pos(self, window=SAMPLE_WINDOW_S):
        t = now()
        pts = [(x, y) for (ts, x, y, pred) in self.pose_hist if t - ts <= window and not pred]
        if not pts:
            return None
        mx, my = sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts)
        spread = math.sqrt(sum((p[0] - mx) ** 2 + (p[1] - my) ** 2 for p in pts) / len(pts))
        return {"x": mx, "y": my, "spread": spread, "n": len(pts)}

    def refit(self, i):
        cal = self.setup["cal"]
        while len(cal) <= i:
            cal.append(None)
        cal[i] = fit_range([s for s in self.setup["samples"] if s["node"] == i])

    def setup_command(self, cmd, c):
        """Setup-tab commands. Returns an (level, message) event or None. Inputs from the dashboard are cm."""
        s = self.setup
        if cmd == "set_room":
            w, h = float(c["w"]) * 10, float(c["h"]) * 10
            s["room"] = {"w": w, "h": h} if w > 0 and h > 0 else None
            save_setup(s)
            return ("info", "Room size saved" if s["room"] else "Room size cleared")
        if cmd == "set_nodes":
            s["nodes"] = [[float(n[0]) * 10, float(n[1]) * 10] for n in c["nodes"]]
            s["cal"] = s["cal"][:len(s["nodes"])]
            s["samples"] = [x for x in s["samples"] if x["node"] < len(s["nodes"])]
            self.nodes = list(s["nodes"]) or list(self.car_nodes or [])
            save_setup(s)
            self.push_setup()
            return ("ok", f"Saved {len(s['nodes'])} beacon positions and sent them to the car")
        if cmd == "use_car_nodes":
            if not self.car_nodes:
                return ("warn", "The car hasn't reported any beacon positions yet")
            s["nodes"] = [list(n) for n in self.car_nodes]
            self.nodes = list(s["nodes"])
            save_setup(s)
            return ("ok", "Copied the car's beacon positions into the dashboard")
        if cmd == "push_setup":
            self.push_setup()
            return ("info", "Sent beacon positions and calibration to the car")
        if cmd == "range_sample":
            i, true = int(c["node"]), float(c["true"]) * 10
            st = self.recent_dist(i, window=CAL_WINDOW_S)
            if not st or st["n"] < 3:
                return ("warn", f"No live distance for beacon {i + 1}: is the tag in range?")
            if st["std"] > CAL_MAX_STD_MM:
                return ("warn", f"Beacon {i + 1}: readings still changing (± {st['std'] / 10:.1f} cm). Hold the tag still and press Record again.")
            s["samples"].append({"node": i, "true": true, "meas": round(st["mean"], 1), "std": round(st["std"], 1), "n": st["n"]})
            self.refit(i)
            save_setup(s)
            return ("ok", f"Beacon {i + 1}: recorded {true / 10:.1f} cm true vs {st['mean'] / 10:.1f} cm measured")
        if cmd == "range_del":
            idx = int(c["idx"])
            if 0 <= idx < len(s["samples"]):
                node = s["samples"].pop(idx)["node"]
                self.refit(node)
                save_setup(s)
            return None
        if cmd == "range_clear":
            i = int(c["node"])
            s["samples"] = [x for x in s["samples"] if x["node"] != i]
            self.refit(i)
            save_setup(s)
            return ("info", f"Calibration samples for beacon {i + 1} cleared")
        if cmd == "cal_send":
            self.push_setup()
            return ("info", "Range calibration sent to the car")
        if cmd == "zero_h":
            self.send_car("CMD,ZERO_H")
            return ("info", "Asked the car to zero its height here")
        if cmd == "check_point":
            tx, ty = float(c["x"]) * 10, float(c["y"]) * 10
            p = self.recent_pos()
            if not p or p["n"] < 3:
                return ("warn", "No steady position to check (need real fixes over the last 2 s)")
            err = math.hypot(p["x"] - tx, p["y"] - ty)
            s["checks"].append({"tx": tx, "ty": ty, "mx": round(p["x"], 1), "my": round(p["y"], 1), "err": round(err, 1)})
            save_setup(s)
            return ("ok", f"Accuracy check: off by {err / 10:.1f} cm")
        if cmd == "check_del":
            idx = int(c["idx"])
            if 0 <= idx < len(s["checks"]):
                s["checks"].pop(idx)
                save_setup(s)
            return None
        if cmd == "check_clear":
            s["checks"] = []
            save_setup(s)
            return ("info", "Accuracy checks cleared")
        raise ValueError(f"unknown command {cmd}")

    def setup_state(self):
        s = self.setup
        nodes, car = s["nodes"], self.car_nodes
        if not nodes:
            nsync = "car_only" if car else "none"
        elif car is None:
            nsync = "unknown"
        elif len(car) == len(nodes) and all(math.hypot(a[0] - b[0], a[1] - b[1]) <= 10 for a, b in zip(nodes, car)):
            nsync = "match"
        else:
            nsync = "differ"
        cals = [c for c in s["cal"] if c]
        if not cals:
            csync = "none"
        elif all(i in self.car_cal and abs(self.car_cal[i][0] - c["scale"]) < 1e-3 and abs(self.car_cal[i][1] - c["offset"]) < 5
                 for i, c in enumerate(s["cal"]) if c):
            csync = "match"
        else:
            csync = "differ" if self.car_cal else "unknown"
        n = max(len(nodes), len(car or []), len(self.pose["d"]) if self.pose else 0)
        return {
            "room": s["room"], "nodes": nodes, "car_nodes": car, "nodes_sync": nsync,
            "cal": s["cal"], "car_cal": {str(k): v for k, v in self.car_cal.items()}, "cal_sync": csync,
            "samples": s["samples"], "checks": s["checks"],
            "live": [self.recent_dist(i) for i in range(n)],
            "live_pos": self.recent_pos(),
            "zeroed_at": self.zeroed_at,
        }

    def set_goal(self, x, y):
        self.goal = [float(x), float(y)]
        self.send_car(f"GOTO,{x:.0f},{y:.0f}")

    def start_mission(self):
        if self.mission_start is None:
            self.mission_start = now()

    # ------------------------------------------------------------ positions in
    def ingest_pose(self, msg, echo=True):
        """echo=False when the position came from the car itself (no need to send it back)."""
        unit = msg.get("unit", self.unit)
        k = UNIT_TO_MM.get(unit, 1.0)
        line = None
        with self.lock:
            self.unit = unit
            if msg.get("nodes"):
                self.car_nodes = [[float(n[0]) * k, float(n[1]) * k] for n in msg["nodes"]]
            self.nodes = list(self.setup["nodes"]) or list(self.car_nodes or [])   # dashboard setup wins
            if msg.get("x") is None or msg.get("y") is None:
                return
            t = now()
            x, y = float(msg["x"]) * k, float(msg["y"]) * k
            pred = bool(msg.get("pred", False))
            rms, hgt = msg.get("rms"), msg.get("h")
            p = {
                "x": x, "y": y, "t": t, "pred": pred,
                "rms": None if rms is None else float(rms) * k,
                "h": None if hgt is None else float(hgt) * k,
                "d": [None if v is None else float(v) * k for v in (msg.get("d") or [])],
                "rssi": msg.get("rssi") or [],
            }
            if not pred:                        # odometer: count only real moves, not position noise
                if self._odo_anchor is None:
                    self._odo_anchor = (x, y)
                else:
                    step = math.hypot(x - self._odo_anchor[0], y - self._odo_anchor[1])
                    if step >= 60:
                        if step < 1000:         # ignore teleport-style jumps
                            self.distance_mm += step
                        self._odo_anchor = (x, y)
            self.pose = p
            self.pose_hist.append((t, x, y, pred))
            if p["d"]:
                self.dist_hist.append((t, p["d"]))
            self.pose_count += 1
            self.pose_times.append(t)
            self.trail.append((round(x), round(y)))
            self.pred_since = (self.pred_since or t) if pred else None

            if not pred:
                if self._hdg_anchor is None:
                    self._hdg_anchor = (x, y)
                else:
                    dx, dy = x - self._hdg_anchor[0], y - self._hdg_anchor[1]
                    if math.hypot(dx, dy) >= HEADING_STEP_MM:
                        h = math.atan2(dy, dx)
                        self.heading = h if self.heading is None else wrap(self.heading + 0.6 * wrap(h - self.heading))
                        self._hdg_anchor = (x, y)
                self.visited.add(cell_of(x, y))

            enc = (self.car.get("enc_l") or 0) + (self.car.get("enc_r") or 0)
            self.motion.append((t, x, y, enc))
            if len(self.log) < 500_000:
                self.log.append([round(t, 3), round(x), round(y), "" if p["h"] is None else round(p["h"]),
                                 "" if p["rms"] is None else round(p["rms"]),
                                 int(pred), self.mode, self.car.get("batt_mv", "")] + [round(v) if v is not None else "" for v in p["d"]])
            line = f"POSE,{x:.0f},{y:.0f},{int(pred)}"
        if echo:
            self.send_car(line)
        self.check_goal()

    def check_goal(self):
        with self.lock:
            if self.mode not in ACTIVE or not self.goal or not self.pose:
                return
            if math.hypot(self.goal[0] - self.pose["x"], self.goal[1] - self.pose["y"]) > ARRIVE_MM:
                return
            if self.mode in ("route", "search") and self.waypoints:
                nxt = self.waypoints.pop(0)
                self.set_goal(*nxt)
                return
            kind = self.mode
            self.goal = None
            self.mode = "done" if kind == "search" else "idle"
            self.send_car("CMD,IDLE")
            self.send_car("LED,DONE" if kind != "goto" else "LED,ARRIVED")
        self.event("ok", {"search": "Search pattern complete", "route": "Route complete", "goto": "Goal reached"}[kind])

    # ------------------------------------------------------------ car link
    def car_line(self, line, addr):
        parts = line.strip().split(",")
        kind = parts[0].strip().upper()
        msg, pose_msg = None, None
        with self.lock:
            first = self.car_seen == 0
            self.car_addr = addr
            self.car_seen = now()
            if first:
                self.push_setup()                     # new car: give it the dashboard's beacons + calibration
            if kind in ("POS", "NODES"):
                try:
                    pose_msg = parse_car_position([kind] + parts[1:])
                except (ValueError, IndexError) as e:
                    print("bad POS/NODES line from car:", line.strip()[:100], "->", e)
                if first:
                    msg = ("ok", f"Car connected ({addr})")
            elif kind == "CAL" and len(parts) >= 4:   # car confirms a range calibration: CAL,<i>,<scale>,<offset_cm>
                try:
                    self.car_cal[int(parts[1]) - 1] = (float(parts[2]), float(parts[3]) * 10.0)
                except ValueError:
                    pass
            elif kind == "ZEROED":
                self.zeroed_at = now()
                msg = ("ok", "Car zeroed its height (barometer)")
            elif kind == "HELLO":                     # board just (re)started: welcome it and resend the setup
                self.send_car("WELCOME")
                if not first:
                    self.push_setup()
                if first:
                    msg = ("ok", f"Car connected ({addr})")
            elif kind == "TEL" and len(parts) >= 10:
                keys = ["mode", "estop", "batt_mv", "rssi", "enc_l", "enc_r", "uptime_s", "heading_deg", "goal_mm", "cmd_l", "cmd_r"]
                car = {}
                for k, v in zip(keys, parts[1:12]):
                    try:
                        car[k] = v if k == "mode" else int(float(v))
                    except ValueError:
                        car[k] = None
                self.car = car
                if first:
                    msg = ("ok", f"Car connected ({addr})")
            elif kind == "EVT" and len(parts) >= 2:
                name = parts[1]
                if name == "BUTTON_STOP":
                    if self.mode in ACTIVE:
                        self.resume_mode = self.mode
                    self.mode = "stopped"
                    msg = ("alert", "STOP pressed on the car")
                elif name == "BUTTON_RESUME":
                    self.mode = "idle"
                    msg = ("ok", "Car un-stopped with its button")
                elif name == "BUTTON_MARK":
                    self._add_marker(None, None, "car button")
                elif name == "LINK_LOST":
                    msg = ("warn", "Car lost the Wi-Fi link and stopped itself")
                elif name == "LINK_BACK":
                    if self.mode in ACTIVE and self.goal:
                        self.set_goal(*self.goal)
                    msg = ("ok", "Car link restored")
                elif name == "LOW_BATT":
                    msg = ("warn", "Car reports low battery")
        if msg:
            self.event(*msg)
        if pose_msg:
            self.ingest_pose(pose_msg, echo=False)

    def _add_marker(self, x, y, note):
        if x is None:
            if not self.pose:
                self.event("warn", "Can't mark: no position yet")
                return
            x, y = self.pose["x"], self.pose["y"]
        self._mid += 1
        self.markers.append({"id": self._mid, "x": x, "y": y, "t": now(), "note": note})
        self.send_car("LED,MARK")
        self.event("ok", f"Location #{self._mid} pinned at ({x / 1000:.2f}, {y / 1000:.2f}) m")

    # ------------------------------------------------------------ dashboard commands
    def search_pattern(self, lane):
        pts = self.nodes if len(self.nodes) >= 2 else [list(p) for p in self.trail]
        if len(pts) >= 2:
            xs, ys = [p[0] for p in pts], [p[1] for p in pts]
            x0, x1, y0, y1 = min(xs) + EDGE_MM, max(xs) - EDGE_MM, min(ys) + EDGE_MM, max(ys) - EDGE_MM
        else:
            x0, x1, y0, y1 = 300, 2700, 300, 2700
        if x1 <= x0:
            x0 = x1 = (x0 + x1) / 2
        if y1 <= y0:
            y0 = y1 = (y0 + y1) / 2
        wps, y, flip = [], y0, False
        while y <= y1 + 1:
            row = [[x0, y], [x1, y]]
            wps += row[::-1] if flip else row
            flip, y = not flip, y + lane
        if self.pose and wps:
            px, py = self.pose["x"], self.pose["y"]
            if math.hypot(wps[-1][0] - px, wps[-1][1] - py) < math.hypot(wps[0][0] - px, wps[0][1] - py):
                wps.reverse()
        return wps

    def command(self, c):
        cmd = c.get("cmd")
        ev = None
        with self.lock:
            if cmd == "goto":
                self.waypoints, self.mode, self.resume_mode = [], "goto", None
                self.start_mission()
                self.set_goal(c["x"], c["y"])
                ev = ("info", f"Go to ({c['x'] / 1000:.2f}, {c['y'] / 1000:.2f}) m")
            elif cmd == "add_wp":
                p = [float(c["x"]), float(c["y"])]
                if self.mode in ACTIVE and self.goal:
                    self.waypoints.append(p)
                    if self.mode == "goto":
                        self.mode = "route"
                else:
                    self.waypoints, self.mode = [], "route"
                    self.start_mission()
                    self.set_goal(*p)
                ev = ("info", f"Waypoint added ({p[0] / 1000:.2f}, {p[1] / 1000:.2f}) m")
            elif cmd == "search":
                lane = float(c.get("lane") or LANE_MM)
                wps = self.search_pattern(max(150.0, lane))
                self.mode, self.resume_mode = "search", None
                self.start_mission()
                self.set_goal(*wps.pop(0))
                self.waypoints = wps
                ev = ("info", f"Search started: {len(wps) + 1} waypoints, {lane / 10:.0f} cm lanes")
            elif cmd == "stop":
                if self.mode in ACTIVE:
                    self.resume_mode = self.mode
                self.mode = "stopped"
                self.send_car("CMD,STOP")
                ev = ("alert", "STOP pressed")
            elif cmd == "resume":
                self.send_car("CMD,RESUME")
                if self.resume_mode and self.goal:
                    self.mode = self.resume_mode
                    self.set_goal(*self.goal)
                    ev = ("ok", "Resumed")
                else:
                    self.mode = "idle"
                    ev = ("ok", "Un-stopped (idle)")
                self.resume_mode = None
            elif cmd == "drive":
                if self.mode != "stopped":
                    if self.mode != "manual":
                        self.goal, self.waypoints, self.resume_mode = None, [], None
                    self.mode = "manual"
                    l, r = int(c.get("l", 0)), int(c.get("r", 0))
                    self.send_car(f"DRIVE,{l},{r}")
            elif cmd == "manual_off":
                self.send_car("DRIVE,0,0")
                self.send_car("CMD,IDLE")
                if self.mode == "manual":
                    self.mode = "idle"
            elif cmd == "ping":
                self.send_car("PING")
                ev = ("info", "Ping sent: car beeps and flashes")
            elif cmd == "mark":
                self._add_marker(c.get("x"), c.get("y"), c.get("note", ""))
            elif cmd == "del_mark":
                self.markers = [m for m in self.markers if m["id"] != c.get("id")]
            elif cmd == "clear_map":
                self.visited.clear()
                self.obstacles.clear()
                self.trail.clear()
                self.distance_mm = 0.0
                ev = ("info", "Map cleared")
            elif cmd == "reset":
                self.visited.clear()
                self.obstacles.clear()
                self.trail.clear()
                self.markers.clear()
                self.waypoints, self.goal = [], None
                self.distance_mm, self.mission_start = 0.0, None
                if self.mode != "stopped":
                    self.mode = "idle"
                    self.send_car("CMD,IDLE")
                ev = ("info", "Mission reset")
            else:
                ev = self.setup_command(cmd, c)
        if ev:
            self.event(*ev)

    # ------------------------------------------------------------ background loops
    def pose_loop(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(("0.0.0.0", POSE_PORT))
        while True:
            data, _ = s.recvfrom(8192)
            text = data.decode(errors="ignore").strip()
            try:
                if text.startswith("{"):
                    self.ingest_pose(json.loads(text))
                else:                                   # plain "x,y" or "x,y,cm" also accepted (default mm)
                    a = [v.strip() for v in text.split(",")]
                    self.ingest_pose({"x": float(a[0]), "y": float(a[1]), "unit": a[2] if len(a) > 2 else "mm"})
            except (ValueError, KeyError, IndexError, TypeError) as e:
                print("bad position packet:", text[:80], e)

    def car_loop(self):
        while True:
            try:
                data, addr = self.sock.recvfrom(512)
            except OSError:
                continue
            self.car_line(data.decode(errors="ignore"), addr[0])

    def monitor_loop(self):
        while True:
            time.sleep(0.1)
            if self.simcar:
                self.simcar.step()
            self.send_car(f"HB,{self.mode}")
            t = now()
            with self.lock:
                online = self.car_seen > 0 and t - self.car_seen < CAR_TIMEOUT_S
                ever = self.car_seen > 0
                stale = self.pose is not None and t - self.pose["t"] > POSE_STALE_S
                predlong = self.pred_since is not None and t - self.pred_since > PRED_WARN_S
                batt = self.car.get("batt_mv") or 0
            self.flag("car_off", ever and not online, "warn", "Car offline: no telemetry over Wi-Fi", "Car back online")
            self.flag("pose_lost", stale, "warn", "Position lost: no data from triangulation", "Position data back")
            self.flag("pred", predlong, "warn", "Only predicted (MCL) positions for 3 s", "Real position fixes back")
            self.flag("batt", 0 < batt < LOW_BATT_MV, "warn", f"Battery low ({batt / 1000:.1f} V)", "Battery OK")
            self.check_stuck()

    def check_stuck(self):
        msg = None
        with self.lock:
            if self.mode not in ACTIVE + ("manual",) or len(self.motion) < 3 or not self.pose:
                return
            cl, cr = self.car.get("cmd_l"), self.car.get("cmd_r")
            if cl is not None and cr is not None and not (cl > 0 and cr > 0 or cl < 0 and cr < 0):
                return                                  # turning on the spot: wheels spin but position barely moves
            t_now = self.motion[-1][0]
            old = next((m for m in self.motion if t_now - m[0] <= 1.6), None)
            if old is None or t_now - old[0] < 1.0:
                return
            ticks = self.motion[-1][3] - old[3]
            moved = math.hypot(self.motion[-1][1] - old[1], self.motion[-1][2] - old[2])
            if ticks < STUCK_TICKS or moved > STUCK_MOVE_MM or now() - self._last_stuck < 3:
                return
            self._last_stuck = now()
            if self.heading is not None:                # we only know where "ahead" is once heading is known
                h = self.heading
                self.obstacles.add(cell_of(self.pose["x"] + 300 * math.cos(h), self.pose["y"] + 300 * math.sin(h)))
            skip = self.mode in ("route", "search") and bool(self.waypoints)
            if skip:
                self.set_goal(*self.waypoints.pop(0))
            msg = "Car seems stuck: obstacle marked on the map" + (", skipping to the next waypoint" if skip else "")
        self.event("warn", msg)

    # ------------------------------------------------------------ dashboard state
    def snapshot(self, since=0):
        with self.lock:
            t = now()
            pose = dict(self.pose) if self.pose else None
            if pose:
                pose["age"] = t - pose["t"]
            pt = list(self.pose_times)
            rate = (len(pt) - 1) / (pt[-1] - pt[0]) if len(pt) >= 2 and pt[-1] > pt[0] and t - pt[-1] < 2 else 0.0
            coverage = None
            if len(self.nodes) >= 2:
                xs, ys = [n[0] for n in self.nodes], [n[1] for n in self.nodes]
                c0, c1 = cell_of(min(xs), min(ys)), cell_of(max(xs) - 1, max(ys) - 1)
                total = (c1[0] - c0[0] + 1) * (c1[1] - c0[1] + 1)
                inside = sum(1 for c in self.visited if c0[0] <= c[0] <= c1[0] and c0[1] <= c[1] <= c1[1])
                coverage = 100.0 * inside / total if total > 0 else None
            car = dict(self.car)
            car["online"] = self.car_seen > 0 and t - self.car_seen < CAR_TIMEOUT_S
            car["seen"] = self.car_seen > 0
            car["age"] = t - self.car_seen if self.car_seen else None
            return {
                "t": t, "sim": self.sim, "unit": self.unit, "cell": CELL_MM,
                "pose": pose, "heading": self.heading, "nodes": self.nodes,
                "trail": list(self.trail)[-1500:],
                "car": car, "mode": self.mode, "resume": self.resume_mode,
                "goal": self.goal, "waypoints": self.waypoints, "markers": self.markers,
                "visited": list(self.visited), "obstacles": list(self.obstacles),
                "events": [e for e in self.events if e["id"] > since][-60:],
                "setup": self.setup_state(),
                "stats": {
                    "rate": rate, "count": self.pose_count, "coverage": coverage,
                    "distance_mm": self.distance_mm,
                    "mission_s": (t - self.mission_start) if self.mission_start else 0,
                    "goal_mm": math.hypot(self.goal[0] - pose["x"], self.goal[1] - pose["y"]) if (self.goal and pose) else None,
                    "left": len(self.waypoints) + (1 if self.goal else 0),
                },
            }

    def csv_bytes(self):
        with self.lock:
            rows = list(self.log)
            nd = max((len(r) - 8 for r in rows), default=0)
        buf = io.StringIO()
        w = csv.writer(buf)
        w.writerow(["time_s", "x_mm", "y_mm", "h_mm", "rms_mm", "predicted", "mode", "battery_mv"] + [f"d{i + 1}_mm" for i in range(nd)])
        w.writerows(rows)
        return buf.getvalue().encode()


class Handler(BaseHTTPRequestHandler):
    bridge = None

    def log_message(self, *args):
        pass

    def _send(self, code, body, ctype, extra=None):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path, _, qs = self.path.partition("?")
        if path in ("/", "/index.html"):
            with open(os.path.join(HERE, "dashboard.html"), "rb") as f:
                self._send(200, f.read(), "text/html; charset=utf-8")
        elif path in ("/lab", "/lab/"):
            for fn in LAB_FILES:
                if os.path.isfile(fn):
                    with open(fn, "rb") as f:
                        self._send(200, f.read(), "text/html; charset=utf-8")
                    break
            else:
                self._send(404, b"Aaron's simulator not found: bridge/lab.html is missing", "text/plain")
        elif path == "/api/state":
            since = int((parse_qs(qs).get("since") or ["0"])[0] or 0)
            self._send(200, json.dumps(self.bridge.snapshot(since)).encode(), "application/json")
        elif path == "/api/log.csv":
            name = time.strftime("sar-log-%Y%m%d-%H%M%S.csv")
            self._send(200, self.bridge.csv_bytes(), "text/csv", {"Content-Disposition": f'attachment; filename="{name}"'})
        else:
            self._send(404, b"not found", "text/plain")

    def do_POST(self):
        if self.path.partition("?")[0] != "/api/cmd":
            self._send(404, b"not found", "text/plain")
            return
        n = int(self.headers.get("Content-Length") or 0)
        try:
            self.bridge.command(json.loads(self.rfile.read(n) or b"{}"))
            self._send(200, b'{"ok":true}', "application/json")
        except (ValueError, KeyError, TypeError) as e:
            self._send(400, json.dumps({"ok": False, "error": str(e)}).encode(), "application/json")


class SimCar:
    """Pretends to be both the car and the triangulation script, so the dashboard can be tested with no hardware."""
    VMAX = 350.0        # mm/s at full speed
    WHEELBASE = 160.0   # mm
    TICKS_PER_MM = 0.5

    def __init__(self, bridge):
        self.b = bridge
        # 3 beacons = the placeholder layout in car_uwb_wifi.ino: A0 (0,0), A1 (400,0), A2 (0,300) cm
        self.nodes = [[0, 0], [4000, 0], [0, 3000]]
        self.room = (4000, 3000)
        self.blocks = [(1700, 1200, 2400, 1800)]   # furniture the car can't drive through
        self.x, self.y, self.h = 600.0, 600.0, 0.4
        self.wander = None            # the 'lost' car drives around by itself so the Track view has something to follow
        self.mode, self.goal, self.estop = "IDLE", None, False
        self.l = self.r = 0
        self.manual_t = 0.0
        self.batt = 8300.0
        self.enc_l = self.enc_r = 0.0
        self.t0 = self.last = now()
        self.pred_until = 0.0
        self.alt_off = 120.0          # barometer reads 12 cm until the dashboard zeroes it
        self.range_err = (1.015, 80)  # uncalibrated UWB: reads 1.5 % long + 8 cm, so calibration has something to fix

    def handle(self, line):
        p = line.split(",")
        k = p[0]
        if k == "GOTO" and not self.estop:
            self.goal, self.mode = (float(p[1]), float(p[2])), "GOTO"
        elif k == "DRIVE" and not self.estop:
            self.l, self.r, self.manual_t, self.mode = int(p[1]), int(p[2]), now(), "MANUAL"
        elif k == "CMD":
            if p[1] == "STOP":
                self.estop, self.mode, self.goal = True, "ESTOP", None
            elif p[1] == "RESUME":
                self.estop, self.mode = False, "IDLE"
            elif p[1] == "IDLE" and not self.estop:
                self.mode, self.goal = "IDLE", None
            elif p[1] == "ZERO_H":
                self.alt_off = 0.0
                self.b.car_line("ZEROED", "sim")
        elif k == "SETNODES":                       # like Aaron's code should: adopt and report back
            v = [float(a) * 10 for a in p[1:]]
            self.nodes = [[v[i], v[i + 1]] for i in range(0, len(v) - 1, 2)]
        elif k == "CALRANGE":
            self.b.car_line(f"CAL,{p[1]},{p[2]},{p[3]}", "sim")

    def blocked(self, x, y):
        if not (100 < x < self.room[0] - 100 and 100 < y < self.room[1] - 100):
            return True
        return any(x0 - 90 < x < x1 + 90 and y0 - 90 < y < y1 + 90 for x0, y0, x1, y1 in self.blocks)

    def step(self):
        t = now()
        dt = min(0.3, t - self.last)
        self.last = t
        l = r = 0
        if self.mode == "IDLE" and not self.estop:      # wander: random spots in the room
            if self.wander is None or math.hypot(self.wander[0] - self.x, self.wander[1] - self.y) < 120 or random.random() < 0.002:
                for _ in range(50):
                    g = (random.uniform(300, self.room[0] - 300), random.uniform(300, self.room[1] - 300))
                    if not self.blocked(*g):
                        self.wander = g
                        break
        target = self.goal if (self.mode == "GOTO" and self.goal) else (self.wander if self.mode == "IDLE" and not self.estop else None)
        if target:
            dx, dy = target[0] - self.x, target[1] - self.y
            if math.hypot(dx, dy) > 100:
                err = wrap(math.atan2(dy, dx) - self.h)
                if abs(err) > 0.6:
                    s = 150 if err > 0 else -150
                    l, r = -s, s
                else:
                    l, r = 200 - 120 * err, 200 + 120 * err
        elif self.mode == "MANUAL" and t - self.manual_t < 0.5:
            l, r = self.l, self.r
        vl, vr = l / 255 * self.VMAX, r / 255 * self.VMAX
        v, w = (vl + vr) / 2, (vr - vl) / self.WHEELBASE
        self.h = wrap(self.h + w * dt)
        nx, ny = self.x + v * math.cos(self.h) * dt, self.y + v * math.sin(self.h) * dt
        if not self.blocked(nx, ny):
            self.x, self.y = nx, ny
        else:
            self.wander = None        # hit a wall/furniture: pick another spot
        self.enc_l += abs(vl) * dt * self.TICKS_PER_MM          # wheels still turn when blocked -> stuck detection
        self.enc_r += abs(vr) * dt * self.TICKS_PER_MM
        self.batt -= dt * (1.0 + 4.0 * (abs(vl) + abs(vr)) / self.VMAX)

        if random.random() < 0.004:
            self.pred_until = t + random.uniform(1.0, 4.5)       # UWB dropout -> MCL predicts only
        pred = t < self.pred_until
        n = 60 if pred else 15
        ex, ey = self.x + random.gauss(0, n), self.y + random.gauss(0, n)
        sc, off = self.range_err
        d = None if pred else [sc * math.hypot(self.x - a, self.y - b) + off + random.gauss(0, 25) for a, b in self.nodes]
        rssi = None if pred else [round(-55 - di / 250 + random.gauss(0, 1.5)) for di in d]
        cmv = lambda v: None if v is None else v / 10.0     # send cm, like the real car
        self.b.ingest_pose({"x": cmv(ex), "y": cmv(ey), "unit": "cm", "pred": pred,
                            "rms": cmv(random.uniform(30, 70) if not pred else 160),
                            "h": cmv(self.alt_off + random.gauss(0, 8)),
                            "d": None if d is None else [cmv(v) for v in d], "rssi": rssi,
                            "nodes": [[cmv(a), cmv(b)] for a, b in self.nodes]})
        gd = int(math.hypot(self.goal[0] - self.x, self.goal[1] - self.y)) if self.goal else -1
        self.b.car_line(f"TEL,{self.mode},{int(self.estop)},{int(self.batt)},-52,{int(self.enc_l)},{int(self.enc_r)},"
                        f"{int(t - self.t0)},{math.degrees(self.h):.0f},{gd},{int(l)},{int(r)}", "sim")


def main():
    ap = argparse.ArgumentParser(description="Team 15 search & rescue IoT bridge")
    ap.add_argument("--sim", action="store_true", help="simulate the car and the positions (no hardware)")
    ap.add_argument("--port", type=int, default=int(os.environ.get("PORT", HTTP_PORT)), help="dashboard port (default 8765)")
    args = ap.parse_args()

    b = Bridge(sim=args.sim)
    for fn in (b.pose_loop, b.car_loop, b.monitor_loop):
        threading.Thread(target=fn, daemon=True).start()
    Handler.bridge = b

    # Don't share a port with another program (Windows would otherwise let two servers fight over it).
    ThreadingHTTPServer.allow_reuse_address = False
    srv, port = None, args.port
    def in_use(p):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as t:
            t.settimeout(0.3)
            return t.connect_ex(("127.0.0.1", p)) == 0
    for port in range(args.port, args.port + 20):
        if in_use(port):
            print(f"Port {port} is already used by another program, trying {port + 1}...")
            continue
        try:
            srv = ThreadingHTTPServer(("0.0.0.0", port), Handler)
            break
        except OSError:
            print(f"Port {port} is already used by another program, trying {port + 1}...")
    if srv is None:
        raise SystemExit("No free port found for the dashboard.")

    ip = local_ip()
    print("=" * 60)
    print(f" Dashboard on this laptop : http://localhost:{port}")
    print(f" Dashboard on a phone     : http://{ip}:{port}   (same Wi-Fi)")
    print(f" Triangulation script     : send positions to {ip}:{POSE_PORT} (or 127.0.0.1 on this laptop)")
    print(f" Car                      : listens on {CAR_PORT}, talks to {ip}:{BRIDGE_PORT}")
    print(" Mode                     : " + ("SIMULATION (fake car)" if args.sim else "real hardware"))
    print("=" * 60)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("bye")


if __name__ == "__main__":
    main()
