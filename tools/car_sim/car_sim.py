#!/usr/bin/env python3
"""
car_sim.py - ESP32 Universal Remote: top-down race simulator for the ESP32 car
==============================================================================
Reads the car's wheel output from the ESP32 over USB serial and drives a virtual
two-wheel (tank-steer) car round a race track with obstacles, against a second
car. Each car has a simulated 2S Li-ion battery (drains with throttle, sags under
load, slows the car) and an HC-SR04-style sonar. Car 1's battery and sonar are
sent back to the ESP32, so the phone app shows them live.

    phone app --Bluetooth--> ESP32 (firmware/BT_App_Car) --USB--> this script
    this script --USB--> ESP32: simulated battery + sonar --> phone app status

Install:  pip install pygame pyserial
Run:      python car_sim.py                          finds the ESP32's port by itself
          python car_sim.py --port COM5
          python car_sim.py --port COM5 --car2 keys  car 2 on W A S D
          python car_sim.py --port COM5 --port2 COM7 car 2 = a second ESP32
          python car_sim.py --no-serial              no ESP32: car 1 on the arrow keys
          python car_sim.py --list                   show serial ports
Close the Arduino Serial Monitor first: only one program can use the port.

ESP32 side: firmware/BT_App_Car streams "@M,<ms>,<left>,<right>,<flags>" after
"sim 1" (sent by this script) and takes "@B,<mV>" / "@D,<cm>". Sketches that only
print "[car] left FWD pwm 189   right ..." lines (e.g. BT_Car_Drive_BP32) work too,
at their slower update rate.

Keys:  R restart   P pause   B recharge batteries   S sonar beams on/off   U update (Windows app)
       C  car 1: next serial port / arrow keys     1 / 2 / 3  car 2: computer / W A S D keys / parked
       arrow keys: car 1 when there is no ESP32      Esc: quit
Plug the ESP32 in at any time: the simulator connects as soon as it appears.

Windows app: ESP32-Car-Sim.exe from the repo's "car-sim-latest" release runs
this script without Python (built by .github/workflows/android-apk.yml).
"""
import argparse
import json
import math
import os
import random
import re
import subprocess
import sys
import threading
import time
import urllib.request
from collections import deque

try:
    import pygame
except ImportError:
    sys.exit("pygame is missing. Install it with:  pip install pygame pyserial")
try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

BUILD = 0  # set by the GitHub build of ESP32-Car-Sim.exe; 0 = running from the .py file
RELEASE_API = "https://api.github.com/repos/Haider-Ontor/esp32-universal-remote/releases/tags/car-sim-latest"

# ------------------------------------------------------------------ world (cm)
TRACK_W = 120.0        # track width
CAR_L, CAR_W = 26.0, 18.0
CAR_R = 11.0           # collision radius
WHEEL_BASE = 15.0      # distance between the left and right wheels
V_MAX = 220.0          # cm/s at full output with a full battery
MOTOR_TAU = 0.12       # s, how fast the wheels follow the command
YAW_MAX = 6.0          # rad/s, the tyres slide beyond this
SONAR_MAX = 400.0      # cm, HC-SR04 range
SONAR_FOV = math.radians(15)
LAPS = 5
PHYS_DT = 1 / 240      # physics step

# Centre line of the track (cm, y down), a closed loop through these points.
TRACK_POINTS = [  # checked: tightest bend 69 cm radius (> half the width), no part comes near another
    (380, 830), (700, 845), (1050, 825), (1290, 765), (1395, 610), (1350, 445), (1190, 380),
    (1085, 300), (1065, 185), (960, 100), (720, 110), (600, 230), (580, 330), (500, 415),
    (300, 430), (150, 520), (130, 690), (215, 795),
]
# Obstacles: (fraction of a lap, sideways offset cm (+ = left of travel), kind)
OBSTACLES = [
    (0.10, 32, "cone"), (0.13, -30, "cone"), (0.22, -24, "box"), (0.31, 34, "cone"),
    (0.40, 0, "box"), (0.49, -32, "cone"), (0.52, 28, "cone"), (0.63, 30, "box"),
    (0.72, -28, "box"), (0.80, 0, "cone"), (0.87, 30, "cone"),
]

# ----------------------------------------------------------------- colours
GRASS, GRASS2 = (46, 112, 58), (52, 122, 64)
ASPHALT, EDGE = (58, 62, 68), (220, 224, 230)
KERB_R, KERB_W = (205, 45, 45), (235, 235, 235)
PANEL, PANEL2, LINE = (18, 25, 34), (26, 35, 46), (44, 56, 72)
TEXT, MUTED = (230, 237, 243), (139, 152, 169)
OK, WARN, BAD, ACCENT = (46, 204, 113), (245, 165, 36), (255, 77, 79), (63, 182, 255)
CAR_COLOURS = [(30, 136, 229), (245, 124, 0)]


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def wrap_angle(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# =================================================================== track
class Track:
    def __init__(self, ctrl, width, step=6.0):
        raw = self._spline(ctrl, 32)
        self.pts = self._resample(raw, step)
        self.n = len(self.pts)
        self.ds = step
        self.length = self.n * step
        self.width = width
        self.tan, self.nrm, self.left, self.right = [], [], [], []
        hw = width / 2
        for i in range(self.n):
            x0, y0 = self.pts[i - 1]
            x1, y1 = self.pts[(i + 1) % self.n]
            L = math.hypot(x1 - x0, y1 - y0) or 1.0
            tx, ty = (x1 - x0) / L, (y1 - y0) / L
            nx, ny = ty, -tx  # left of the direction of travel (y down)
            x, y = self.pts[i]
            self.tan.append((tx, ty))
            self.nrm.append((nx, ny))
            self.left.append((x + nx * hw, y + ny * hw))
            self.right.append((x - nx * hw, y - ny * hw))

    @staticmethod
    def _spline(p, per):  # closed Catmull-Rom
        out, N = [], len(p)
        for i in range(N):
            p0, p1, p2, p3 = p[i - 1], p[i], p[(i + 1) % N], p[(i + 2) % N]
            for k in range(per):
                t = k / per
                t2, t3 = t * t, t * t * t
                out.append(tuple(0.5 * (2 * p1[j] + (-p0[j] + p2[j]) * t + (2 * p0[j] - 5 * p1[j] + 4 * p2[j] - p3[j]) * t2
                                        + (-p0[j] + 3 * p1[j] - 3 * p2[j] + p3[j]) * t3) for j in (0, 1)))
        return out

    @staticmethod
    def _resample(pts, step):
        seg, total = [], 0.0
        for i in range(len(pts)):
            a, b = pts[i], pts[(i + 1) % len(pts)]
            d = math.hypot(b[0] - a[0], b[1] - a[1])
            seg.append((a, b, total, d))
            total += d
        n = int(total // step)
        out, j = [], 0
        for k in range(n):
            s = k * total / n
            while seg[j][2] + seg[j][3] < s:
                j += 1
            a, b, s0, d = seg[j]
            f = (s - s0) / d if d else 0
            out.append((a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f))
        return out

    def nearest(self, x, y, hint=None, window=40):
        rng = range(self.n) if hint is None else (i % self.n for i in range(hint - window, hint + window + 1))
        best, bi = 1e18, 0
        for i in rng:
            px, py = self.pts[i]
            d = (px - x) ** 2 + (py - y) ** 2
            if d < best:
                best, bi = d, i
        return bi

    def lateral(self, i, x, y):
        px, py = self.pts[i]
        nx, ny = self.nrm[i]
        return (x - px) * nx + (y - py) * ny

    def at(self, i, lat=0.0):
        px, py = self.pts[i % self.n]
        nx, ny = self.nrm[i % self.n]
        return px + nx * lat, py + ny * lat

    def heading(self, i):
        tx, ty = self.tan[i % self.n]
        return math.atan2(ty, tx)


class Obstacle:
    def __init__(self, track, frac, lat, kind):
        self.i = int(frac * track.n) % track.n
        self.s = self.i * track.ds
        self.lat, self.kind = lat, kind
        self.x, self.y = track.at(self.i, lat)
        self.ang = track.heading(self.i)
        self.r = 9.0 if kind == "cone" else 0.0
        self.hw, self.hh = (17.0, 12.0) if kind == "box" else (0.0, 0.0)

    def corners(self):
        c, s = math.cos(self.ang), math.sin(self.ang)
        return [(self.x + dx * c - dy * s, self.y + dx * s + dy * c)
                for dx, dy in ((-self.hw, -self.hh), (self.hw, -self.hh), (self.hw, self.hh), (-self.hw, self.hh))]

    def closest(self, x, y):  # closest point of the obstacle to (x, y)
        if self.kind == "cone":
            d = math.hypot(x - self.x, y - self.y) or 1e-6
            return self.x + (x - self.x) / d * self.r, self.y + (y - self.y) / d * self.r
        c, s = math.cos(self.ang), math.sin(self.ang)
        dx, dy = x - self.x, y - self.y
        lx, ly = clamp(dx * c + dy * s, -self.hw, self.hw), clamp(-dx * s + dy * c, -self.hh, self.hh)
        return self.x + lx * c - ly * s, self.y + lx * s + ly * c


# ----------------------------------------------------------------- ray casts
def ray_seg(ox, oy, dx, dy, ax, ay, bx, by):
    ex, ey = bx - ax, by - ay
    den = dx * ey - dy * ex
    if abs(den) < 1e-9:
        return None
    t = ((ax - ox) * ey - (ay - oy) * ex) / den
    u = ((ax - ox) * dy - (ay - oy) * dx) / den
    return t if t >= 0 and 0 <= u <= 1 else None


def ray_circle(ox, oy, dx, dy, cx, cy, r):
    fx, fy = ox - cx, oy - cy
    b = fx * dx + fy * dy
    disc = b * b - (fx * fx + fy * fy - r * r)
    if disc < 0:
        return None
    t = -b - math.sqrt(disc)
    return t if t >= 0 else None


# =================================================================== battery
def li_ion_ocv(soc):
    """Cell open-circuit voltage for a state of charge 0..1 (same table as the firmware)."""
    V = [3.30, 3.45, 3.60, 3.68, 3.74, 3.79, 3.84, 3.90, 3.97, 4.06, 4.15, 4.20]
    P = [0, 5, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100]
    p = clamp(soc * 100, 0, 100)
    i = 1
    while i < len(P) - 1 and p > P[i]:
        i += 1
    return V[i - 1] + (p - P[i - 1]) / (P[i] - P[i - 1]) * (V[i] - V[i - 1])


class Battery:
    """2S Li-ion pack, 2 Ah, time-accelerated x10 so it runs down during a session."""
    CELLS, CAP_AH, R_INT, SPEEDUP = 2, 2.0, 0.18, 10.0

    def __init__(self):
        self.recharge()

    def recharge(self):
        self.soc, self.current = 1.0, 0.0
        self.voltage = self.CELLS * li_ion_ocv(1.0)

    def step(self, dt, load):  # load 0..1 = mean wheel effort
        self.current = 0.12 + 2.8 * load  # A: electronics + two motors
        self.soc = max(0.0, self.soc - self.current * dt * self.SPEEDUP / (self.CAP_AH * 3600))
        self.voltage = max(0.0, self.CELLS * li_ion_ocv(self.soc) - self.current * self.R_INT)

    def speed_factor(self):  # motor speed follows the voltage; flat below 3.0 V per cell
        if self.soc <= 0.0 or self.voltage < 3.0 * self.CELLS:
            return 0.0
        return self.voltage / (4.2 * self.CELLS)

    def percent(self):  # what the car's firmware would show (from the loaded voltage)
        v = self.voltage / self.CELLS
        V = [3.30, 3.45, 3.60, 3.68, 3.74, 3.79, 3.84, 3.90, 3.97, 4.06, 4.15, 4.20]
        P = [0, 5, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100]
        if v <= V[0]:
            return 0
        if v >= V[-1]:
            return 100
        i = 1
        while v > V[i]:
            i += 1
        return round(P[i - 1] + (v - V[i - 1]) / (V[i] - V[i - 1]) * (P[i] - P[i - 1]))


# ======================================================================= car
class Car:
    def __init__(self, name, colour, driver):
        self.name, self.colour, self.driver = name, colour, driver
        self.batt = Battery()
        self.reset(0, 0, 0, 0)

    def reset(self, x, y, heading, idx):
        self.x, self.y, self.h = x, y, heading
        self.vl = self.vr = 0.0
        self.cmd = (0.0, 0.0)
        self.idx = idx
        self.sonar = None
        self.sonar_rays = []
        self.hits, self.hit_cool = 0, 0.0
        self.s = idx * 1.0
        self.started, self.halfway = False, False
        self.laps, self.lap_times, self.last_cross = 0, [], 0.0
        self.finish_time = None
        self.progress = 0.0
        self.trail = deque(maxlen=90)

    @property
    def speed(self):
        return (self.vl + self.vr) / 2

    def physics(self, dt, track, obstacles, others, frozen):
        l, r = (0.0, 0.0) if frozen else self.cmd
        brake = getattr(self, "braking", False)
        k = self.batt.speed_factor() * V_MAX
        tau = MOTOR_TAU / 3 if brake else MOTOR_TAU
        a = 1 - math.exp(-dt / tau)
        self.vl += (clamp(l, -1, 1) * k - self.vl) * a
        self.vr += (clamp(r, -1, 1) * k - self.vr) * a
        self.batt.step(dt, (abs(l) + abs(r)) / 2 if not frozen else 0.0)
        w = clamp((self.vl - self.vr) / WHEEL_BASE, -YAW_MAX, YAW_MAX)  # left faster -> turn right
        self.h = wrap_angle(self.h + w * dt)
        v = self.speed
        self.x += math.cos(self.h) * v * dt
        self.y += math.sin(self.h) * v * dt
        self.hit_cool = max(0.0, self.hit_cool - dt)
        hit = False
        # walls
        self.idx = track.nearest(self.x, self.y, self.idx)
        d = track.lateral(self.idx, self.x, self.y)
        lim = track.width / 2 - CAR_R
        if abs(d) > lim:
            nx, ny = track.nrm[self.idx]
            push = (abs(d) - lim) * (1 if d > 0 else -1)
            self.x -= nx * push
            self.y -= ny * push
            hit = True
        # obstacles and the other car
        for ob in obstacles:
            if abs(ob.x - self.x) > 60 or abs(ob.y - self.y) > 60:
                continue
            cx, cy = ob.closest(self.x, self.y)
            dx, dy = self.x - cx, self.y - cy
            dist = math.hypot(dx, dy)
            if dist < CAR_R:
                if dist < 1e-6:
                    dx, dy, dist = math.cos(self.h + math.pi), math.sin(self.h + math.pi), 1.0
                self.x += dx / dist * (CAR_R - dist)
                self.y += dy / dist * (CAR_R - dist)
                hit = True
        for o in others:
            dx, dy = self.x - o.x, self.y - o.y
            dist = math.hypot(dx, dy)
            if 1e-6 < dist < 2 * CAR_R:
                p = (2 * CAR_R - dist) / 2
                self.x += dx / dist * p
                self.y += dy / dist * p
                o.x -= dx / dist * p
                o.y -= dy / dist * p
                hit = True
        if hit:
            self.vl *= -0.25
            self.vr *= -0.25
            if self.hit_cool == 0.0:
                self.hits += 1
                self.hit_cool = 0.6

    def sense(self, track, obstacles, others):
        """Sonar: nearest echo in a 15 degree cone ahead (3 rays), like an HC-SR04."""
        ox = self.x + math.cos(self.h) * CAR_L / 2
        oy = self.y + math.sin(self.h) * CAR_L / 2
        segs = []
        for k in range(-15, 80):
            i, j = (self.idx + k) % track.n, (self.idx + k + 1) % track.n
            segs.append((track.left[i], track.left[j]))
            segs.append((track.right[i], track.right[j]))
        near = [ob for ob in obstacles if (ob.x - ox) ** 2 + (ob.y - oy) ** 2 < (SONAR_MAX + 40) ** 2]
        best, rays = None, []
        for da in (-SONAR_FOV / 2, 0.0, SONAR_FOV / 2):
            dx, dy = math.cos(self.h + da), math.sin(self.h + da)
            t = SONAR_MAX + 1
            for (ax, ay), (bx, by) in segs:
                h = ray_seg(ox, oy, dx, dy, ax, ay, bx, by)
                if h is not None and h < t:
                    t = h
            for ob in near:
                if ob.kind == "cone":
                    h = ray_circle(ox, oy, dx, dy, ob.x, ob.y, ob.r)
                    if h is not None and h < t:
                        t = h
                else:
                    c = ob.corners()
                    for q in range(4):
                        h = ray_seg(ox, oy, dx, dy, *c[q], *c[(q + 1) % 4])
                        if h is not None and h < t:
                            t = h
            for o in others:
                h = ray_circle(ox, oy, dx, dy, o.x, o.y, CAR_R)
                if h is not None and h < t:
                    t = h
            rays.append((dx, dy, min(t, SONAR_MAX)))
            if t <= SONAR_MAX and (best is None or t < best):
                best = t
        self.sonar = None if best is None else max(2.0, best + random.uniform(-1, 1))
        self.sonar_rays = (ox, oy, rays)

    def update_progress(self, track, now):
        s = self.idx * track.ds
        L = track.length
        if self.s > 0.75 * L and s < 0.25 * L:  # crossed the start/finish line forwards
            if not self.started:
                self.started, self.last_cross = True, now
            elif self.halfway:
                self.laps += 1
                self.lap_times.append(now - self.last_cross)
                self.last_cross = now
                if self.laps >= LAPS and self.finish_time is None:
                    self.finish_time = now
            self.halfway = False
        elif self.s < 0.25 * L and s > 0.75 * L and self.started:  # backwards over the line
            self.halfway = False
        if 0.4 * L < s < 0.6 * L:
            self.halfway = True
        self.s = s
        self.progress = self.laps * L + (s if self.started else s - L)


# =================================================================== drivers
def mix(throttle, steer, limit=1.0):
    """The car firmware's arcade mixing: steer right -> left wheel faster."""
    l, r = throttle + steer * 0.7, throttle - steer * 0.7
    m = max(abs(l), abs(r), 1.0)
    return l / m * limit, r / m * limit


class AiDriver:
    label = "computer"

    def __init__(self, track, obstacles, skill=0.82):
        self.track, self.obstacles, self.skill = track, obstacles, skill

    def command(self, car):
        tr = self.track
        v = max(car.speed, 0.0)
        look = int((55 + 0.35 * v) / tr.ds)
        ti = car.idx + look
        lane = 0.0  # keep clear of the next obstacle within 1.7 m
        best = None
        for ob in self.obstacles:
            ahead = (ob.i - car.idx) % tr.n * tr.ds
            if 0 < ahead < 170 and (best is None or ahead < best[0]):
                best = (ahead, ob)
        if best:
            ob = best[1]
            lane = -math.copysign(36, ob.lat) if abs(ob.lat) > 5 else 36.0
        tx, ty = tr.at(ti, lane)
        err = wrap_angle(math.atan2(ty - car.y, tx - car.x) - car.h)
        steer = clamp(2.4 * err, -1, 1)
        bend = abs(wrap_angle(tr.heading(car.idx + 3 * look) - tr.heading(car.idx)))
        throttle = self.skill * (1 - min(0.55, bend * 0.55))
        if car.sonar is not None and car.sonar < 40:
            throttle *= 0.5
        return mix(throttle, steer)


class KeyDriver:
    def __init__(self, keys, label, limit=0.7):
        self.up, self.down, self.left, self.right = keys
        self.label, self.limit = label, limit

    def command(self, car):
        k = pygame.key.get_pressed()
        throttle = (1 if k[self.up] else 0) - (1 if k[self.down] else 0)
        steer = (1 if k[self.right] else 0) - (1 if k[self.left] else 0)
        return mix(throttle, steer, self.limit)


class ParkedDriver:
    label = "parked"

    def command(self, car):
        return 0.0, 0.0


class EspLink:
    """Reads the car's wheel output from an ESP32 on a serial port (own thread)."""
    STREAM = re.compile(r"^@M,(\d+),(-?\d+),(-?\d+),(\d+)")
    TEXT = re.compile(r"\[car\] left (FWD|REV|BRK|---) pwm\s+(\d+)\s+right (FWD|REV|BRK|---) pwm\s+(\d+)")

    def __init__(self, port):
        self.port, self.label = port, f"ESP32 {port}"
        self.ser, self.lock = None, threading.Lock()
        self.cmd, self.flags, self.mode = (0.0, 0.0, False), 0, None
        self.last_rx, self.rate, self._count, self._t0 = 0.0, 0, 0, time.time()
        self.status, self.log = "opening port", deque(maxlen=5)
        self.alive = True
        threading.Thread(target=self._run, daemon=True).start()

    def stop(self):
        self.alive = False
        try:
            self.ser and self.ser.close()
        except Exception:
            pass

    def _open(self):
        s = serial.Serial()
        s.port, s.baudrate, s.timeout = self.port, 115200, 0.2
        s.dtr = s.rts = False  # do not reset the ESP32 when the port opens
        s.open()
        return s

    def _send(self, text):
        with self.lock:
            if self.ser and self.ser.is_open:
                self.ser.write((text + "\n").encode())

    def _run(self):
        while self.alive:
            try:
                self.ser = self._open()
                self.status = "port open, waiting for the car"
                self._send("sim 1")
                ka = time.time()
                while self.alive:
                    raw = self.ser.readline()
                    if raw:
                        self._line(raw.decode("utf-8", "replace").strip())
                    if time.time() - ka > 2:  # keep the stream on (also after an ESP32 reset)
                        self._send("sim 1")
                        ka = time.time()
            except Exception as e:  # unplugged, busy, ...
                self.status = f"port problem: {e}"[:80]
                try:
                    self.ser and self.ser.close()
                except Exception:
                    pass
                self.ser = None
                if self.alive:
                    time.sleep(2)

    def _line(self, line):
        m = self.STREAM.match(line)
        if m:
            f = int(m[4])
            self.cmd = (int(m[2]) / 1000, int(m[3]) / 1000, bool(f & 4))
            self.flags, self.mode, self.last_rx = f, "stream", time.time()
            self._count += 1
            if time.time() - self._t0 >= 1:
                self.rate, self._count, self._t0 = self._count, 0, time.time()
            return
        m = self.TEXT.search(line)
        if m and self.mode != "stream":  # sketches without the stream: their status line
            def wheel(d, pwm):
                if d in ("---", "BRK"):
                    return 0.0
                f = clamp((int(pwm) - 90) / 165, 0, 1)  # undo MIN_DUTY 90 .. 255
                return f if d == "FWD" else -f
            self.cmd = (wheel(m[1], m[2]), wheel(m[3], m[4]), m[1] == "BRK" or m[3] == "BRK")
            self.mode, self.last_rx = "text", time.time()
        if line and not line.startswith("@"):
            self.log.append(line[:90])

    def send_sensors(self, battery_mv, sonar_cm):
        if self.mode == "stream":
            self._send(f"@B,{int(battery_mv)}")
            self._send(f"@D,{-1 if sonar_cm is None else int(sonar_cm)}")

    def command(self, car):
        car.braking = False
        if self.mode is None:
            car.status = self.status
            return 0.0, 0.0
        if self.mode == "stream" and time.time() - self.last_rx > 0.5:
            car.status = "no data from the ESP32"
            return 0.0, 0.0
        l, r, brk = self.cmd
        car.braking = brk
        if self.mode == "text":
            car.status = "ESP32 status lines (no stream)"
        else:
            f = self.flags
            car.status = ("FAILSAFE" if f & 2 else "CENTRE STICKS" if f & 16 else "ARMED" if f & 1
                          else "disarmed" if f & 8 else "phone not connected") + f"  {self.rate}/s"
        return l, r


def all_ports():  # ESP32-looking ports first
    if serial is None:
        return []
    esp = find_esp_ports()
    return esp + [p.device for p in serial.tools.list_ports.comports() if p.device not in esp]


def window_icon():
    """Small icon for the window title bar: a blue car crossing a chequered line."""
    ic = pygame.Surface((64, 64), pygame.SRCALPHA)
    pygame.draw.rect(ic, (11, 15, 20), (0, 0, 64, 64), border_radius=14)
    for r in range(6):
        for c in range(2):
            pygame.draw.rect(ic, (235, 235, 235) if (r + c) % 2 else (25, 25, 25), (40 + c * 6, 8 + r * 8, 6, 8))
    pygame.draw.rect(ic, (30, 136, 229), (8, 22, 36, 20), border_radius=6)
    pygame.draw.rect(ic, (20, 30, 40), (30, 26, 7, 12), border_radius=2)
    return ic


def find_esp_ports():
    if serial is None:
        return []
    found = []
    for p in serial.tools.list_ports.comports():
        text = f"{p.description} {p.manufacturer or ''}".lower()
        if p.vid in (0x10C4, 0x1A86, 0x0403, 0x303A) or any(k in text for k in ("cp210", "ch340", "ch910", "usb serial", "uart")):
            found.append(p.device)
    return found


# =================================================================== update
class Updater:
    """In-app update of ESP32-Car-Sim.exe from the repo's car-sim-latest release.
    A running .exe cannot be overwritten on Windows, but it can be renamed: the new
    one is downloaded next to it, the running one becomes .old, the new one takes
    its name and is started; the .old copy is deleted on the next start."""

    def __init__(self):
        self.exe = sys.executable if getattr(sys, "frozen", False) else None
        self.state, self.text, self.latest, self.url, self.size = "idle", "", None, None, 0
        self.button = None  # where the button is on screen
        if self.exe:
            threading.Thread(target=self._cleanup, daemon=True).start()
            self.check()

    def _cleanup(self):
        old = self.exe + ".old"
        for _ in range(10):  # the previous version may still be closing
            if not os.path.exists(old):
                return
            try:
                os.remove(old)
                return
            except OSError:
                time.sleep(1)

    def check(self):
        if self.exe and self.state not in ("checking", "downloading", "restart"):
            self.state, self.text = "checking", "Checking for updates..."
            threading.Thread(target=self._check, daemon=True).start()

    def _check(self):
        try:
            req = urllib.request.Request(RELEASE_API, headers={"Accept": "application/vnd.github+json", "User-Agent": "ESP32-Car-Sim"})
            with urllib.request.urlopen(req, timeout=10) as r:
                rel = json.load(r)
            body = rel.get("body") or ""
            m = re.search(r"build:\s*(\d+)", body) or re.search(r"build (\d+)", body)
            exe = next((a for a in rel.get("assets", []) if a["name"].lower().endswith(".exe")), None)
            if not m or not exe:
                raise ValueError("no app in the release")
            self.latest, self.url, self.size = int(m[1]), exe["browser_download_url"], exe["size"]
            if self.latest > BUILD:
                self.state, self.text = "available", f"Update to build {self.latest} ({self.size / 1e6:.0f} MB)  - U"
            else:
                self.state, self.text = "latest", f"Build {BUILD}: up to date"
        except Exception:
            self.state, self.text = "error", "Update check failed (internet?) - click to retry"

    def install(self):
        if self.state == "available":
            self.state, self.text = "downloading", "Downloading 0%"
            threading.Thread(target=self._install, daemon=True).start()

    def _install(self):
        new, old = self.exe + ".new", self.exe + ".old"
        try:
            req = urllib.request.Request(self.url, headers={"User-Agent": "ESP32-Car-Sim"})
            with urllib.request.urlopen(req, timeout=30) as r, open(new, "wb") as f:
                total, done = int(r.headers.get("Content-Length") or self.size or 0), 0
                while True:
                    chunk = r.read(256 * 1024)
                    if not chunk:
                        break
                    f.write(chunk)
                    done += len(chunk)
                    if total:
                        self.text = f"Downloading {done * 100 // total}%"
            if total and os.path.getsize(new) != total:
                raise IOError("download incomplete")
            if os.path.exists(old):
                os.remove(old)
            os.rename(self.exe, old)  # allowed while it runs
            os.rename(new, self.exe)
            env = {k: v for k, v in os.environ.items() if not k.startswith("_PYI") and k != "_MEIPASS2"}
            env["PYINSTALLER_RESET_ENVIRONMENT"] = "1"  # start as a fresh app, not a child of this one
            subprocess.Popen([self.exe] + sys.argv[1:], env=env, close_fds=True)
            self.state, self.text = "restart", "Restarting..."
        except Exception as e:
            self.state, self.text = "error", f"Update failed: {e}"[:70]
            try:
                if os.path.exists(new):
                    os.remove(new)
                if not os.path.exists(self.exe) and os.path.exists(old):
                    os.rename(old, self.exe)  # put the working version back
            except OSError:
                pass

    def click(self):
        if self.state == "available":
            self.install()
        elif self.state in ("latest", "error"):
            self.check()


# ===================================================================== race
class Race:
    def __init__(self, track, obstacles, cars):
        self.track, self.obstacles, self.cars = track, obstacles, cars
        self.restart()

    def restart(self):
        tr = self.track
        i = tr.n - int(45 / tr.ds)  # grid 45 cm behind the line, side by side
        h = tr.heading(i)
        for k, car in enumerate(self.cars):
            x, y = tr.at(i - k * 6, 28 if k == 0 else -28)
            car.reset(x, y, h, i)
            car.batt.recharge()
            car.s = i * tr.ds
        self.t, self.paused, self.state, self.winner = 0.0, False, "countdown", None

    def step(self, dt):
        if self.paused:
            return
        self.t += dt
        if self.state == "countdown" and self.t >= 3.0:
            self.state, self.t = "racing", 0.0
        frozen = self.state == "countdown"
        for car in self.cars:
            car.cmd = car.driver.command(car)
        steps = max(1, int(round(dt / PHYS_DT)))
        for _ in range(steps):
            for car in self.cars:
                car.physics(dt / steps, self.track, self.obstacles, [c for c in self.cars if c is not car], frozen)
        for car in self.cars:
            car.trail.append((car.x, car.y))
            if not frozen:
                car.update_progress(self.track, self.t)
                if car.finish_time is not None and self.winner is None:
                    self.winner = car

    def positions(self):
        return sorted(self.cars, key=lambda c: (c.finish_time if c.finish_time is not None else 1e9, -c.progress))


# =================================================================== drawing
class View:
    def __init__(self, screen, track, area):
        self.screen, self.track = screen, track
        xs = [p[0] for p in track.left + track.right]
        ys = [p[1] for p in track.left + track.right]
        x0, y0, x1, y1 = min(xs) - 40, min(ys) - 40, max(xs) + 40, max(ys) + 40
        ax, ay, aw, ah = area
        self.k = min(aw / (x1 - x0), ah / (y1 - y0))
        self.ox = ax + (aw - (x1 - x0) * self.k) / 2 - x0 * self.k
        self.oy = ay + (ah - (y1 - y0) * self.k) / 2 - y0 * self.k
        self.area = area
        self.font = pygame.font.SysFont("segoeui,arial,dejavusans", 15)
        self.bold = pygame.font.SysFont("segoeui,arial,dejavusans", 16, bold=True)
        self.big = pygame.font.SysFont("segoeui,arial,dejavusans", 54, bold=True)
        self.small = pygame.font.SysFont("consolas,dejavusansmono,monospace", 12)
        self.bg = None
        self.sprites = {}

    def p(self, x, y):
        return (self.ox + x * self.k, self.oy + y * self.k)

    def build_background(self, obstacles):
        ax, ay, aw, ah = self.area
        bg = pygame.Surface(self.screen.get_size())
        bg.fill(PANEL)
        pygame.draw.rect(bg, GRASS, (ax, ay, aw, ah))
        for x in range(int(ax), int(ax + aw), 40):  # mowing stripes
            pygame.draw.rect(bg, GRASS2, (x, ay, 20, ah))
        tr = self.track
        for i in range(tr.n):  # asphalt as quads
            j = (i + 1) % tr.n
            pygame.draw.polygon(bg, ASPHALT, [self.p(*tr.left[i]), self.p(*tr.left[j]), self.p(*tr.right[j]), self.p(*tr.right[i])])
        for edge in (tr.left, tr.right):  # kerbs
            for i in range(tr.n):
                j = (i + 1) % tr.n
                pygame.draw.line(bg, KERB_R if (i // 3) % 2 else KERB_W, self.p(*edge[i]), self.p(*edge[j]), max(2, int(5 * self.k)))
        sq = 10  # chequered start/finish line at index 0
        for row in range(int(TRACK_W // sq)):
            for col in range(2):
                lat = -TRACK_W / 2 + row * sq
                x0, y0 = tr.at(0, lat)
                tx, ty = tr.tan[0]
                nx, ny = tr.nrm[0]
                a = (x0 + tx * col * sq, y0 + ty * col * sq)
                pts = [a, (a[0] + tx * sq, a[1] + ty * sq), (a[0] + tx * sq + nx * sq, a[1] + ty * sq + ny * sq), (a[0] + nx * sq, a[1] + ny * sq)]
                pygame.draw.polygon(bg, (240, 240, 240) if (row + col) % 2 else (20, 20, 20), [self.p(*q) for q in pts])
        for ob in obstacles:
            if ob.kind == "cone":
                c = self.p(ob.x, ob.y)
                pygame.draw.circle(bg, (255, 120, 0), c, max(4, ob.r * self.k))
                pygame.draw.circle(bg, (255, 255, 255), c, max(2, ob.r * self.k * 0.55), max(1, int(2 * self.k)))
                pygame.draw.circle(bg, (255, 140, 20), c, max(1, ob.r * self.k * 0.25))
            else:
                pts = [self.p(*q) for q in ob.corners()]
                pygame.draw.polygon(bg, (150, 104, 60), pts)
                pygame.draw.polygon(bg, (96, 64, 34), pts, 2)
                pygame.draw.line(bg, (96, 64, 34), pts[0], pts[2], 1)
                pygame.draw.line(bg, (96, 64, 34), pts[1], pts[3], 1)
        title = self.big.render("ESP32 GP", True, (255, 255, 255))
        title.set_alpha(40)
        cx, cy = self.p(*self._infield())
        bg.blit(title, title.get_rect(center=(cx, cy)))
        self.bg = bg

    def _infield(self):
        xs = [p[0] for p in self.track.pts]
        ys = [p[1] for p in self.track.pts]
        return (min(xs) + max(xs)) / 2 + 60, (min(ys) + max(ys)) / 2 + 60

    def car_sprite(self, colour, number):
        key = (colour, number)
        if key not in self.sprites:
            s = 4  # draw big, scale down when rotating
            w, h = int(CAR_L * s), int(CAR_W * s)
            surf = pygame.Surface((w, h), pygame.SRCALPHA)
            for wx in (0.12, 0.66):  # wheels
                for wy in (0.0, 0.82):
                    pygame.draw.rect(surf, (15, 15, 15), (w * wx, h * wy, w * 0.22, h * 0.18), border_radius=4)
            pygame.draw.rect(surf, colour, (w * 0.05, h * 0.14, w * 0.9, h * 0.72), border_radius=14)
            pygame.draw.rect(surf, (20, 30, 40), (w * 0.52, h * 0.24, w * 0.18, h * 0.52), border_radius=6)  # windscreen
            pygame.draw.rect(surf, (255, 240, 170), (w * 0.88, h * 0.2, w * 0.07, h * 0.14))  # lights
            pygame.draw.rect(surf, (255, 240, 170), (w * 0.88, h * 0.66, w * 0.07, h * 0.14))
            n = pygame.font.SysFont("arial", int(h * 0.5), bold=True).render(str(number), True, (255, 255, 255))
            surf.blit(pygame.transform.rotate(n, -90), n.get_rect(center=(w * 0.3, h * 0.5)).move(0, 0))
            self.sprites[key] = surf
        return self.sprites[key]

    def draw(self, race, show_beams, links_text, upd=None):
        scr = self.screen
        scr.blit(self.bg, (0, 0))
        for n, car in enumerate(race.cars):
            for k, (x, y) in enumerate(list(car.trail)[::3]):  # faint trail
                pygame.draw.circle(scr, car.colour, self.p(x, y), 1)
            if show_beams and car.sonar_rays:
                ox, oy, rays = car.sonar_rays
                beam = pygame.Surface(scr.get_size(), pygame.SRCALPHA)
                pts = [self.p(ox, oy)] + [self.p(ox + dx * t, oy + dy * t) for dx, dy, t in rays]
                col = BAD if car.sonar is not None and car.sonar < 40 else WARN if car.sonar is not None and car.sonar < 120 else ACCENT
                pygame.draw.polygon(beam, (*col, 55), pts)
                scr.blit(beam, (0, 0))
            spr = self.car_sprite(car.colour, n + 1)
            img = pygame.transform.rotozoom(spr, -math.degrees(car.h), self.k / 4)
            scr.blit(img, img.get_rect(center=self.p(car.x, car.y)))
        self.draw_panel(race, links_text, upd)
        ax, ay, aw, ah = self.area
        if race.state == "countdown":
            left = 3 - int(race.t)
            box = pygame.Rect(0, 0, 260, 90)
            box.center = (ax + aw / 2, ay + ah / 2)
            pygame.draw.rect(scr, (10, 10, 10), box, border_radius=16)
            for i in range(3):
                on = i < 3 - left + 1
                pygame.draw.circle(scr, BAD if on else (60, 20, 20), (box.x + 55 + i * 75, box.centery), 26)
        elif race.state == "racing" and race.t < 1.0:
            self.banner("GO!", OK)
        if race.winner is not None:
            self.banner(f"{race.winner.name} wins!", race.winner.colour)
        if race.paused:
            self.banner("PAUSED  (P)", WARN)

    def banner(self, text, colour):
        ax, ay, aw, ah = self.area
        img = self.big.render(text, True, colour)
        r = img.get_rect(center=(ax + aw / 2, ay + 60))
        bg = r.inflate(40, 16)
        pygame.draw.rect(self.screen, (10, 14, 20), bg, border_radius=14)
        self.screen.blit(img, r)

    def text(self, s, pos, font=None, colour=TEXT):
        self.screen.blit((font or self.font).render(s, True, colour), pos)

    def bar(self, x, y, w, h, frac, colour, centred=False):
        pygame.draw.rect(self.screen, PANEL2, (x, y, w, h), border_radius=4)
        if centred:
            mid = x + w / 2
            fw = w / 2 * clamp(abs(frac), 0, 1)
            pygame.draw.rect(self.screen, colour, (mid if frac >= 0 else mid - fw, y, fw, h), border_radius=4)
            pygame.draw.line(self.screen, MUTED, (mid, y), (mid, y + h))
        else:
            pygame.draw.rect(self.screen, colour, (x, y, w * clamp(frac, 0, 1), h), border_radius=4)

    def draw_panel(self, race, links_text, upd=None):
        W, H = self.screen.get_size()
        x0 = self.area[0] + self.area[2] + 10
        pw = W - x0 - 10
        self.text("ESP32 GP", (x0, 10), self.bold, ACCENT)
        state = {"countdown": "Get ready...", "racing": f"Race  {race.t:6.1f} s", }.get(race.state, "")
        self.text(f"{state}    {LAPS} laps", (x0 + 90, 11), self.font, MUTED)
        order = race.positions()
        y = 40
        for car in race.cars:
            pos = order.index(car) + 1
            card = pygame.Rect(x0, y, pw, 236)
            pygame.draw.rect(self.screen, PANEL2, card, border_radius=12)
            pygame.draw.rect(self.screen, car.colour, (x0, y, 6, 236), border_radius=3)
            self.text(f"P{pos}  {car.name}", (x0 + 14, y + 8), self.bold)
            self.text(car.driver.label, (x0 + 14, y + 30), self.font, MUTED)
            st = getattr(car, "status", "")
            col = OK if st.startswith("ARMED") else BAD if "FAILSAFE" in st or "no data" in st or "problem" in st else WARN if st else MUTED
            self.text(st, (x0 + 14, y + 49), self.font, col)
            lap = min(car.laps + (1 if car.started else 0), LAPS) if car.finish_time is None else LAPS
            best = min(car.lap_times) if car.lap_times else None
            last = car.lap_times[-1] if car.lap_times else None
            self.text(f"Lap {lap}/{LAPS}    last {last:.2f}s" if last else f"Lap {lap}/{LAPS}", (x0 + 14, y + 72))
            self.text(f"best {best:.2f}s" if best else "best -", (x0 + 200, y + 72), self.font, MUTED)
            if car.finish_time is not None:
                self.text(f"Finished  {car.finish_time:.2f}s", (x0 + 14, y + 92), self.font, OK)
            else:
                self.text(f"Speed {abs(car.speed) * 0.036:4.1f} km/h    hits {car.hits}", (x0 + 14, y + 92))
            self.text("L", (x0 + 14, y + 116), self.font, MUTED)
            self.bar(x0 + 30, y + 118, pw - 44, 12, car.cmd[0], OK if car.cmd[0] >= 0 else WARN, centred=True)
            self.text("R", (x0 + 14, y + 134), self.font, MUTED)
            self.bar(x0 + 30, y + 136, pw - 44, 12, car.cmd[1], OK if car.cmd[1] >= 0 else WARN, centred=True)
            b = car.batt
            pct = b.percent()
            self.text(f"Battery {b.voltage:4.2f} V  {pct}%   {b.current:3.1f} A", (x0 + 14, y + 156))
            self.bar(x0 + 14, y + 178, pw - 28, 10, pct / 100, OK if pct > 40 else WARN if pct > 15 else BAD)
            son = "-" if car.sonar is None else f"{car.sonar:.0f} cm"
            scol = TEXT if car.sonar is None or car.sonar > 120 else WARN if car.sonar > 40 else BAD
            self.text(f"Sonar  {son}", (x0 + 14, y + 196), self.font, scol)
            self.bar(x0 + 130, y + 201, pw - 144, 10, 1 - (car.sonar or SONAR_MAX) / SONAR_MAX, scol)
            y += 246
        for line in links_text:
            self.text(line, (x0, y), self.small, MUTED)
            y += 15
        if upd is not None and upd.exe:  # Windows app: update button
            r = pygame.Rect(x0, H - 78, pw, 28)
            hot = upd.state == "available"
            pygame.draw.rect(self.screen, ACCENT if hot else PANEL2, r, border_radius=8)
            label = upd.text or f"Build {BUILD}"
            img = self.font.render(label, True, (8, 20, 32) if hot else MUTED)
            self.screen.blit(img, img.get_rect(center=r.center))
            upd.button = r
        help_lines = ["R restart  P pause  B recharge  S beams  C car 1 port", "1/2/3 car 2: computer/WASD/parked  U update  Esc"]
        for i, h in enumerate(help_lines):
            self.text(h, (x0, H - 40 + i * 16), self.small, MUTED)


# ===================================================================== main
def main():
    ap = argparse.ArgumentParser(description="Top-down race simulator driven by the ESP32 car (see the top of this file).")
    ap.add_argument("--port", help="serial port of the ESP32 for car 1 (default: find it)")
    ap.add_argument("--port2", help="serial port of a second ESP32 for car 2")
    ap.add_argument("--car2", choices=["ai", "keys", "off"], default="ai", help="car 2 driver (default: computer)")
    ap.add_argument("--no-serial", action="store_true", help="no ESP32: drive car 1 with the arrow keys")
    ap.add_argument("--list", action="store_true", help="list serial ports and exit")
    ap.add_argument("--size", default="1280x780", help="window size, e.g. 1600x900")
    ap.add_argument("--frames", type=int, default=0, help=argparse.SUPPRESS)  # self-test: run N frames, then exit
    ap.add_argument("--shot", help=argparse.SUPPRESS)                       # self-test: save a screenshot at the end
    args = ap.parse_args()

    if args.list:
        if serial is None:
            sys.exit("pyserial is missing:  pip install pyserial")
        for p in serial.tools.list_ports.comports():
            print(f"{p.device:12} {p.description}")
        return

    pygame.init()
    W, H = (int(v) for v in args.size.lower().split("x"))
    screen = pygame.display.set_mode((W, H))
    pygame.display.set_caption("ESP32 GP - car simulator")
    pygame.display.set_icon(window_icon())
    track = Track(TRACK_POINTS, TRACK_W)
    obstacles = [Obstacle(track, *o) for o in OBSTACLES]
    view = View(screen, track, (0, 0, W - 340, H))
    view.build_background(obstacles)

    links, notes = [], []
    port = None
    if not args.no_serial:
        if serial is None:
            notes.append("pyserial missing: pip install pyserial")
        else:
            port = args.port or next(iter(find_esp_ports()), None)
            if port is None:
                notes.append("No ESP32 found yet: car 1 on the arrow keys.")
                notes.append("Plug it in (found automatically) or press C.")
    if port:
        d1 = EspLink(port)
        links.append(d1)
    else:
        d1 = KeyDriver((pygame.K_UP, pygame.K_DOWN, pygame.K_LEFT, pygame.K_RIGHT), "arrow keys")
    ai = AiDriver(track, obstacles)
    wasd = KeyDriver((pygame.K_w, pygame.K_s, pygame.K_a, pygame.K_d), "W A S D keys")
    if args.port2 and serial is not None:
        d2 = EspLink(args.port2)
        links.append(d2)
    else:
        d2 = {"ai": ai, "keys": wasd, "off": ParkedDriver()}[args.car2]
    arrows = d1 if isinstance(d1, KeyDriver) else KeyDriver((pygame.K_UP, pygame.K_DOWN, pygame.K_LEFT, pygame.K_RIGHT), "arrow keys")
    if args.frames and not port:  # self-test without hardware: both cars on the computer
        d1 = AiDriver(track, obstacles, skill=0.9)
    cars = [Car("Car 1", CAR_COLOURS[0], d1), Car("Car 2", CAR_COLOURS[1], d2)]
    race = Race(track, obstacles, cars)
    # without --port: keep looking for an ESP32 until one is plugged in
    auto_scan = port is None and not args.no_serial and serial is not None and not args.frames
    next_scan = 0.0

    def set_car1(source):  # a port name, or "keys"
        old = cars[0].driver
        if isinstance(old, EspLink):
            old.stop()
            links.remove(old)
        notes.clear()
        if source == "keys":
            cars[0].driver, cars[0].status = arrows, ""
        else:
            lk = EspLink(source)
            links.insert(0, lk)
            cars[0].driver = lk

    upd = Updater()
    clock = pygame.time.Clock()
    show_beams, frame, next_sense, next_send = True, 0, 0.0, 0.0
    running = True
    while running:
        dt = 1 / 60 if args.frames and not port else min(clock.tick(60) / 1000, 0.05)  # real time with an ESP32
        for ev in pygame.event.get():
            if ev.type == pygame.QUIT:
                running = False
            elif ev.type == pygame.MOUSEBUTTONDOWN and ev.button == 1 and upd.button and upd.button.collidepoint(ev.pos):
                upd.click()
            elif ev.type == pygame.KEYDOWN:
                if ev.key == pygame.K_u:
                    upd.click()
                elif ev.key == pygame.K_ESCAPE:
                    running = False
                elif ev.key == pygame.K_r:
                    race.restart()
                elif ev.key == pygame.K_p:
                    race.paused = not race.paused
                elif ev.key == pygame.K_b:
                    for c in cars:
                        c.batt.recharge()
                elif ev.key == pygame.K_s:
                    show_beams = not show_beams
                elif ev.key == pygame.K_c:  # car 1: next serial port, then the arrow keys
                    choices = [p for p in all_ports() if p != args.port2] + ["keys"]
                    cur = cars[0].driver.port if isinstance(cars[0].driver, EspLink) else "keys"
                    set_car1(choices[(choices.index(cur) + 1) % len(choices)] if cur in choices else choices[0])
                    auto_scan = False
                elif ev.key in (pygame.K_1, pygame.K_2, pygame.K_3) and not args.port2:
                    cars[1].driver = {pygame.K_1: ai, pygame.K_2: wasd, pygame.K_3: ParkedDriver()}[ev.key]
        if auto_scan and time.time() >= next_scan:  # ESP32 plugged in after start-up
            next_scan = time.time() + 3
            found = find_esp_ports()
            if found:
                set_car1(found[0])
                auto_scan = False
        race.step(dt)
        now = race.t if args.frames and not port else time.time()
        if now >= next_sense or now < next_sense - 1:  # sonar 15 times a second
            next_sense = now + 1 / 15
            for c in cars:
                c.sense(track, obstacles, [o for o in cars if o is not c])
        if now >= next_send or now < next_send - 1:  # car 1's battery + sonar back to the ESP32, 10 per second
            next_send = now + 0.1
            for c in cars:
                if isinstance(c.driver, EspLink):
                    c.driver.send_sensors(c.batt.voltage * 1000, c.sonar)
        lines = list(notes)
        for lk in links:
            lines.append(f"{lk.label}: {lk.status if lk.mode is None else lk.mode}")
            lines += ["  " + s for s in list(lk.log)[-3:]]
        view.draw(race, show_beams, lines, upd)
        if upd.state == "restart":  # the new version has started
            running = False
        pygame.display.flip()
        frame += 1
        if args.frames and frame >= args.frames:
            running = False
    if args.shot:
        pygame.image.save(screen, args.shot)
    if args.frames:
        for c in cars:
            print(f"{c.name}: laps {c.laps}, lap times {[round(t, 2) for t in c.lap_times]}, hits {c.hits}, "
                  f"battery {c.batt.voltage:.2f} V {c.batt.percent()}%, sonar {c.sonar}")
    pygame.quit()


if __name__ == "__main__":
    main()
