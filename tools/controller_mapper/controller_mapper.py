#!/usr/bin/env python3
"""
ESP32 Car - Controller Mapper
=============================

Live view, input isolation, mapping and calibration for the gamepad that
drives the ESP32 car (firmware/BT_Car_Drive_BP32).

The app talks to the car's ESP32 over its USB serial port, so it sees exactly
what the car sees from the pad (Bluepad32 values). With it you can:

  * watch both hall-effect sticks, both pressure triggers and every button live
  * isolate inputs: the last input that moved or was pressed is named and
    flashed on the drawing, with a history list, plus the raw HID report bytes
    with the exact bits that changed
  * map the car functions (steer, forward, reverse, arm, stop, speed +/-) by
    picking from a list or by pressing the control ("Learn")
  * calibrate centre / min / max of the sticks and triggers
  * send the mapping to the car, save it in the car's flash, and watch the real
    PWM the car puts on each wheel - plus a preview of what the mapping will do

Requirements : Python 3.8+ with tkinter, and pyserial   (pip install pyserial)
Run          : python controller_mapper.py              pick the port, Connect
               python controller_mapper.py --demo       simulated car, no hardware
               python controller_mapper.py --selftest   automatic check (uses the demo)

Close the Arduino Serial Monitor first: only one program can use the port.
"""

import argparse
import json
import math
import queue
import random
import struct
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass, field

try:  # GUI parts; the logic below also works without Tk (used by the tests)
    import tkinter as tk
    from tkinter import filedialog, messagebox, ttk
except ImportError:  # pragma: no cover
    tk = None

try:
    import serial
    import serial.tools.list_ports
except ImportError:  # pragma: no cover
    serial = None

APP_TITLE = "ESP32 Car - Controller Mapper"
BAUD = 115200
PROTOCOL_VERSION = 1

# --------------------------------------------------------------------------
# Inputs, as Bluepad32 4.1.0 reports them (same names as the firmware)
# --------------------------------------------------------------------------
AXES = ["LX", "LY", "RX", "RY", "LT", "RT"]
STICK_AXES = AXES[:4]
TRIGGER_AXES = AXES[4:]
BUTTONS = ["A", "B", "X", "Y", "LB", "RB", "L2", "R2", "L3", "R3",
           "HOME", "VIEW", "MENU", "SHARE", "DUP", "DDOWN", "DLEFT", "DRIGHT"]
BUTTON_BITS = {  # name -> (Pad field, bit mask)   (uni_gamepad.h, Bluepad32 4.1.0)
    "A": ("buttons", 0x001), "B": ("buttons", 0x002), "X": ("buttons", 0x004), "Y": ("buttons", 0x008),
    "LB": ("buttons", 0x010), "RB": ("buttons", 0x020), "L2": ("buttons", 0x040), "R2": ("buttons", 0x080),
    "L3": ("buttons", 0x100), "R3": ("buttons", 0x200),
    "HOME": ("misc", 0x01), "VIEW": ("misc", 0x02), "MENU": ("misc", 0x04), "SHARE": ("misc", 0x08),
    "DUP": ("dpad", 0x01), "DDOWN": ("dpad", 0x02), "DRIGHT": ("dpad", 0x04), "DLEFT": ("dpad", 0x08),
}
NICE = {
    "LX": "Left stick X", "LY": "Left stick Y", "RX": "Right stick X", "RY": "Right stick Y",
    "LT": "LT (left trigger)", "RT": "RT (right trigger)",
    "LB": "LB", "RB": "RB", "L2": "L2 (LT click)", "R2": "R2 (RT click)", "L3": "L3 (left stick click)",
    "R3": "R3 (right stick click)", "HOME": "Home (Xbox)", "VIEW": "View", "MENU": "Menu", "SHARE": "Share",
    "DUP": "D-pad up", "DDOWN": "D-pad down", "DLEFT": "D-pad left", "DRIGHT": "D-pad right",
}

# Firmware constants mirrored for the preview (BT_Car_Drive_BP32.ino)
TURN_GAIN = 0.7
MIN_DUTY = 90
PWM_MAX = 255
DEFAULT_CAL = {"LX": (-512, 0, 511), "LY": (-512, 0, 511), "RX": (-512, 0, 511), "RY": (-512, 0, 511),
               "LT": (0, 0, 1023), "RT": (0, 0, 1023)}

# Car functions the app can map: key, title, kind, Learn prompt
FUNCTIONS = [
    ("steer", "Steering", "axis", "Push your STEERING control fully to the RIGHT, then let go"),
    ("fwd", "Forward (throttle)", "axis", "Push / squeeze your FORWARD control all the way, then let go"),
    ("rev", "Reverse", "axis", "Push / squeeze your REVERSE control all the way, then let go"),
    ("arm", "Arm", "button", "Press the button that should ARM the motors"),
    ("stop", "Stop + disarm", "button", "Press the button that should STOP the car"),
    ("spd_up", "Speed limit +", "button", "Press the button for SPEED LIMIT UP"),
    ("spd_down", "Speed limit -", "button", "Press the button for SPEED LIMIT DOWN"),
]
FUNC_TAGS = {"steer": "STEER", "fwd": "FWD", "rev": "REV", "arm": "ARM", "stop": "STOP",
             "spd_up": "SPD+", "spd_down": "SPD-"}


# --------------------------------------------------------------------------
# Data
# --------------------------------------------------------------------------
@dataclass
class Pad:
    """One @PAD frame: raw Bluepad32 values."""
    seq: int = 0
    lx: int = 0
    ly: int = 0
    rx: int = 0
    ry: int = 0
    lt: int = 0
    rt: int = 0
    dpad: int = 0
    buttons: int = 0
    misc: int = 0

    def raw(self, axis):
        return getattr(self, axis.lower()) if axis in AXES else 0

    def is_down(self, button):
        if button not in BUTTON_BITS:
            return False
        fld, mask = BUTTON_BITS[button]
        return bool(getattr(self, fld) & mask)

    def pressed(self):
        return {b for b in BUTTONS if self.is_down(b)}


@dataclass
class CarState:
    """One @CAR frame."""
    armed: int = 0
    failsafe: int = 0
    need_release: int = 0
    dir_l: int = 0
    duty_l: int = 0
    dir_r: int = 0
    duty_r: int = 0
    limit: int = 50
    pad_connected: int = 0
    ms_since_data: int = 0


SIMPLE_KEYS = ("steer", "fwd", "rev", "steer_inv", "fwd_inv", "rev_inv",
               "arm", "stop", "spd_up", "spd_down", "dz_stick", "dz_trig")
INT_KEYS = ("steer_inv", "fwd_inv", "rev_inv", "dz_stick", "dz_trig")


@dataclass
class CarMap:
    """Mirror of the firmware's CarMap (names instead of numbers)."""
    steer: str = "LX"
    fwd: str = "RT"
    rev: str = "LT"
    steer_inv: int = 0
    fwd_inv: int = 0
    rev_inv: int = 0
    arm: str = "MENU"
    stop: str = "B"
    spd_up: str = "DUP"
    spd_down: str = "DDOWN"
    dz_stick: int = 12
    dz_trig: int = 3
    cal: dict = field(default_factory=lambda: dict(DEFAULT_CAL))

    def copy(self):
        return CarMap(**{k: getattr(self, k) for k in SIMPLE_KEYS}, cal=dict(self.cal))

    def to_dict(self):
        d = {k: getattr(self, k) for k in SIMPLE_KEYS}
        d["cal"] = {ax: list(self.cal[ax]) for ax in AXES}
        return d

    @classmethod
    def from_dict(cls, d):
        m = cls()
        for k in SIMPLE_KEYS:
            if k in d:
                setattr(m, k, int(d[k]) if k in INT_KEYS else str(d[k]).upper())
        for ax, v in d.get("cal", {}).items():
            if ax.upper() in AXES and len(v) == 3:
                m.cal[ax.upper()] = tuple(int(x) for x in v)
        return m

    @classmethod
    def from_map_fields(cls, fields):
        """Build from the key=value pairs of an @MAP line."""
        m = cls()
        for k, v in fields.items():
            k = k.lower()
            if k in SIMPLE_KEYS:
                setattr(m, k, int(v) if k in INT_KEYS else v.upper())
            elif k.startswith("cal_") and k[4:].upper() in AXES:
                m.cal[k[4:].upper()] = tuple(int(x) for x in v.split(","))
        return m

    def __eq__(self, other):
        return isinstance(other, CarMap) and self.to_dict() == other.to_dict()

    def set_commands(self, old=None):
        """'set key value' commands that turn `old` (the car's map) into this one.
        Arm is cleared first and set last, so swapping arm/stop never passes
        through a state the firmware rejects (arm == stop)."""
        cmds = []
        arm_changes = old is None or old.arm != self.arm or old.stop != self.stop
        if arm_changes and old is not None and old.arm != "NONE":
            cmds.append("set arm NONE")
        for k in ("stop", "steer", "fwd", "rev", "steer_inv", "fwd_inv", "rev_inv",
                  "spd_up", "spd_down", "dz_stick", "dz_trig"):
            if old is None or getattr(old, k) != getattr(self, k):
                cmds.append(f"set {k} {getattr(self, k)}")
        for ax in AXES:
            if old is None or tuple(old.cal[ax]) != tuple(self.cal[ax]):
                lo, mid, hi = self.cal[ax]
                cmds.append(f"set cal_{ax} {lo},{mid},{hi}")
        if arm_changes and self.arm != "NONE":
            cmds.append(f"set arm {self.arm}")
        return cmds


def map_errors(m):
    """Problems the firmware would reject."""
    errs = []
    if m.stop == "NONE":
        errs.append("A STOP button is required.")
    if m.arm != "NONE" and m.arm == m.stop:
        errs.append("ARM and STOP must be different buttons.")
    for k in ("dz_stick", "dz_trig"):
        if not 0 <= getattr(m, k) <= 50:
            errs.append(f"{k} must be 0..50 %.")
    for ax in AXES:
        lo, mid, hi = m.cal[ax]
        if ax in TRIGGER_AXES and hi - lo < 100:
            errs.append(f"Calibration {ax}: range too small ({lo}..{hi}).")
        if ax in STICK_AXES and (mid - lo < 50 or hi - mid < 50):
            errs.append(f"Calibration {ax}: centre too close to an end ({lo}/{mid}/{hi}).")
    return errs


def map_warnings(m):
    """Legal but probably not what you want."""
    warns = []
    if m.fwd == "NONE":
        warns.append("Nothing is mapped to FORWARD.")
    if m.fwd != "NONE" and m.fwd == m.rev and m.fwd_inv == m.rev_inv:
        warns.append("Forward and reverse use the same axis in the same direction - they cancel out. "
                     "Tick 'invert' on one of them.")
    if m.steer != "NONE" and m.steer in (m.fwd, m.rev):
        warns.append("Steering shares an axis with forward/reverse.")
    if m.steer in TRIGGER_AXES:
        warns.append("Steering on a trigger can only turn one way.")
    used = [b for b in (m.arm, m.stop, m.spd_up, m.spd_down) if b != "NONE"]
    if len(used) != len(set(used)):
        warns.append("The same button is used for two functions.")
    if m.arm == "NONE":
        warns.append("No ARM button: the car can only be armed from the app or the Serial Monitor.")
    return warns


# --------------------------------------------------------------------------
# Same maths as the firmware (axisValue / computeTargets / motorOutput)
# --------------------------------------------------------------------------
def axis_value(m, axis, raw, deadzone=True):
    """Calibrated value: sticks -1..1, triggers 0..1 (deadzone optional)."""
    if axis not in AXES:
        return 0.0
    lo, mid, hi = m.cal[axis]
    if axis in TRIGGER_AXES:
        span = hi - lo
        if span <= 0:
            return 0.0
        v = min(max((raw - lo) / span, 0.0), 1.0)
        if not deadzone:
            return v
        dz = m.dz_trig / 100.0
        return 0.0 if v <= dz else (v - dz) / (1.0 - dz)
    d = raw - mid
    span = (hi - mid) if d >= 0 else (mid - lo)
    if span <= 0:
        return 0.0
    v = min(max(d / span, -1.0), 1.0)
    if not deadzone:
        return v
    dz = m.dz_stick / 100.0
    a = abs(v)
    if a <= dz:
        return 0.0
    out = (a - dz) / (1.0 - dz)
    return -out if v < 0 else out


def mapped(m, axis, inv, pad):
    v = axis_value(m, axis, pad.raw(axis))
    return -v if inv else v


def drive_inputs(m, pad):
    fwd = max(0.0, mapped(m, m.fwd, m.fwd_inv, pad))
    rev = max(0.0, mapped(m, m.rev, m.rev_inv, pad))
    steer = mapped(m, m.steer, m.steer_inv, pad)
    return fwd, rev, steer


def wheel_targets(m, pad, limit_pct):
    fwd, rev, steer = drive_inputs(m, pad)
    drive = fwd - rev
    s = steer * TURN_GAIN
    left, right = drive + s, drive - s
    biggest = max(abs(left), abs(right))
    if biggest > 1.0:
        left, right = left / biggest, right / biggest
    lim = limit_pct / 100.0
    return left * lim, right * lim


def _f32(x):
    """Round to a 32-bit float, like the ESP32's float maths."""
    return struct.unpack("f", struct.pack("f", x))[0]


def wheel_pwm(target):
    """(direction text, PWM duty) for a -1..1 wheel command - same float32 steps as motorOutput()."""
    mag = abs(_f32(target))
    if mag < _f32(0.01):
        return "---", 0
    scaled = _f32(_f32(min(mag, 1.0)) * float(PWM_MAX - MIN_DUTY))
    duty = MIN_DUTY + int(_f32(scaled + 0.5))
    return ("FWD" if target > 0 else "REV"), min(duty, PWM_MAX)


DIR_TEXT = {1: "FWD", -1: "REV", 2: "BRK", 0: "---"}


# --------------------------------------------------------------------------
# Protocol
# --------------------------------------------------------------------------
def parse_line(line):
    """Turn one serial line into (kind, payload). Non-@ lines are 'log'."""
    line = line.strip()
    if not line.startswith("@"):
        return ("log", line)
    parts = line[1:].split()
    if not parts:
        return ("log", line)
    tag, args = parts[0].upper(), parts[1:]
    try:
        if tag == "PAD" and len(args) >= 10:
            return ("pad", Pad(*[int(x) for x in args[:10]]))
        if tag == "CAR" and len(args) >= 10:
            return ("car", CarState(*[int(x) for x in args[:10]]))
        if tag == "RAW" and args:
            n = int(args[0])
            return ("raw", [int(x) for x in args[1:1 + n]])
        if tag == "MAP":
            return ("map", dict(a.split("=", 1) for a in args if "=" in a))
        if tag == "CONN":
            return ("conn", (bool(args) and args[0] == "1", " ".join(args[1:])))
        if tag == "HELLO":
            return ("hello", (args[0] if args else "?", int(args[1]) if len(args) > 1 else 0))
        if tag == "OK":
            return ("ok", " ".join(args))
        if tag == "ERR":
            return ("err", " ".join(args))
    except ValueError:
        pass
    return ("log", line)


class SerialLink:
    """Reads lines from the car on a thread; send() writes a command."""

    def __init__(self, port, out_queue):
        if serial is None:
            raise RuntimeError("pyserial is not installed:  pip install pyserial")
        self.q = out_queue
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = BAUD
        self.ser.timeout = 0.1
        self.ser.dtr = False  # keep DTR/RTS low: opening the port must not reset the ESP32
        self.ser.rts = False
        self.ser.open()
        self.name = port
        self._stop = threading.Event()
        self._lock = threading.Lock()
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self):
        buf = b""
        while not self._stop.is_set():
            try:
                chunk = self.ser.read(1024)
            except Exception as exc:  # unplugged, etc.
                if not self._stop.is_set():
                    self.q.put(("link_error", str(exc)))
                return
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                self.q.put(("line", line.decode("utf-8", "replace").rstrip("\r")))

    def send(self, cmd):
        with self._lock:
            self.ser.write((cmd.strip() + "\n").encode("ascii", "replace"))

    def close(self):
        try:
            self.send("@raw 0")
            self.send("@stream 0")
            self.ser.flush()
        except Exception:
            pass
        self._stop.set()
        try:
            self.ser.close()
        except Exception:
            pass


class DemoLink:
    """A simulated car + X10-like pad, speaking the same protocol.
    The 'hardware' is deliberately imperfect: off-centre hall sticks and
    triggers that stop short of full scale, so calibration has work to do."""

    CYCLE = 28.0  # 23..28 s is idle (hands off)
    CENTER = {"LX": 23, "LY": -17, "RX": -9, "RY": 14}
    TRIG_MAX = {"LT": 905, "RT": 870}

    def __init__(self, out_queue, speed=1.0):
        self.q = out_queue
        self.name = "demo"
        self.speed = speed
        self.map = CarMap()
        self.saved = self.map.copy()
        self.dirty = False
        self.stream = False
        self.raw = False
        self.armed = False
        self.limit = 50
        self.seq = 0
        self.prev = Pad()
        self.t0 = time.monotonic()
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._rng = random.Random(1)
        threading.Thread(target=self._run, daemon=True).start()

    # ---- scripted pad -------------------------------------------------
    def demo_time(self):
        return ((time.monotonic() - self.t0) * self.speed) % self.CYCLE

    def _pad_at(self, t):
        r = self._rng
        p = Pad()
        p.lx = self.CENTER["LX"] + r.randint(-2, 2)
        p.ly = self.CENTER["LY"] + r.randint(-2, 2)
        p.rx = self.CENTER["RX"] + r.randint(-2, 2)
        p.ry = self.CENTER["RY"] + r.randint(-2, 2)
        p.lt = r.randint(0, 3)
        p.rt = r.randint(0, 3)

        def tri(x):  # 0 -> 1 -> 0 over x in 0..1
            return 1.0 - abs(2.0 * x - 1.0)

        if 3 <= t < 6:          # left stick X: right, then left
            p.lx = self.CENTER["LX"] + int(495 * math.sin((t - 3) / 3 * 2 * math.pi))
        elif 7 <= t < 10:       # RT squeezed and released
            p.rt = int(self.TRIG_MAX["RT"] * tri((t - 7) / 3))
        elif 11 <= t < 13:      # LT
            p.lt = int(self.TRIG_MAX["LT"] * tri((t - 11) / 2))
        elif 13 <= t < 15:      # A, B, X, Y
            for i, mask in enumerate((0x001, 0x002, 0x004, 0x008)):
                if 13 + i * 0.5 <= t < 13 + i * 0.5 + 0.3:
                    p.buttons |= mask
        elif 15 <= t < 17:      # Menu, D-pad up, D-pad down
            if 15.0 <= t < 15.3:
                p.misc |= 0x04
            if 15.8 <= t < 16.1:
                p.dpad |= 0x01
            if 16.5 <= t < 16.8:
                p.dpad |= 0x02
        elif 17 <= t < 21:      # both sticks in full circles
            a = (t - 17) / 4 * 2 * math.pi
            p.lx = self.CENTER["LX"] + int(497 * math.cos(a))
            p.ly = self.CENTER["LY"] + int(497 * math.sin(a))
            p.rx = self.CENTER["RX"] + int(495 * math.sin(a))
            p.ry = self.CENTER["RY"] + int(495 * math.cos(a))
        elif 21 <= t < 23:      # LB, RB, L3, R3
            for i, mask in enumerate((0x010, 0x020, 0x100, 0x200)):
                if 21 + i * 0.5 <= t < 21 + i * 0.5 + 0.3:
                    p.buttons |= mask
        return p

    def _raw_bytes(self, p):  # a made-up 16-byte report, Xbox-like layout
        def u16(v, off):
            v = max(0, min(65535, v))
            return [v & 0xFF, v >> 8]
        hat = {0x01: 1, 0x05: 2, 0x04: 3, 0x06: 4, 0x02: 5, 0x0A: 6, 0x08: 7, 0x09: 8}.get(p.dpad, 0)
        b = (u16(p.lx * 64 + 32768, 0) + u16(p.ly * 64 + 32768, 0) + u16(p.rx * 64 + 32768, 0) +
             u16(p.ry * 64 + 32768, 0) + u16(p.lt, 0) + u16(p.rt, 0))
        b += [hat, p.buttons & 0xFF, (p.buttons >> 8) | ((p.misc & 0x07) << 2), (p.misc >> 3) & 1]
        return b

    # ---- simulated firmware -------------------------------------------
    def _emit(self, line):
        self.q.put(("line", line))

    def _emit_map(self):
        m = self.map
        cal = " ".join(f"cal_{ax}={m.cal[ax][0]},{m.cal[ax][1]},{m.cal[ax][2]}" for ax in AXES)
        self._emit(f"@MAP steer={m.steer} fwd={m.fwd} rev={m.rev} steer_inv={m.steer_inv} "
                   f"fwd_inv={m.fwd_inv} rev_inv={m.rev_inv} arm={m.arm} stop={m.stop} spd_up={m.spd_up} "
                   f"spd_down={m.spd_down} dz_stick={m.dz_stick} dz_trig={m.dz_trig} {cal} "
                   f"saved={0 if self.dirty else 1}")

    def _arm(self, pad):
        f, r, _ = drive_inputs(self.map, pad)
        if f == 0 and r == 0:
            self.armed = True
            self._emit(f"[car] ARMED. {self.map.fwd} forward, {self.map.rev} reverse, {self.map.steer} steers, "
                       f"{self.map.stop} stops. Limit {self.limit} %.")
        else:
            self._emit(f"[car] Release {self.map.fwd} and {self.map.rev} first, then arm again.")

    def _disarm(self, why):
        if self.armed:
            self._emit(f"[car] STOPPED and disarmed ({why}). Press {self.map.arm} to arm again.")
        self.armed = False

    def _run(self):
        last_pad = last_car = last_raw = 0.0
        self._emit("[demo] Simulated car started. Sticks are off-centre and triggers stop short on purpose.")
        while not self._stop.is_set():
            now = time.monotonic()
            with self._lock:
                pad = self._pad_at(self.demo_time())
                self.seq += 1
                pad.seq = self.seq
                m = self.map
                for key, fn in ((m.stop, lambda: self._disarm("stop button")), (m.arm, lambda: self._arm(pad))):
                    if key != "NONE" and pad.is_down(key) and not self.prev.is_down(key):
                        fn()
                        break
                for key, d in ((m.spd_up, 10), (m.spd_down, -10)):
                    if key != "NONE" and pad.is_down(key) and not self.prev.is_down(key):
                        self.limit = max(10, min(100, self.limit + d))
                        self._emit(f"[car] Speed limit {self.limit} %")
                self.prev = pad
                if self.stream and now - last_pad >= 0.04:
                    last_pad = now
                    self._emit(f"@PAD {pad.seq} {pad.lx} {pad.ly} {pad.rx} {pad.ry} {pad.lt} {pad.rt} "
                               f"{pad.dpad} {pad.buttons} {pad.misc}")
                if self.stream and now - last_car >= 0.1:
                    last_car = now
                    left, right = wheel_targets(self.map, pad, self.limit) if self.armed else (0.0, 0.0)
                    dl, ul = wheel_pwm(left)
                    dr, ur = wheel_pwm(right)
                    code = {"FWD": 1, "REV": -1, "---": 0}
                    self._emit(f"@CAR {int(self.armed)} 0 0 {code[dl]} {ul} {code[dr]} {ur} {self.limit} 1 10")
                if self.raw and now - last_raw >= 0.05:
                    last_raw = now
                    rb = self._raw_bytes(pad)
                    self._emit("@RAW " + str(len(rb)) + " " + " ".join(str(x) for x in rb))
            time.sleep(0.01)

    def send(self, cmd):
        with self._lock:
            self._command(cmd.strip())

    def _command(self, line):
        if not line.startswith("@"):
            self._emit(f"[demo] (human command '{line}' ignored in demo)")
            return
        parts = line[1:].split(None, 1)
        cmd, arg = parts[0].lower(), (parts[1] if len(parts) > 1 else "")
        if cmd == "hello":
            self.stream = True
            self._emit(f"@HELLO BT_Car_Drive_BP32(demo) {PROTOCOL_VERSION}")
            self._emit("@CONN 1 EasySMX X10 (simulated)")
            self._emit_map()
        elif cmd == "stream":
            self.stream = arg.strip() not in ("", "0")
            self._emit(f"@OK stream {int(self.stream)}")
        elif cmd == "raw":
            self.raw = arg.strip() not in ("", "0")
            self._emit(f"@OK raw {int(self.raw)}")
        elif cmd in ("map?", "state"):
            if cmd == "state":
                self._emit("@CONN 1 EasySMX X10 (simulated)")
            self._emit_map()
        elif cmd == "set":
            kv = arg.split()
            if len(kv) != 2:
                self._emit("@ERR set ? usage_set_key_value")
                return
            key, val = kv[0].lower(), kv[1]
            m = self.map.copy()
            try:
                if key in ("steer", "fwd", "rev"):
                    if val.upper() not in AXES + ["NONE"]:
                        raise ValueError("unknown_axis")
                    setattr(m, key, val.upper())
                elif key in ("steer_inv", "fwd_inv", "rev_inv"):
                    setattr(m, key, 1 if int(val) else 0)
                elif key in ("arm", "stop", "spd_up", "spd_down"):
                    if val.upper() not in BUTTONS + ["NONE"]:
                        raise ValueError("unknown_button")
                    setattr(m, key, val.upper())
                elif key in ("dz_stick", "dz_trig"):
                    if not 0 <= int(val) <= 50:
                        raise ValueError("deadzone_0_to_50")
                    setattr(m, key, int(val))
                elif key.startswith("cal_") and key[4:].upper() in AXES:
                    lo, mid, hi = (int(x) for x in val.split(","))
                    ax = key[4:].upper()
                    if (hi - lo < 100) if ax in TRIGGER_AXES else (mid - lo < 50 or hi - mid < 50):
                        raise ValueError("range_too_small")
                    m.cal[ax] = (lo, mid, hi)
                else:
                    raise ValueError("unknown_key")
                if m.stop == "NONE":
                    raise ValueError("stop_button_required")
                if m.arm != "NONE" and m.arm == m.stop:
                    raise ValueError("arm_and_stop_must_differ")
            except ValueError as exc:
                why = str(exc) if str(exc).replace("_", "").isalpha() else "bad_value"
                self._emit(f"@ERR set {key} {why}")
                return
            if m != self.map:
                self._disarm("mapping changed")
                self.map = m
                self.dirty = True
            self._emit(f"@OK set {key}")
        elif cmd == "save":
            self.saved = self.map.copy()
            self.dirty = False
            self._emit("@OK save")
        elif cmd == "load":
            self._disarm("mapping reloaded")
            self.map = self.saved.copy()
            self.dirty = False
            self._emit("[map] Loaded from flash.")
            self._emit_map()
        elif cmd == "defaults":
            self._disarm("mapping reset")
            self.map = CarMap()
            self.dirty = True
            self._emit_map()
        elif cmd == "arm":
            self._arm(self.prev)
            self._emit(f"@OK arm {int(self.armed)}")
        elif cmd == "stop":
            self._disarm("stop from the app")
            self._emit("@OK stop")
        elif cmd == "limit":
            try:
                self.limit = max(10, min(100, int(arg)))
            except ValueError:
                pass
            self._emit(f"[car] Speed limit {self.limit} %")
            self._emit(f"@OK limit {self.limit}")
        else:
            self._emit(f"@ERR {cmd} unknown_command")

    def close(self):
        self._stop.set()


# --------------------------------------------------------------------------
# Input isolation, Learn and calibration (pure logic, testable without Tk)
# --------------------------------------------------------------------------
def describe_move(axis, v):
    if axis in TRIGGER_AXES:
        return "pressed"
    if axis.endswith("X"):
        return "-> right" if v > 0 else "<- left"
    return "down" if v > 0 else "up"  # Bluepad32: stick up = negative


def fmt_value(axis, v):
    return f"{v * 100:.0f} %" if axis in TRIGGER_AXES else f"{v:+.2f}"


class InputTracker:
    """Turns a stream of pad frames into named events:
    'B pressed', 'LX -> right', 'RT released (peak 97 %)' ..."""
    STICK_ON, STICK_OFF = 0.30, 0.15
    TRIG_ON, TRIG_OFF = 0.10, 0.05

    def __init__(self):
        self.prev = None
        self.axis_active = {}    # axis -> {"start": t, "peak": v}
        self.button_since = {}   # button -> t
        self.last = "-"
        self.flash = {}          # input name -> time it last activated

    def update(self, pad, m, now):
        events = []
        before = self.prev.pressed() if self.prev else set()
        now_down = pad.pressed()
        for b in sorted(now_down - before, key=BUTTONS.index):
            self.button_since[b] = now
            self.flash[b] = now
            events.append((b, f"{NICE.get(b, b)} pressed", True))
        for b in sorted(before - now_down, key=BUTTONS.index):
            held = now - self.button_since.pop(b, now)
            events.append((b, f"{NICE.get(b, b)} released (held {held:.2f} s)", False))
        for ax in AXES:
            v = axis_value(m, ax, pad.raw(ax), deadzone=False)
            on, off = (self.TRIG_ON, self.TRIG_OFF) if ax in TRIGGER_AXES else (self.STICK_ON, self.STICK_OFF)
            g = self.axis_active.get(ax)
            if g is None and abs(v) >= on:
                self.axis_active[ax] = {"start": now, "peak": v}
                self.flash[ax] = now
                events.append((ax, f"{ax} {describe_move(ax, v)}", True))
            elif g is not None:
                if abs(v) > abs(g["peak"]):
                    g["peak"] = v
                if abs(v) <= off:
                    del self.axis_active[ax]
                    events.append((ax, f"{ax} released (peak {fmt_value(ax, g['peak'])})", False))
        for _, text, is_activation in events:
            if is_activation:
                self.last = text
        self.prev = pad
        return events

    def active_now(self):
        return [ax for ax in AXES if ax in self.axis_active] + [b for b in BUTTONS if b in self.button_since]


class Learner:
    """Waits for the user to move/press one control and reports which it was."""

    def __init__(self, func, kind, pad, m, now, timeout=12.0):
        self.func, self.kind, self.start, self.timeout = func, kind, now, timeout
        self.base_vals = {ax: axis_value(m, ax, pad.raw(ax), deadzone=False) for ax in AXES}
        self.base_pressed = pad.pressed()

    def remaining(self, now):
        return max(0.0, self.timeout - (now - self.start))

    def feed(self, pad, m, now):
        if now - self.start > self.timeout:
            return ("timeout",)
        if self.kind == "button":
            new = pad.pressed() - self.base_pressed
            self.base_pressed &= pad.pressed()  # a button held at the start can be learned after release
            if new:
                return ("done", sorted(new, key=BUTTONS.index)[0], 0)
            return None
        best, best_d = None, 0.0
        for ax in AXES:
            d = axis_value(m, ax, pad.raw(ax), deadzone=False) - self.base_vals[ax]
            if abs(d) > abs(best_d):
                best, best_d = ax, d
        if best is not None and abs(best_d) >= 0.6:
            invert = 1 if (best in STICK_AXES and best_d < 0) else 0
            return ("done", best, invert)
        return None


class Calibrator:
    """Phase 1: hands off -> centre/rest. Phase 2: full sweeps -> min/max."""

    def __init__(self, now, center_s=2.0, range_s=10.0):
        self.center_s, self.range_s = center_s, range_s
        self.phase, self.t0 = "center", now
        self.sum = {ax: 0.0 for ax in AXES}
        self.n = 0
        self.rest = {}
        self.lo = {ax: math.inf for ax in AXES}
        self.hi = {ax: -math.inf for ax in AXES}

    def progress(self, now):
        dur = self.center_s if self.phase == "center" else self.range_s
        return 1.0 if self.phase == "done" else min(1.0, (now - self.t0) / dur)

    def feed(self, pad, now):
        if self.phase == "center":
            for ax in AXES:
                self.sum[ax] += pad.raw(ax)
            self.n += 1
            if now - self.t0 >= self.center_s and self.n >= 5:
                self.rest = {ax: self.sum[ax] / self.n for ax in AXES}
                self.phase, self.t0 = "range", now
        elif self.phase == "range":
            for ax in AXES:
                r = pad.raw(ax)
                self.lo[ax] = min(self.lo[ax], r)
                self.hi[ax] = max(self.hi[ax], r)
            if now - self.t0 >= self.range_s:
                self.phase = "done"

    def result(self):
        """(cal dict, problems). Ends are pulled in 3 % so full travel reliably reads 100 %."""
        cal, problems = {}, []
        for ax in STICK_AXES:
            c = int(round(self.rest[ax]))
            lo, hi = self.lo[ax], self.hi[ax]
            if not (c - lo >= 100 and hi - c >= 100):
                problems.append(f"{ax}: moved only {int(lo)}..{int(hi)} around {c} - push it fully in every direction.")
                continue
            cal[ax] = (c - int((c - lo) * 0.97), c, c + int((hi - c) * 0.97))
        for ax in TRIGGER_AXES:
            rest = int(round(self.rest[ax]))
            hi = self.hi[ax]
            if hi - rest < 200:
                problems.append(f"{ax}: only reached {int(hi)} - squeeze it fully.")
                continue
            cal[ax] = (rest, 0, rest + int((hi - rest) * 0.97))
        return cal, problems


class RawTracker:
    """Raw report bytes; logs single-bit changes of button-like bytes."""

    def __init__(self):
        self.bytes = []
        self.changed_at = {}
        self.change_times = {}
        self.events = deque(maxlen=300)

    def is_analog(self, i, now):
        times = self.change_times.get(i, ())
        return sum(1 for t in times if now - t < 1.0) >= 6

    def update(self, data, now):
        new_events = []
        if self.bytes and len(data) == len(self.bytes):
            for i, (a, b) in enumerate(zip(self.bytes, data)):
                if a == b:
                    continue
                self.changed_at[i] = now
                self.change_times.setdefault(i, deque(maxlen=12)).append(now)
                if self.is_analog(i, now):
                    continue
                x = a ^ b
                for bit in range(8):
                    if (x >> bit) & 1:
                        ev = f"byte {i:2d} bit {bit}: {(a >> bit) & 1} -> {(b >> bit) & 1}   (value {a} -> {b})"
                        self.events.appendleft((now, ev))
                        new_events.append(ev)
        self.bytes = list(data)
        return new_events


# --------------------------------------------------------------------------
# GUI
# --------------------------------------------------------------------------
_TkBase = tk.Tk if tk else object
COL = {"bg": "#1b1f24", "panel": "#22272e", "fg": "#d7dde5", "dim": "#768390", "line": "#444c56",
       "hi": "#f2cc60", "fwd": "#3fb950", "rev": "#f0883e", "brk": "#f85149", "accent": "#539bf5",
       "A": "#3fb950", "B": "#f85149", "X": "#539bf5", "Y": "#d4a72c"}


class App(_TkBase):
    def __init__(self, args):
        super().__init__()
        self.args = args
        self.title(APP_TITLE)
        try:  # same icon as the desktop shortcut
            import os
            ico = os.path.join(os.path.dirname(os.path.abspath(__file__)), "controller_mapper.ico")
            if sys.platform == "win32" and os.path.exists(ico):
                self.iconbitmap(default=ico)
        except Exception:
            pass
        self.geometry("1400x960")
        self.minsize(1200, 820)
        if sys.platform == "win32":
            try:
                self.state("zoomed")  # use the whole screen
            except tk.TclError:
                pass
        self.q = queue.Queue()
        self.link = None
        self.pad = Pad()
        self.pad_valid = False
        self.car = None
        self.conn = (False, "")
        self.hello = None
        self.local_map = CarMap()
        self.car_map = None
        self.car_saved = True
        self.adopt_next_map = False
        self.tracker = InputTracker()
        self.learner = None
        self.calib = None
        self.calib_dialog = None
        self.raw = RawTracker()
        self.seq_hist = deque(maxlen=60)
        self.hist_pending = []
        self.raw_pending = []
        self.errors = []
        self._last_draw = 0.0
        self._last_raw_draw = 0.0
        self._updating_widgets = False
        self._style()
        self._build()
        self._refresh_ports()
        self._load_map_into_widgets(self.local_map)
        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self.after(20, self._poll)
        if args.demo or args.selftest:
            self.after(150, self._connect_demo)

    # ---------------------------------------------------------------- style
    def _style(self):
        st = ttk.Style(self)
        try:
            st.theme_use("clam")
        except tk.TclError:
            pass
        self.configure(bg=COL["bg"])
        base = ("Segoe UI", 10)
        st.configure(".", background=COL["bg"], foreground=COL["fg"], fieldbackground=COL["panel"], font=base)
        st.configure("TLabelframe", background=COL["bg"], bordercolor=COL["line"])
        st.configure("TLabelframe.Label", background=COL["bg"], foreground=COL["accent"], font=("Segoe UI", 10, "bold"))
        st.configure("TButton", background=COL["panel"], foreground=COL["fg"], bordercolor=COL["line"], padding=(8, 3))
        st.map("TButton", background=[("active", "#2d333b"), ("disabled", COL["bg"])],
               foreground=[("disabled", COL["dim"])])
        st.configure("Stop.TButton", background="#6e2a2a", foreground="white", font=("Segoe UI", 11, "bold"))
        st.configure("Arm.TButton", background="#1f4d2b", foreground="white", font=("Segoe UI", 11, "bold"))
        st.configure("Big.TLabel", font=("Segoe UI", 17, "bold"), foreground=COL["hi"])
        st.configure("Dim.TLabel", foreground=COL["dim"])
        st.configure("Warn.TLabel", foreground=COL["rev"])
        st.configure("Err.TLabel", foreground=COL["brk"])
        st.configure("Ok.TLabel", foreground=COL["fwd"])
        st.configure("TCheckbutton", background=COL["bg"], foreground=COL["fg"])
        st.configure("TCombobox", fieldbackground=COL["panel"], foreground=COL["fg"], background=COL["panel"],
                     arrowcolor=COL["fg"])
        st.map("TCombobox", fieldbackground=[("readonly", COL["panel"]), ("disabled", COL["bg"])],
               foreground=[("readonly", COL["fg"]), ("disabled", COL["dim"])],
               selectbackground=[("readonly", COL["panel"])], selectforeground=[("readonly", COL["hi"])],
               background=[("readonly", COL["panel"]), ("active", "#2d333b")])
        self.option_add("*TCombobox*Listbox.background", COL["panel"])
        self.option_add("*TCombobox*Listbox.foreground", COL["fg"])
        self.option_add("*TCombobox*Listbox.selectBackground", "#2d333b")
        self.option_add("*TCombobox*Listbox.selectForeground", COL["hi"])
        st.configure("TCheckbutton", indicatorbackground=COL["panel"], indicatorforeground=COL["hi"])
        st.configure("Treeview", background=COL["panel"], fieldbackground=COL["panel"], foreground=COL["fg"],
                     rowheight=20)
        st.configure("Treeview.Heading", background=COL["bg"], foreground=COL["dim"])
        st.configure("TNotebook", background=COL["bg"])
        st.configure("TNotebook.Tab", background=COL["panel"], foreground=COL["fg"], padding=(10, 3))
        st.map("TNotebook.Tab", background=[("selected", "#2d333b")])

    # ---------------------------------------------------------------- layout
    def _build(self):
        top = ttk.Frame(self, padding=(8, 6))
        top.pack(fill="x")
        ttk.Label(top, text="Port").pack(side="left")
        self.port_var = tk.StringVar()
        self.port_cb = ttk.Combobox(top, textvariable=self.port_var, width=42, state="readonly")
        self.port_cb.pack(side="left", padx=(6, 2))
        ttk.Button(top, text="Refresh", command=self._refresh_ports).pack(side="left", padx=2)
        self.conn_btn = ttk.Button(top, text="Connect", command=self._toggle_connect)
        self.conn_btn.pack(side="left", padx=2)
        ttk.Button(top, text="Demo (no hardware)", command=self._connect_demo).pack(side="left", padx=(10, 2))
        self.car_lbl = ttk.Label(top, text="Car: -", style="Dim.TLabel")
        self.car_lbl.pack(side="right", padx=8)
        self.pad_lbl = ttk.Label(top, text="Pad: -", style="Dim.TLabel")
        self.pad_lbl.pack(side="right", padx=8)
        self.link_lbl = ttk.Label(top, text="Not connected", style="Dim.TLabel")
        self.link_lbl.pack(side="right", padx=8)

        self.nb = ttk.Notebook(self, height=170)
        self.nb.pack(side="bottom", fill="x", padx=8, pady=6)
        self._build_tabs()

        main = ttk.Frame(self, padding=(8, 0))
        main.pack(fill="both", expand=True)
        main.columnconfigure(0, weight=5)
        main.columnconfigure(1, weight=4)
        main.columnconfigure(2, weight=3)
        main.rowconfigure(0, weight=1)
        left = ttk.LabelFrame(main, text="Controller - live (exactly what the car receives)", padding=6)
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 6))
        mid = ttk.LabelFrame(main, text="Car mapping", padding=6)
        mid.grid(row=0, column=1, sticky="nsew", padx=(0, 6))
        right = ttk.LabelFrame(main, text="Car output", padding=6)
        right.grid(row=0, column=2, sticky="nsew")
        self._build_left(left)
        self._build_mid(mid)
        self._build_right(right)

    def _build_left(self, f):
        self.pc = tk.Canvas(f, width=560, height=330, bg=COL["panel"], highlightthickness=0)
        self.pc.pack(fill="x")  # drawn at 560x330 and scaled to the panel's real width
        iso = ttk.Frame(f, padding=(0, 6, 0, 2))
        iso.pack(fill="x")
        ttk.Label(iso, text="Last input:", style="Dim.TLabel").grid(row=0, column=0, sticky="w")
        self.last_lbl = ttk.Label(iso, text="-", style="Big.TLabel")
        self.last_lbl.grid(row=0, column=1, sticky="w", padx=8)
        ttk.Label(iso, text="Active now:", style="Dim.TLabel").grid(row=1, column=0, sticky="w")
        self.active_lbl = ttk.Label(iso, text="-")
        self.active_lbl.grid(row=1, column=1, sticky="w", padx=8)

        tbl = ttk.Frame(f)
        tbl.pack(fill="x", pady=(4, 0))
        heads = ["Axis", "Raw", "Calibrated", "After deadzone", "Maps to"]
        for c, h in enumerate(heads):
            ttk.Label(tbl, text=h, style="Dim.TLabel").grid(row=0, column=c, sticky="w", padx=(0, 14))
        self.val_lbls = {}
        for r, ax in enumerate(AXES, start=1):
            ttk.Label(tbl, text=NICE[ax]).grid(row=r, column=0, sticky="w", padx=(0, 14))
            cells = []
            for c in range(1, 5):
                lb = ttk.Label(tbl, text="-", font=("Consolas", 10))
                lb.grid(row=r, column=c, sticky="w", padx=(0, 14))
                cells.append(lb)
            self.val_lbls[ax] = cells

    def _build_mid(self, f):
        self.map_vars = {}
        self.inv_vars = {}
        self.learn_btns = {}
        grid = ttk.Frame(f)
        grid.pack(fill="x")
        for c, h in enumerate(["Function", "Input", "", ""]):
            ttk.Label(grid, text=h, style="Dim.TLabel").grid(row=0, column=c, sticky="w")
        for r, (key, title, kind, _) in enumerate(FUNCTIONS, start=1):
            ttk.Label(grid, text=title).grid(row=r, column=0, sticky="w", pady=2, padx=(0, 8))
            var = tk.StringVar()
            values = (AXES if kind == "axis" else BUTTONS) + ["NONE"]
            cb = ttk.Combobox(grid, textvariable=var, values=values, state="readonly", width=9)
            cb.grid(row=r, column=1, sticky="w", padx=(0, 6))
            cb.bind("<<ComboboxSelected>>", lambda e: self._on_widgets_edited())
            self.map_vars[key] = var
            if kind == "axis":
                iv = tk.IntVar()
                ttk.Checkbutton(grid, text="invert", variable=iv, command=self._on_widgets_edited).grid(
                    row=r, column=2, sticky="w", padx=(0, 6))
                self.inv_vars[key] = iv
            b = ttk.Button(grid, text="Learn", width=7, command=lambda k=key: self._start_learn(k))
            b.grid(row=r, column=3, sticky="w")
            self.learn_btns[key] = b

        dz = ttk.Frame(f, padding=(0, 8, 0, 0))
        dz.pack(fill="x")
        self.dz_vars = {}
        for r, (key, title) in enumerate((("dz_stick", "Stick deadzone"), ("dz_trig", "Trigger deadzone"))):
            ttk.Label(dz, text=title).grid(row=r, column=0, sticky="w")
            var = tk.IntVar()
            sc = ttk.Scale(dz, from_=0, to=50, orient="horizontal", length=170,
                           command=lambda v, k=key: self._on_scale(k, v))
            sc.grid(row=r, column=1, padx=6)
            lb = ttk.Label(dz, text="0 %", width=6)
            lb.grid(row=r, column=2, sticky="w")
            self.dz_vars[key] = (var, sc, lb)

        cal = ttk.LabelFrame(f, text="Calibration (hall sticks & pressure triggers)", padding=4)
        cal.pack(fill="x", pady=(8, 0))
        self.cal_tree = ttk.Treeview(cal, columns=("min", "center", "max"), height=6)
        self.cal_tree.heading("#0", text="Axis")
        for c, t in (("min", "min"), ("center", "centre / rest"), ("max", "max")):
            self.cal_tree.heading(c, text=t)
            self.cal_tree.column(c, width=90, anchor="e")
        self.cal_tree.column("#0", width=60)
        for ax in AXES:
            self.cal_tree.insert("", "end", iid=ax, text=ax, values=("", "", ""))
        self.cal_tree.pack(fill="x")
        cb = ttk.Frame(cal)
        cb.pack(fill="x", pady=(4, 0))
        ttk.Button(cb, text="Calibrate...", command=self._open_calibration).pack(side="left")
        ttk.Button(cb, text="Reset calibration", command=self._reset_cal).pack(side="left", padx=6)

        self.problem_lbl = ttk.Label(f, text="", style="Warn.TLabel", wraplength=420, justify="left")
        self.problem_lbl.pack(fill="x", pady=(8, 0))
        self.map_status = ttk.Label(f, text="", wraplength=420, justify="left")
        self.map_status.pack(fill="x", pady=(4, 4))

        act = ttk.Frame(f)
        act.pack(fill="x")
        ttk.Button(act, text="Send to car", command=self._send_mapping).grid(row=0, column=0, sticky="ew", padx=2, pady=2)
        ttk.Button(act, text="Save in car (flash)", command=self._save_on_car).grid(row=0, column=1, sticky="ew", padx=2, pady=2)
        ttk.Button(act, text="Reload from car", command=self._reload_from_car).grid(row=1, column=0, sticky="ew", padx=2, pady=2)
        ttk.Button(act, text="Factory defaults", command=self._factory_defaults).grid(row=1, column=1, sticky="ew", padx=2, pady=2)
        ttk.Button(act, text="Export to file...", command=self._export).grid(row=2, column=0, sticky="ew", padx=2, pady=2)
        ttk.Button(act, text="Import from file...", command=self._import).grid(row=2, column=1, sticky="ew", padx=2, pady=2)
        act.columnconfigure(0, weight=1)
        act.columnconfigure(1, weight=1)

    def _build_right(self, f):
        self.state_lbl = ttk.Label(f, text="NOT CONNECTED", style="Big.TLabel")
        self.state_lbl.pack(anchor="w")
        self.state_hint = ttk.Label(f, text="", style="Dim.TLabel", wraplength=330, justify="left")
        self.state_hint.pack(anchor="w", pady=(0, 6))
        self.wc = tk.Canvas(f, width=330, height=250, bg=COL["panel"], highlightthickness=0)
        self.wc.pack(fill="x")
        btns = ttk.Frame(f, padding=(0, 8, 0, 0))
        btns.pack(fill="x")
        ttk.Button(btns, text="ARM", style="Arm.TButton", command=lambda: self._send("@arm")).pack(
            side="left", expand=True, fill="x", padx=(0, 4))
        ttk.Button(btns, text="STOP", style="Stop.TButton", command=lambda: self._send("@stop")).pack(
            side="left", expand=True, fill="x")
        lim = ttk.Frame(f, padding=(0, 8, 0, 0))
        lim.pack(fill="x")
        ttk.Label(lim, text="Speed limit").pack(side="left")
        self.limit_lbl = ttk.Label(lim, text="50 %")
        self.limit_scale = ttk.Scale(lim, from_=10, to=100, orient="horizontal", length=170,
                                     command=lambda v: self.limit_lbl.configure(text=f"{float(v):.0f} %"))
        self.limit_scale.set(50)
        self.limit_scale.pack(side="left", padx=6)
        self.limit_scale.bind("<ButtonRelease-1>", lambda e: self._send(f"@limit {int(self.limit_scale.get())}"))
        self.limit_lbl.pack(side="left")
        self.info_lbl = ttk.Label(f, text="", style="Dim.TLabel", justify="left", wraplength=330)
        self.info_lbl.pack(anchor="w", pady=(8, 0))

    def _build_tabs(self):
        h = ttk.Frame(self.nb, padding=4)
        self.nb.add(h, text="Input history")
        self.hist_list = tk.Listbox(h, height=8, bg=COL["panel"], fg=COL["fg"], font=("Consolas", 10),
                                    highlightthickness=0, borderwidth=0, selectbackground="#2d333b")
        self.hist_list.pack(side="left", fill="both", expand=True)
        ttk.Button(h, text="Clear", command=lambda: self.hist_list.delete(0, "end")).pack(side="left", anchor="n", padx=6)

        r = ttk.Frame(self.nb, padding=4)
        self.nb.add(r, text="Raw report bytes")
        side = ttk.Frame(r)
        side.pack(side="left", fill="y")
        self.raw_var = tk.IntVar()
        ttk.Checkbutton(side, text="Stream the raw HID report\n(isolates inputs at bit level)",
                        variable=self.raw_var, command=lambda: self._send(f"@raw {self.raw_var.get()}")).pack(anchor="w")
        ttk.Label(side, text="Yellow = changed in the last second.\nAnalog bytes (sticks/triggers) change\n"
                             "all the time; bit changes are listed\nonly for button-like bytes.",
                  style="Dim.TLabel", justify="left").pack(anchor="w", pady=6)
        self.raw_text = tk.Text(r, width=58, height=8, bg=COL["panel"], fg=COL["fg"], font=("Consolas", 10),
                                borderwidth=0, highlightthickness=0)
        self.raw_text.tag_configure("hot", foreground=COL["hi"])
        self.raw_text.pack(side="left", fill="y", padx=6)
        self.raw_events = tk.Listbox(r, height=8, bg=COL["panel"], fg=COL["fg"], font=("Consolas", 10),
                                     highlightthickness=0, borderwidth=0)
        self.raw_events.pack(side="left", fill="both", expand=True)

        lg = ttk.Frame(self.nb, padding=4)
        self.nb.add(lg, text="Car log")
        self.log_text = tk.Text(lg, height=8, bg=COL["panel"], fg=COL["fg"], font=("Consolas", 10),
                                borderwidth=0, highlightthickness=0)
        self.log_text.pack(fill="both", expand=True)

    # -------------------------------------------------------------- linking
    def _refresh_ports(self):
        self.port_map = {}
        items = []
        if serial is not None:
            for p in serial.tools.list_ports.comports():
                label = f"{p.device} - {p.description}"
                self.port_map[label] = p.device
                items.append(label)
        self.port_cb["values"] = items
        pick = next((i for i in items if any(k in i for k in ("CP210", "CH340", "CH910", "USB"))), None)
        if pick or items:
            self.port_var.set(pick or items[0])
        elif serial is None:
            self.port_var.set("(pyserial missing: pip install pyserial)")

    def _toggle_connect(self):
        if self.link:
            self._disconnect()
            return
        port = self.port_map.get(self.port_var.get())
        if not port:
            messagebox.showwarning(APP_TITLE, "Pick the ESP32's port first (CP210x on the DevKit V1).")
            return
        try:
            self.link = SerialLink(port, self.q)
        except Exception as exc:
            messagebox.showerror(APP_TITLE, f"Could not open {port}:\n{exc}\n\nClose the Arduino Serial Monitor "
                                            "(only one program can use the port) and try again.")
            self.link = None
            return
        self._after_connect(f"Connected to {port}")
        self.after(1500, self._check_hello)

    def _connect_demo(self):
        if self.link:
            self._disconnect()
        speed = self.args.demo_speed if getattr(self.args, "demo_speed", None) else 1.0
        self.link = DemoLink(self.q, speed=speed)
        self._after_connect("Demo: simulated car")

    def _after_connect(self, text):
        self.hello = None
        self.car_map = None
        self.adopt_next_map = True
        self.link_lbl.configure(text=text, style="Ok.TLabel")
        self.conn_btn.configure(text="Disconnect")
        self.link.send("@hello")
        if self.raw_var.get():
            self.link.send("@raw 1")

    def _check_hello(self):
        if self.link and not self.hello and isinstance(self.link, SerialLink):
            self._log("[app] No answer to @hello yet. Is BT_Car_Drive_BP32 with mapping support uploaded? "
                      "(115200 baud). Trying again...")
            self.link.send("@hello")

    def _disconnect(self):
        if self.link:
            self.link.close()
        self.link = None
        self.pad_valid = False
        self.car = None
        self.conn = (False, "")
        self.link_lbl.configure(text="Not connected", style="Dim.TLabel")
        self.conn_btn.configure(text="Connect")

    def _send(self, cmd):
        if not self.link:
            self._set_status("Not connected to the car.", "Err.TLabel")
            return
        try:
            self.link.send(cmd)
        except Exception as exc:
            self._log(f"[app] Send failed: {exc}")
            self._disconnect()

    def _on_close(self):
        self._disconnect()
        self.destroy()

    # ------------------------------------------------------------ incoming
    def _poll(self):
        now = time.monotonic()
        n = 0
        try:
            while n < 3000:
                kind, payload = self.q.get_nowait()
                n += 1
                if kind == "line":
                    self._handle_line(payload, now)
                elif kind == "link_error":
                    self._log(f"[app] Serial error: {payload}")
                    self._disconnect()
        except queue.Empty:
            pass
        if self.calib_dialog is not None:
            self.calib_dialog.tick(now)
        if now - self._last_draw >= 1 / 30:
            self._last_draw = now
            self._redraw(now)
        self.after(20, self._poll)

    def _handle_line(self, line, now):
        kind, data = parse_line(line)
        if kind == "pad":
            self.pad = data
            self.pad_valid = True
            self.seq_hist.append((now, data.seq))
            for name, text, _ in self.tracker.update(data, self.local_map, now):
                self.hist_pending.append(f"{time.strftime('%H:%M:%S')}  {text}")
            if self.learner:
                self._feed_learner(now)
            if self.calib:
                self.calib.feed(data, now)
        elif kind == "car":
            self.car = data
        elif kind == "raw":
            for ev in self.raw.update(data, now):
                self.raw_pending.append(f"{time.strftime('%H:%M:%S')}  {ev}")
        elif kind == "map":
            m = CarMap.from_map_fields(data)
            self.car_map = m
            self.car_saved = data.get("saved", "1") == "1"
            if self.adopt_next_map:
                self.adopt_next_map = False
                self.local_map = m.copy()
                self._load_map_into_widgets(self.local_map)
                self._set_status("Loaded the car's current mapping.", "Ok.TLabel")
            self._update_map_status()
        elif kind == "conn":
            self.conn = data
            if not data[0]:
                self.pad_valid = False
            self._log(f"[app] Pad {'connected: ' + data[1] if data[0] else 'disconnected'}")
        elif kind == "hello":
            self.hello = data
            if data[1] != PROTOCOL_VERSION:
                self._log(f"[app] Car speaks protocol {data[1]}, app expects {PROTOCOL_VERSION}.")
            self._log(f"[app] Car firmware: {data[0]} (protocol {data[1]})")
        elif kind == "ok":
            if data.startswith("save"):
                self._send("@map?")
                self._set_status("Saved in the car's flash - it survives power cycles.", "Ok.TLabel")
        elif kind == "err":
            self.errors.append(data)
            self._set_status(f"Car rejected: {data}", "Err.TLabel")
            self._log(f"[app] Car rejected: {data}")
        else:
            if data:
                self._log(data)

    # ---------------------------------------------------------------- learn
    def _start_learn(self, key):
        if not self.pad_valid:
            messagebox.showinfo(APP_TITLE, "Connect the car and the pad first - the app learns from live pad data.")
            return
        kind, prompt = next((k, p) for f, _, k, p in FUNCTIONS if f == key)
        self.learner = Learner(key, kind, self.pad, self.local_map, time.monotonic())
        self.learn_prompt = prompt
        self._set_status(f"LEARN: {prompt}", "Big.TLabel")

    def _feed_learner(self, now):
        res = self.learner.feed(self.pad, self.local_map, now)
        if res is None:
            return
        key = self.learner.func
        self.learner = None
        if res[0] == "timeout":
            self._set_status("Learn timed out - nothing moved enough. Try again.", "Warn.TLabel")
            return
        _, name, inv = res
        setattr(self.local_map, key, name)
        if key in ("steer", "fwd", "rev"):
            setattr(self.local_map, key + "_inv", inv)
        self._load_map_into_widgets(self.local_map)
        title = next(t for f, t, _, _ in FUNCTIONS if f == key)
        extra = " (inverted)" if key in ("steer", "fwd", "rev") and inv else ""
        self._set_status(f"Learned: {title} = {NICE.get(name, name)}{extra}. Click 'Send to car' to use it.",
                         "Ok.TLabel")
        self.hist_pending.append(f"{time.strftime('%H:%M:%S')}  LEARN {title} -> {name}{extra}")
        self._update_map_status()

    # ------------------------------------------------------- mapping widgets
    def _load_map_into_widgets(self, m):
        self._updating_widgets = True
        for key, var in self.map_vars.items():
            var.set(getattr(m, key))
        for key, iv in self.inv_vars.items():
            iv.set(getattr(m, key + "_inv"))
        for key, (var, sc, lb) in self.dz_vars.items():
            sc.set(getattr(m, key))
            lb.configure(text=f"{getattr(m, key)} %")
        for ax in AXES:
            self.cal_tree.item(ax, values=m.cal[ax])
        self._updating_widgets = False
        self._update_map_status()

    def _on_widgets_edited(self):
        if self._updating_widgets:
            return
        for key, var in self.map_vars.items():
            setattr(self.local_map, key, var.get())
        for key, iv in self.inv_vars.items():
            setattr(self.local_map, key + "_inv", int(iv.get()))
        self._update_map_status()

    def _on_scale(self, key, value):
        v = int(round(float(value)))
        self.dz_vars[key][2].configure(text=f"{v} %")
        if not self._updating_widgets:
            setattr(self.local_map, key, v)
            self._update_map_status()

    def _update_map_status(self):
        errs, warns = map_errors(self.local_map), map_warnings(self.local_map)
        self.problem_lbl.configure(text="\n".join(["X " + e for e in errs] + ["! " + w for w in warns]),
                                   style="Err.TLabel" if errs else "Warn.TLabel")
        if self.car_map is None:
            txt, style = "Mapping not yet read from the car.", "Dim.TLabel"
        elif self.local_map == self.car_map:
            txt = "The car is using this mapping." + ("" if self.car_saved else
                                                      "  Not saved in flash yet - click 'Save in car'.")
            style = "Ok.TLabel" if self.car_saved else "Warn.TLabel"
        else:
            txt, style = "Edited here - click 'Send to car' to use it.", "Warn.TLabel"
        self.map_status.configure(text=txt, style=style)

    def _set_status(self, text, style="TLabel"):
        self.map_status.configure(text=text, style=style)

    def _send_mapping(self):
        if not self.link:
            self._set_status("Connect to the car first.", "Err.TLabel")
            return False
        errs = map_errors(self.local_map)
        if errs:
            messagebox.showerror(APP_TITLE, "Fix these first:\n\n" + "\n".join(errs))
            return False
        cmds = self.local_map.set_commands(self.car_map)
        if not cmds:
            self._set_status("The car already has this mapping.", "Ok.TLabel")
            return True
        self.errors.clear()
        for c in cmds:
            self._send("@" + c)
        self._send("@map?")
        self._set_status(f"Sent {len(cmds)} change(s). Not saved in flash yet.", "Warn.TLabel")
        return True

    def _save_on_car(self):
        if not self.link:
            self._set_status("Connect to the car first.", "Err.TLabel")
            return
        if self.car_map is None or self.local_map != self.car_map:
            if not self._send_mapping():
                return
        self._send("@save")

    def _reload_from_car(self):
        self.adopt_next_map = True
        self._send("@load")

    def _factory_defaults(self):
        self.local_map = CarMap()
        self._load_map_into_widgets(self.local_map)
        self._set_status("Factory defaults loaded here. Send + Save to put them on the car.", "Warn.TLabel")

    def _reset_cal(self):
        self.local_map.cal = dict(DEFAULT_CAL)
        self._load_map_into_widgets(self.local_map)

    def _export(self):
        path = filedialog.asksaveasfilename(defaultextension=".json", filetypes=[("Mapping", "*.json")],
                                            initialfile="car_mapping.json")
        if path:
            with open(path, "w", encoding="utf-8") as fh:
                json.dump(self.local_map.to_dict(), fh, indent=2)
            self._set_status(f"Exported to {path}", "Ok.TLabel")

    def _import(self):
        path = filedialog.askopenfilename(filetypes=[("Mapping", "*.json")])
        if path:
            with open(path, encoding="utf-8") as fh:
                self.local_map = CarMap.from_dict(json.load(fh))
            self._load_map_into_widgets(self.local_map)
            self._set_status(f"Imported {path}. Send + Save to put it on the car.", "Warn.TLabel")

    def _open_calibration(self):
        if not self.pad_valid:
            messagebox.showinfo(APP_TITLE, "Connect the car and the pad first.")
            return
        if self.calib_dialog is None:
            self.calib_dialog = CalibrationDialog(self)

    # --------------------------------------------------------------- drawing
    def _redraw(self, now):
        self._draw_pad(now)
        self._update_values()
        self._draw_car(now)
        self.last_lbl.configure(text=self.tracker.last)
        act = self.tracker.active_now()
        self.active_lbl.configure(text=", ".join(act) if act else "nothing")
        if self.hist_pending:
            for line in self.hist_pending:
                self.hist_list.insert(0, line)
            self.hist_pending.clear()
            if self.hist_list.size() > 600:
                self.hist_list.delete(600, "end")
        if self.raw_pending:
            for line in self.raw_pending:
                self.raw_events.insert(0, line)
            self.raw_pending.clear()
            if self.raw_events.size() > 400:
                self.raw_events.delete(400, "end")
        if now - self._last_raw_draw > 0.1 and self.raw.bytes:
            self._last_raw_draw = now
            self._draw_raw(now)
        if self.learner:
            self._set_status(f"LEARN ({self.learner.remaining(now):.0f} s): {self.learn_prompt}", "Big.TLabel")

    def _tags_for(self, name):
        m = self.local_map
        return [FUNC_TAGS[k] for k, _, _, _ in FUNCTIONS if getattr(m, k) == name]

    def _hot(self, name, now):
        return now - self.tracker.flash.get(name, -10) < 0.8

    def _draw_pad(self, now):
        c = self.pc
        c.delete("all")
        m, p, live = self.local_map, self.pad, self.pad_valid
        dim, fg, hi = COL["dim"], COL["fg"], COL["hi"]
        font_s, font_b = ("Segoe UI", 8), ("Segoe UI", 9, "bold")

        def tagtext(x, y, name, anchor="n"):
            t = self._tags_for(name)
            if t:
                c.create_text(x, y, text=" ".join(t), fill=COL["accent"], font=font_b, anchor=anchor)

        # triggers
        for ax, x in (("LT", 30), ("RT", 530)):
            v = axis_value(m, ax, p.raw(ax), deadzone=False) if live else 0.0
            col = hi if self._hot(ax, now) else COL["line"]
            c.create_rectangle(x - 14, 30, x + 14, 160, outline=col, width=2)
            c.create_rectangle(x - 12, 158 - 126 * v, x + 12, 158, fill=COL["accent"], width=0)
            dzy = 158 - 126 * m.dz_trig / 100
            c.create_line(x - 14, dzy, x + 14, dzy, fill=dim, dash=(2, 2))
            c.create_text(x, 18, text=ax, fill=fg, font=font_b)
            c.create_text(x, 172, text=f"{p.raw(ax) if live else '-'}", fill=fg, font=font_s)
            c.create_text(x, 186, text=f"{v * 100:.0f} %", fill=dim, font=font_s)
            tagtext(x, 198, ax)
            b2 = "L2" if ax == "LT" else "R2"
            on = live and p.is_down(b2)
            c.create_oval(x - 5, 212, x + 5, 222, fill=hi if on else COL["bg"], outline=dim)
            c.create_text(x, 230, text=b2, fill=dim, font=font_s, anchor="n")
        # bumpers
        for b, x0 in (("LB", 70), ("RB", 390)):
            on = live and p.is_down(b)
            c.create_rectangle(x0, 22, x0 + 100, 44, fill=hi if on else COL["bg"],
                               outline=hi if self._hot(b, now) else COL["line"], width=2)
            c.create_text(x0 + 50, 33, text=b, fill=COL["bg"] if on else fg, font=font_b)
            tagtext(x0 + 50, 47, b)

        # sticks
        def stick(cx, cy, axx, axy, click, label):
            r = 52
            vx = axis_value(m, axx, p.raw(axx), deadzone=False) if live else 0.0
            vy = axis_value(m, axy, p.raw(axy), deadzone=False) if live else 0.0
            pressed = live and p.is_down(click)
            ring = hi if (pressed or self._hot(axx, now) or self._hot(axy, now)) else COL["line"]
            c.create_oval(cx - r, cy - r, cx + r, cy + r, outline=ring, width=4 if pressed else 2)
            dz = r * m.dz_stick / 100
            c.create_oval(cx - dz, cy - dz, cx + dz, cy + dz, outline=dim, dash=(2, 2))
            c.create_line(cx - r, cy, cx + r, cy, fill=COL["line"])
            c.create_line(cx, cy - r, cx, cy + r, fill=COL["line"])
            dx, dy = cx + vx * r, cy + vy * r
            c.create_oval(dx - 7, dy - 7, dx + 7, dy + 7, fill=COL["accent"], outline="white")
            c.create_text(cx, cy + r + 10, text=label, fill=fg, font=font_b)
            rawt = f"{p.raw(axx)}, {p.raw(axy)}" if live else "-"
            c.create_text(cx, cy + r + 23, text=f"raw {rawt}", fill=dim, font=font_s)
            t = self._tags_for(axx) + self._tags_for(axy) + self._tags_for(click)
            if t:
                c.create_text(cx, cy - r - 10, text=" ".join(t), fill=COL["accent"], font=font_b)

        stick(150, 120, "LX", "LY", "L3", "Left stick (L3)")
        stick(355, 245, "RX", "RY", "R3", "Right stick (R3)")

        # d-pad
        cx, cy, s = 175, 255, 13
        for b, (dx, dy) in (("DUP", (0, -1)), ("DDOWN", (0, 1)), ("DLEFT", (-1, 0)), ("DRIGHT", (1, 0))):
            x, y = cx + dx * 2 * s, cy + dy * 2 * s
            on = live and p.is_down(b)
            c.create_rectangle(x - s, y - s, x + s, y + s, fill=hi if on else COL["bg"],
                               outline=hi if self._hot(b, now) else COL["line"], width=2)
            t = self._tags_for(b)
            if t:
                c.create_text(x + dx * 30, y + dy * 22, text=" ".join(t), fill=COL["accent"], font=font_s)
        # face buttons
        fx, fy = 435, 120
        for b, (dx, dy) in (("Y", (0, -1)), ("A", (0, 1)), ("X", (-1, 0)), ("B", (1, 0))):
            x, y = fx + dx * 30, fy + dy * 30
            on = live and p.is_down(b)
            c.create_oval(x - 14, y - 14, x + 14, y + 14, fill=COL[b] if on else COL["bg"],
                          outline=hi if self._hot(b, now) else COL[b], width=2)
            c.create_text(x, y, text=b, fill="white" if on else COL[b], font=font_b)
            t = self._tags_for(b)
            if t:
                c.create_text(x + dx * 34, y + dy * 24, text=" ".join(t), fill=COL["accent"], font=font_s)
        # centre buttons
        for b, x, y, r, lab in (("VIEW", 245, 110, 10, "View"), ("HOME", 280, 75, 15, "Home"),
                                ("MENU", 315, 110, 10, "Menu"), ("SHARE", 280, 140, 8, "Share")):
            on = live and p.is_down(b)
            c.create_oval(x - r, y - r, x + r, y + r, fill=hi if on else COL["bg"],
                          outline=hi if self._hot(b, now) else COL["line"], width=2)
            c.create_text(x, y + r + 8, text=lab, fill=dim, font=font_s)
            t = self._tags_for(b)
            if t:
                c.create_text(x, y - r - 8, text=" ".join(t), fill=COL["accent"], font=font_s)
        if not live:
            c.create_text(280, 312, text="no pad data - connect the car (or try Demo)", fill=dim,
                          font=("Segoe UI", 10, "italic"))
        if self.learner:
            c.create_rectangle(0, 296, 560, 330, fill="#3a2f0b", width=0)
            c.create_text(280, 313, text=f"LEARN: {self.learn_prompt}", fill=hi, font=font_b)
        w, h = c.winfo_width(), c.winfo_height()
        if w > 50 and h > 50:
            k = min(w / 560, h / 330)
            if abs(k - 1.0) > 0.01:
                c.scale("all", 0, 0, k, k)
            dx = (w - 560 * k) / 2  # centre the drawing in the panel
            if dx > 1:
                c.move("all", dx, 0)

    def _update_values(self):
        m, p = self.local_map, self.pad
        for ax, cells in self.val_lbls.items():
            if not self.pad_valid:
                for cl in cells:
                    cl.configure(text="-")
                continue
            raw = p.raw(ax)
            cells[0].configure(text=f"{raw:6d}")
            cells[1].configure(text=fmt_value(ax, axis_value(m, ax, raw, deadzone=False)))
            cells[2].configure(text=fmt_value(ax, axis_value(m, ax, raw)))
            cells[3].configure(text=" ".join(self._tags_for(ax)) or "")

    def _draw_car(self, now):
        c = self.wc
        c.delete("all")
        car, live = self.car, self.car is not None and self.link is not None
        limit = car.limit if car else 50
        pl, pr = wheel_targets(self.local_map, self.pad, limit) if self.pad_valid else (0.0, 0.0)

        def gauge(x, label, dir_code, duty, prev_t):
            top, bot, mid = 26, 206, 116
            c.create_rectangle(x - 34, top, x + 34, bot, outline=COL["line"], width=2)
            c.create_line(x - 40, mid, x + 40, mid, fill=COL["dim"])
            h = (duty / PWM_MAX) * (mid - top - 2)
            col = {1: COL["fwd"], -1: COL["rev"], 2: COL["brk"]}.get(dir_code, COL["dim"])
            if dir_code == 1:
                c.create_rectangle(x - 30, mid - h, x + 30, mid, fill=col, width=0)
            elif dir_code == -1:
                c.create_rectangle(x - 30, mid, x + 30, mid + h, fill=col, width=0)
            elif dir_code == 2:
                c.create_rectangle(x - 30, top + 2, x + 30, bot - 2, fill=col, width=0, stipple="gray25")
            pdir, pduty = wheel_pwm(prev_t)
            ph = (pduty / PWM_MAX) * (mid - top - 2)
            py = mid - ph if pdir == "FWD" else mid + ph
            if pdir != "---":
                c.create_line(x + 38, py, x + 50, py, fill=COL["hi"], width=3)
            c.create_text(x, 12, text=label, fill=COL["fg"], font=("Segoe UI", 10, "bold"))
            c.create_text(x, 222, text=f"{DIR_TEXT.get(dir_code, '---')}  pwm {duty}", fill=col,
                          font=("Consolas", 11, "bold"))
            c.create_text(x, 240, text=f"preview {pdir} {pduty}", fill=COL["hi"], font=("Consolas", 9))

        gauge(85, "LEFT wheel", car.dir_l if live else 0, car.duty_l if live else 0, pl)
        gauge(245, "RIGHT wheel", car.dir_r if live else 0, car.duty_r if live else 0, pr)
        c.create_text(165, 116, text="0", fill=COL["dim"], font=("Segoe UI", 8))

        # state + info
        if not self.link:
            st, hint = "NOT CONNECTED", "Pick the port and click Connect (close the Arduino Serial Monitor first)."
        elif not car:
            st, hint = "WAITING", "Waiting for the car... (BT_Car_Drive_BP32 with mapping support, 115200 baud)"
        elif not car.pad_connected:
            st, hint = "NO PAD", "Turn the X10 on (BT mode) - it reconnects by itself once paired."
        elif car.failsafe:
            st, hint = "FAILSAFE", "No pad data - the car braked. Release forward/reverse when data is back."
        elif car.armed and car.need_release:
            st, hint = "RELEASE THROTTLE", "Let go of forward/reverse to drive again."
        elif car.armed:
            st, hint = "ARMED", f"{self.local_map.fwd} forward, {self.local_map.rev} reverse, " \
                                f"{self.local_map.steer} steers, {self.local_map.stop} stops."
        else:
            st, hint = "DISARMED", f"Press {self.local_map.arm} on the pad (or ARM here) to drive."
        self.state_lbl.configure(text=st)
        self.state_hint.configure(text=hint)
        rate = 0.0
        if len(self.seq_hist) >= 2:
            (t0, s0), (t1, s1) = self.seq_hist[0], self.seq_hist[-1]
            if t1 > t0:
                rate = (s1 - s0) / (t1 - t0)
        info = [f"Pad updates: {rate:.0f} per second"]
        if car:
            info.append(f"Last pad data: {car.ms_since_data} ms ago")
            info.append(f"Speed limit: {car.limit} %")
        info.append("Yellow tick / 'preview' = what this mapping will do (steady state).")
        self.info_lbl.configure(text="\n".join(info))
        self.pad_lbl.configure(text=f"Pad: {self.conn[1] or 'connected'}" if self.conn[0] else "Pad: not connected",
                               style="Ok.TLabel" if self.conn[0] else "Dim.TLabel")
        self.car_lbl.configure(text=f"Car: {self.hello[0]}" if self.hello else "Car: -",
                               style="Ok.TLabel" if self.hello else "Dim.TLabel")
        if car and abs(self.limit_scale.get() - car.limit) > 0.5 and not self._limit_dragging():
            self.limit_scale.set(car.limit)

    def _limit_dragging(self):
        try:
            return "pressed" in self.limit_scale.state()
        except Exception:
            return False

    def _draw_raw(self, now):
        t = self.raw_text
        t.delete("1.0", "end")
        t.insert("end", "byte  value  bits (7..0)\n")
        for i, b in enumerate(self.raw.bytes):
            hot = now - self.raw.changed_at.get(i, -10) < 1.0
            kind = "analog" if self.raw.is_analog(i, now) else ""
            t.insert("end", f"{i:4d}  {b:5d}  {b:08b}  {kind}\n", ("hot",) if hot else ())

    def _log(self, line):
        self.log_text.insert("end", line + "\n")
        if int(self.log_text.index("end-1c").split(".")[0]) > 2000:
            self.log_text.delete("1.0", "500.0")
        self.log_text.see("end")


class CalibrationDialog(tk.Toplevel if tk else object):
    STEPS = {
        "center": "Step 1 of 2: let go of BOTH sticks and BOTH triggers. Measuring rest positions...",
        "range": "Step 2 of 2: rotate BOTH sticks in full circles (all the way to the edge), and squeeze "
                 "BOTH triggers fully, a few times...",
        "done": "Done. Check the values, then Apply (and Send + Save to put them on the car).",
    }

    def __init__(self, app, center_s=2.0, range_s=10.0):
        super().__init__(app)
        self.app = app
        self.center_s, self.range_s = center_s, range_s
        self.title("Calibrate sticks and triggers")
        self.configure(bg=COL["bg"])
        self.transient(app)
        self.protocol("WM_DELETE_WINDOW", self.cancel)
        f = ttk.Frame(self, padding=10)
        f.pack(fill="both", expand=True)
        self.step = ttk.Label(f, text="Press Start, then follow the instructions. Takes about 12 s.",
                              wraplength=460, justify="left", font=("Segoe UI", 11, "bold"))
        self.step.pack(anchor="w")
        self.bar = ttk.Progressbar(f, length=460, maximum=1.0)
        self.bar.pack(fill="x", pady=8)
        self.tree = ttk.Treeview(f, columns=("rest", "min", "max", "new"), height=6)
        self.tree.heading("#0", text="Axis")
        for col, txt in (("rest", "rest"), ("min", "seen min"), ("max", "seen max"), ("new", "new min/centre/max")):
            self.tree.heading(col, text=txt)
            self.tree.column(col, width=95 if col != "new" else 150, anchor="e")
        self.tree.column("#0", width=50)
        for ax in AXES:
            self.tree.insert("", "end", iid=ax, text=ax, values=("", "", "", ""))
        self.tree.pack(fill="x")
        self.problems = ttk.Label(f, text="", style="Err.TLabel", wraplength=460, justify="left")
        self.problems.pack(fill="x", pady=6)
        b = ttk.Frame(f)
        b.pack(fill="x")
        self.start_btn = ttk.Button(b, text="Start", command=self.start)
        self.start_btn.pack(side="left")
        self.apply_btn = ttk.Button(b, text="Apply", command=self.apply, state="disabled")
        self.apply_btn.pack(side="left", padx=6)
        ttk.Button(b, text="Cancel", command=self.cancel).pack(side="right")
        self.result = None

    def start(self):
        self.app.calib = Calibrator(time.monotonic(), self.center_s, self.range_s)
        self.start_btn.configure(state="disabled")
        self.apply_btn.configure(state="disabled")
        self.problems.configure(text="")

    def tick(self, now):
        cal = self.app.calib
        if cal is None:
            return
        self.step.configure(text=self.STEPS[cal.phase])
        self.bar["value"] = cal.progress(now)
        for ax in AXES:
            rest = f"{cal.rest[ax]:.0f}" if cal.rest else f"{cal.sum[ax] / max(cal.n, 1):.0f}"
            lo = "" if cal.lo[ax] == math.inf else f"{cal.lo[ax]:.0f}"
            hi = "" if cal.hi[ax] == -math.inf else f"{cal.hi[ax]:.0f}"
            self.tree.item(ax, values=(rest, lo, hi, self.tree.item(ax, "values")[3]))
        if cal.phase == "done" and self.result is None:
            self.result, probs = cal.result()
            for ax, v in self.result.items():
                vals = list(self.tree.item(ax, "values"))
                vals[3] = f"{v[0]} / {v[1]} / {v[2]}"
                self.tree.item(ax, values=vals)
            self.problems.configure(text="\n".join(probs) if probs else "All axes look good.",
                                    style="Err.TLabel" if probs else "Ok.TLabel")
            self.apply_btn.configure(state="normal" if self.result else "disabled")
            self.start_btn.configure(state="normal", text="Again")
            self.app.calib = None

    def apply(self):
        if self.result:
            self.app.local_map.cal.update(self.result)
            self.app._load_map_into_widgets(self.app.local_map)
            self.app._set_status(f"Calibration applied for {', '.join(self.result)}. Send + Save to use it.",
                                 "Warn.TLabel")
        self.cancel()

    def cancel(self):
        self.app.calib = None
        self.app.calib_dialog = None
        self.destroy()


def grab_own_window(app, path):
    """Save an image of this app's own window only (Windows PrintWindow), even if
    other windows cover it - never a screen-area grab."""
    if sys.platform != "win32":
        raise RuntimeError("window capture is only implemented on Windows")
    import ctypes
    from ctypes import wintypes
    from PIL import Image
    user32, gdi32 = ctypes.windll.user32, ctypes.windll.gdi32
    H = ctypes.c_void_p
    user32.GetWindowDC.restype = H
    user32.GetWindowDC.argtypes = [H]
    user32.ReleaseDC.argtypes = [H, H]
    user32.GetWindowRect.argtypes = [H, ctypes.POINTER(wintypes.RECT)]
    user32.PrintWindow.argtypes = [H, H, wintypes.UINT]
    gdi32.CreateCompatibleDC.restype = H
    gdi32.CreateCompatibleDC.argtypes = [H]
    gdi32.CreateCompatibleBitmap.restype = H
    gdi32.CreateCompatibleBitmap.argtypes = [H, ctypes.c_int, ctypes.c_int]
    gdi32.SelectObject.restype = H
    gdi32.SelectObject.argtypes = [H, H]
    gdi32.DeleteObject.argtypes = [H]
    gdi32.DeleteDC.argtypes = [H]

    class BITMAPINFOHEADER(ctypes.Structure):
        _fields_ = [("biSize", wintypes.DWORD), ("biWidth", wintypes.LONG), ("biHeight", wintypes.LONG),
                    ("biPlanes", wintypes.WORD), ("biBitCount", wintypes.WORD), ("biCompression", wintypes.DWORD),
                    ("biSizeImage", wintypes.DWORD), ("biXPelsPerMeter", wintypes.LONG),
                    ("biYPelsPerMeter", wintypes.LONG), ("biClrUsed", wintypes.DWORD),
                    ("biClrImportant", wintypes.DWORD)]

    gdi32.GetDIBits.argtypes = [H, H, wintypes.UINT, wintypes.UINT, ctypes.c_void_p,
                                ctypes.POINTER(BITMAPINFOHEADER), wintypes.UINT]
    hwnd = H(int(app.wm_frame(), 16))
    rect = wintypes.RECT()
    user32.GetWindowRect(hwnd, ctypes.byref(rect))
    w, h = rect.right - rect.left, rect.bottom - rect.top
    hdc_win = user32.GetWindowDC(hwnd)
    hdc_mem = gdi32.CreateCompatibleDC(hdc_win)
    bmp = gdi32.CreateCompatibleBitmap(hdc_win, w, h)
    old = gdi32.SelectObject(hdc_mem, bmp)
    try:
        if not user32.PrintWindow(hwnd, hdc_mem, 2):  # PW_RENDERFULLCONTENT
            raise RuntimeError("PrintWindow failed")
        bih = BITMAPINFOHEADER()
        bih.biSize, bih.biWidth, bih.biHeight = ctypes.sizeof(BITMAPINFOHEADER), w, -h
        bih.biPlanes, bih.biBitCount, bih.biCompression = 1, 32, 0
        buf = ctypes.create_string_buffer(w * h * 4)
        gdi32.GetDIBits(hdc_mem, bmp, 0, h, buf, ctypes.byref(bih), 0)
        Image.frombuffer("RGB", (w, h), buf, "raw", "BGRX", 0, 1).save(path)
    finally:
        gdi32.SelectObject(hdc_mem, old)
        gdi32.DeleteObject(bmp)
        gdi32.DeleteDC(hdc_mem)
        user32.ReleaseDC(hwnd, hdc_win)


# --------------------------------------------------------------------------
# Self-test: drives the real GUI with the demo car and checks the results
# --------------------------------------------------------------------------
def run_selftest(app, show, screenshot):
    checks = []
    log = []
    t_start = time.monotonic()
    state = {"done": False}
    app.exit_code = 1  # stays 1 unless every check passes

    def check(name, ok, detail=""):
        checks.append((name, bool(ok), detail))

    def demo():
        return app.link if isinstance(app.link, DemoLink) else None

    def wait_until(pred, timeout, then, label):
        t0 = time.monotonic()

        def step():
            if state["done"]:
                return
            if demo() is None:
                check(label, False, "demo car disconnected - was the window closed?")
                finish()
                return
            if pred():
                then()
            elif time.monotonic() - t0 > timeout:
                check(label, False, "timed out")
                finish()
            else:
                app.after(50, step)
        step()

    def s1():
        check("demo connected + @HELLO", app.hello is not None)
        check("@MAP adopted", app.car_map is not None and app.local_map == app.car_map)
        check("pad stream", app.pad_valid and len(app.seq_hist) > 5)
        wait_until(lambda: 1.0 <= demo().demo_time() < 3.0, 15, s2, "wait demo idle before learn")

    def s2():
        app._start_learn("steer")
        wait_until(lambda: app.learner is None, 20, s3, "learn steer")

    def s3():
        check("learn steer -> LX", app.local_map.steer == "LX" and app.local_map.steer_inv == 0,
              f"got {app.local_map.steer} inv={app.local_map.steer_inv}")
        wait_until(lambda: 6.2 <= demo().demo_time() < 6.8, 15, s3b, "wait before learn fwd")

    def s3b():
        app._start_learn("fwd")
        wait_until(lambda: app.learner is None, 20, s3c, "learn fwd")

    def s3c():
        check("learn fwd -> RT", app.local_map.fwd == "RT", f"got {app.local_map.fwd}")
        check("history has events", app.hist_list.size() > 0 or len(app.hist_pending) > 0)
        wait_until(lambda: 23.2 <= demo().demo_time() < 24.0, 20, s4, "wait demo idle before calibration")

    def s4():
        app._open_calibration()
        app.calib_dialog.center_s, app.calib_dialog.range_s = 0.9, 7.3
        app.calib_dialog.start()
        wait_until(lambda: app.calib_dialog is not None and app.calib_dialog.result is not None, 20, s5,
                   "calibration finished")

    def s5():
        res = app.calib_dialog.result
        ok_lx = res and abs(res["LX"][1] - DemoLink.CENTER["LX"]) <= 3
        ok_rt = res and 650 <= res["RT"][2] <= DemoLink.TRIG_MAX["RT"]
        check("calibration found off-centre LX", ok_lx, f"LX={res.get('LX') if res else None}")
        check("calibration found short RT", ok_rt, f"RT={res.get('RT') if res else None}")
        app.calib_dialog.apply()
        app.raw_var.set(1)
        app._send("@raw 1")
        app.local_map.arm, app.local_map.stop = "A", "MENU"  # swap-like change exercises ordering
        app._load_map_into_widgets(app.local_map)
        app._send_mapping()
        wait_until(lambda: app.car_map is not None and app.local_map == app.car_map, 10, s6, "mapping sent")

    def s6():
        check("send mapping (arm/stop change accepted)", not app.errors, "; ".join(app.errors))
        app._save_on_car()
        wait_until(lambda: app.car_saved, 10, s7, "save in flash")

    def s7():
        check("saved in car flash", app.car_saved)
        check("raw bytes streaming", len(app.raw.bytes) == 16, f"{len(app.raw.bytes)} bytes")
        app._send("@set arm MENU")  # firmware must reject arm == stop
        app.after(400, s8)

    def s8():
        check("car rejects arm == stop", any("arm_and_stop_must_differ" in e for e in app.errors), str(app.errors))
        p = Pad(rt=870)
        left, right = wheel_targets(app.local_map, p, 50)
        p = Pad(rt=app.local_map.cal["RT"][2])
        left, right = wheel_targets(app.local_map, p, 50)
        check("preview: calibrated RT full -> 50 %", abs(left - 0.5) < 0.02 and abs(right - 0.5) < 0.02,
              f"{left:.3f} {right:.3f}")
        app.local_map.arm, app.local_map.stop = "MENU", "B"
        app._load_map_into_widgets(app.local_map)
        app._send_mapping()
        app.after(1200, lambda: s9(screenshot))

    def s9(screenshot):
        app._update_map_status()
        if screenshot:
            app.update()
            try:
                grab_own_window(app, screenshot)
                log.append(f"screenshot saved: {screenshot}")
            except Exception as exc:
                log.append(f"screenshot skipped: {exc}")
        finish()

    def finish():
        if state["done"]:
            return
        state["done"] = True
        ok = all(c[1] for c in checks) and checks
        for name, good, detail in checks:
            print(f"  [{'PASS' if good else 'FAIL'}] {name}" + (f"  ({detail})" if detail and not good else ""))
        for line in log:
            print("  " + line)
        print(f"SELFTEST {'PASSED' if ok else 'FAILED'} in {time.monotonic() - t_start:.1f} s")
        app.exit_code = 0 if ok else 1
        try:
            app._on_close()
        except tk.TclError:  # window already gone
            pass

    if not show:
        app.withdraw()
    app.after(1200, s1)
    return state


def main(argv=None):
    ap = argparse.ArgumentParser(description=APP_TITLE)
    ap.add_argument("--demo", action="store_true", help="start with the simulated car (no hardware)")
    ap.add_argument("--demo-speed", type=float, default=1.0, help=argparse.SUPPRESS)
    ap.add_argument("--selftest", action="store_true", help="run an automatic check with the demo car")
    ap.add_argument("--show", action="store_true", help="show the window during --selftest")
    ap.add_argument("--screenshot", help=argparse.SUPPRESS)
    args = ap.parse_args(argv)
    if tk is None:
        print("tkinter is not available in this Python. Install Python from python.org (it includes tkinter).")
        return 2
    if sys.platform == "win32":
        try:
            import ctypes
            ctypes.windll.shcore.SetProcessDpiAwareness(1)
        except Exception:
            pass
    if args.selftest:
        args.demo_speed = 4.0
    app = App(args)
    app.exit_code = 0
    test_state = None
    if args.selftest:
        test_state = run_selftest(app, args.show or bool(args.screenshot), args.screenshot)
    app.mainloop()
    if test_state is not None and not test_state["done"]:
        print("SELFTEST ABORTED: the window was closed before the test finished")
        return 1
    return app.exit_code


if __name__ == "__main__":
    sys.exit(main())
