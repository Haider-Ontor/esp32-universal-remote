"""Logic tests for controller_mapper.py (no GUI, no hardware).

Run:  python -m pytest test_controller_mapper.py      or   python test_controller_mapper.py
"""
import queue
import time

import controller_mapper as cm


def pad(**kw):
    return cm.Pad(**kw)


def test_parse_lines():
    assert cm.parse_line("@PAD 7 -12 3 0 0 0 900 1 2 4") == ("pad", cm.Pad(7, -12, 3, 0, 0, 0, 900, 1, 2, 4))
    kind, car = cm.parse_line("@CAR 1 0 0 1 173 -1 97 50 1 12")
    assert kind == "car" and car.armed == 1 and car.duty_l == 173 and car.dir_r == -1
    assert cm.parse_line("@RAW 3 1 2 255") == ("raw", [1, 2, 255])
    kind, fields = cm.parse_line("@MAP steer=LX fwd=RT cal_LX=-500,10,490 saved=1")
    assert kind == "map" and cm.CarMap.from_map_fields(fields).cal["LX"] == (-500, 10, 490)
    assert cm.parse_line("@CONN 1 Xbox Wireless") == ("conn", (True, "Xbox Wireless"))
    assert cm.parse_line("[car] ARMED") == ("log", "[car] ARMED")
    assert cm.parse_line("@PAD broken") == ("log", "@PAD broken")


def test_buttons_decode_bluepad32_bits():
    p = pad(buttons=0x001 | 0x200, misc=0x04, dpad=0x08)
    assert p.pressed() == {"A", "R3", "MENU", "DLEFT"}


def test_axis_value_calibration_and_deadzone():
    m = cm.CarMap()
    m.cal["LX"] = (-480, 30, 470)
    assert cm.axis_value(m, "LX", 30) == 0.0                     # new centre reads zero
    assert abs(cm.axis_value(m, "LX", 470, deadzone=False) - 1.0) < 1e-9
    assert abs(cm.axis_value(m, "LX", -480, deadzone=False) + 1.0) < 1e-9
    m.cal["RT"] = (10, 0, 800)
    assert cm.axis_value(m, "RT", 800) == 1.0                    # short trigger still reaches 100 %
    assert cm.axis_value(m, "RT", 12) == 0.0                     # rest noise inside the deadzone


def test_wheel_mix_matches_firmware_cases():
    m = cm.CarMap()
    assert cm.wheel_targets(m, pad(rt=1023), 50) == (0.5, 0.5)
    left, right = cm.wheel_targets(m, pad(lx=512), 50)           # spin on the spot, 0.7 * 50 %
    assert abs(left - 0.35) < 1e-9 and abs(right + 0.35) < 1e-9
    assert cm.wheel_pwm(0.5) == ("FWD", 173)
    assert cm.wheel_pwm(-0.35) == ("REV", 148)
    assert cm.wheel_pwm(0.7) == ("FWD", 206)                     # float32 rounding like the ESP32
    assert cm.wheel_pwm(0.0) == ("---", 0)


def test_single_stick_throttle():
    m = cm.CarMap(fwd="LY", fwd_inv=1, rev="LY", rev_inv=0)
    assert cm.wheel_targets(m, pad(ly=-512), 100)[0] > 0.99      # stick up = forward
    assert cm.wheel_targets(m, pad(ly=511), 100)[0] < -0.99      # stick down = reverse
    assert not cm.map_warnings(m) or all("cancel" not in w for w in cm.map_warnings(m))


def test_map_validation():
    assert cm.map_errors(cm.CarMap()) == []
    assert cm.map_errors(cm.CarMap(stop="NONE"))
    assert cm.map_errors(cm.CarMap(arm="B", stop="B"))
    bad = cm.CarMap()
    bad.cal["LT"] = (0, 0, 50)
    assert cm.map_errors(bad)
    assert any("cancel" in w for w in cm.map_warnings(cm.CarMap(fwd="RT", rev="RT")))


def test_set_commands_swap_order():
    old = cm.CarMap(arm="MENU", stop="B")
    new = cm.CarMap(arm="B", stop="MENU")
    cmds = new.set_commands(old)
    assert cmds[0] == "set arm NONE" and cmds[-1] == "set arm B"
    assert cmds.index("set stop MENU") < cmds.index("set arm B")
    assert new.set_commands(new.copy()) == []


def test_input_tracker_isolates_events():
    m = cm.CarMap()
    t = cm.InputTracker()
    t.update(pad(), m, 0.0)
    ev = t.update(pad(buttons=0x002), m, 0.1)
    assert [e[1] for e in ev] == ["B pressed"] and t.last == "B pressed"
    ev = t.update(pad(), m, 0.4)
    assert ev[0][1].startswith("B released (held 0.30")
    ev = t.update(pad(lx=400), m, 0.5)
    assert ev[0][1] == "LX -> right"
    t.update(pad(lx=500), m, 0.6)
    ev = t.update(pad(lx=5), m, 0.7)
    assert "peak +0.98" in ev[0][1]
    ev = t.update(pad(rt=700), m, 0.8)
    assert ev[0][1] == "RT pressed" and t.active_now() == ["RT"]


def test_learner_axis_button_and_invert():
    m = cm.CarMap()
    lr = cm.Learner("fwd", "axis", pad(), m, 0.0)
    assert lr.feed(pad(rt=200), m, 0.1) is None
    assert lr.feed(pad(rt=900), m, 0.2) == ("done", "RT", 0)
    lr = cm.Learner("fwd", "axis", pad(), m, 0.0)
    assert lr.feed(pad(ly=-500), m, 0.1) == ("done", "LY", 1)    # pushed up = negative -> inverted
    lr = cm.Learner("arm", "button", pad(buttons=0x001), m, 0.0)  # A held at start is ignored...
    assert lr.feed(pad(buttons=0x001), m, 0.1) is None
    assert lr.feed(pad(), m, 0.2) is None
    assert lr.feed(pad(buttons=0x001), m, 0.3) == ("done", "A", 0)  # ...until pressed again
    lr = cm.Learner("stop", "button", pad(), m, 0.0, timeout=1.0)
    assert lr.feed(pad(), m, 2.0) == ("timeout",)


def test_calibrator():
    c = cm.Calibrator(0.0, center_s=1.0, range_s=1.0)
    t = 0.0
    while c.phase == "center":
        c.feed(pad(lx=20, ly=-15, rx=0, ry=5, lt=2, rt=1), t)
        t += 0.05
    for lx, ly, rx, ry, lt, rt in ((480, -500, 500, 500, 900, 850), (-460, 490, -500, -480, 0, 0)):
        c.feed(pad(lx=lx, ly=ly, rx=rx, ry=ry, lt=lt, rt=rt), t)
    c.feed(pad(lx=20), t + 1.1)
    assert c.phase == "done"
    cal, problems = c.result()
    assert problems == []
    assert cal["LX"][1] == 20 and cal["LX"][2] == 20 + int(460 * 0.97)
    assert cal["RT"] == (1, 0, 1 + int(849 * 0.97))
    c2 = cm.Calibrator(0.0, 0.1, 0.1)
    c2.feed(pad(), 0.0)
    for i in range(5):
        c2.feed(pad(), 0.2 + i * 0.01)
    c2.feed(pad(lx=50), 1.0)
    _, problems = c2.result()
    assert any("LX" in p for p in problems) and any("RT" in p for p in problems)


def test_raw_tracker_bit_events():
    r = cm.RawTracker()
    r.update([0, 0, 0], 0.0)
    ev = r.update([0, 0b100, 0], 0.1)
    assert ev == ["byte  1 bit 2: 0 -> 1   (value 0 -> 4)"]
    for i in range(8):                                  # byte 0 changes constantly = analog
        r.update([i * 10, 0b100, 0], 0.2 + i * 0.05)
    assert r.is_analog(0, 0.6) and not r.is_analog(1, 0.6)


def test_demo_link_protocol():
    q = queue.Queue()
    d = cm.DemoLink(q, speed=4.0)
    try:
        for c in ("@hello", "@set arm NONE", "@set stop MENU", "@set arm A", "@set arm MENU", "@save", "@map?"):
            d.send(c)
        time.sleep(0.4)
        lines = []
        while not q.empty():
            lines.append(q.get()[1])
        kinds = [cm.parse_line(x) for x in lines]
        assert any(k == "hello" for k, _ in kinds)
        assert any(k == "pad" for k, _ in kinds) and any(k == "car" for k, _ in kinds)
        assert "@ERR set arm arm_and_stop_must_differ" in lines
        last_map = [v for k, v in kinds if k == "map"][-1]
        m = cm.CarMap.from_map_fields(last_map)
        assert (m.arm, m.stop, last_map["saved"]) == ("A", "MENU", "1")
    finally:
        d.close()


if __name__ == "__main__":
    import inspect
    failed = 0
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and inspect.isfunction(fn):
            try:
                fn()
                print(f"  PASS {name}")
            except AssertionError as exc:
                failed += 1
                print(f"  FAIL {name}: {exc!r}")
    print("ALL PASSED" if not failed else f"{failed} FAILED")
    raise SystemExit(1 if failed else 0)
