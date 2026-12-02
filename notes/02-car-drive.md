# Step 2 — Drive a two-motor car from the gamepad

**Sketch:** `firmware/BT_Car_Drive_BP32` (Bluepad32 board). Built on the step-1 sketch: same pairing over Serial, the same diagnostics, and the same commands.

**Status:** compiles with esp32-bluepad32 4.1.0 (733 KB flash, 55 %). The safety logic was checked in a host simulation. **Not yet tested on the car.**

**Update (2 Dec 2026):** the controls are now remappable. The mapping, deadzones and stick/trigger calibration are stored in the car's flash, and the PC app `tools/controller_mapper` edits them. The defaults below are unchanged. See [`03-controller-mapper.md`](03-controller-mapper.md).

## Hardware (as stated)
- The ESP32 DevKit V1 sits **on the car** and drives the motors directly.
- **Two motors, tank/differential steering.**
- **L298N** driver.

## Controls (as requested)
- **RT**: forward, proportional to how hard it is pressed.
- **LT**: reverse, proportional.
- **Left stick X**: steer.
- Added for safety and testing:
  - Menu arms, B stops and disarms.
  - D-pad ↑/↓ changes the speed limit (10–100 %, starts at 50 %).

## Design
- **Mixing (arcade).**
  - `drive = forward − reverse` (RT − LT by default) after calibration and deadzones, in −1…1.
  - `steer = stickX × TURN_GAIN`.
  - `left = drive + steer`, `right = drive − steer`.
  - Normalise when either value exceeds 1, so the turn ratio is kept.
  - Scale by the speed limit.
  - Stick right always turns the nose right, in reverse too (joystick-style, not car-style). When stopped, the car turns on the spot.
- **L298N output.**
  - INx pins set the direction; ENx carries the PWM (LEDC, 1 kHz, 8-bit).
  - Below 1 % output, the motor coasts (EN 0, IN1 = IN2 = LOW).
  - 0…1 is mapped onto `MIN_DUTY`…255, so low throttle still moves the car despite the L298N's voltage drop.
- **LEDC across core versions.** Uses `ledcAttach/ledcWrite(pin)` when `ESP_ARDUINO_VERSION_MAJOR >= 3`, else `ledcSetup/ledcAttachPin/ledcWrite(channel)`. The Bluepad32 4.1.0 board package is on core 2.x.
- **Pins:** ENA 32, IN1 33, IN2 25, ENB 13, IN3 26, IN4 27, LED 2 (on = armed). This avoids the strapping pins and GPIO 14, which pulses at boot.

## Connection-loss safety (layers; requested 2 Dec 2026)
1. **Link supervision timeout = 2 s.**
   - `gap_set_link_supervision_timeout(3200)` (0.625 ms units), queued onto BTstack's thread with `btstack_run_loop_execute_on_main_thread()` from `setup()`.
   - BTstack writes it on connection complete when the ESP32 is master. Bluepad32 4.1.0 calls `hci_set_master_slave_policy(HCI_ROLE_MASTER)`, so the ESP32 is also master on reconnects the pad starts.
   - The BTstack default is 0x7D00 = 20 s.
2. **Data watchdog.**
   - No pad data for `FAILSAFE_MS` (500 ms) → brake for `BRAKE_MS` (300 ms), then hold at 0.
   - When data returns, driving resumes only after both triggers are back in the deadzone (`g_needNeutral`), so there's no lurch.
   - No data for `REARM_AFTER_MS` (3 s) → disarm.
3. **Disconnect cut on the BT task.** The `on_device_disconnected` wrapper calls `cutMotorsRaw()` (EN = 0, IN = LOW) at once and sets `g_cutRequest`; `loop()` then brakes and disarms.
4. **Motor watchdog.** An `esp_timer` checks every 50 ms. If the motors are active and `loop()` hasn't refreshed `g_motorKickMs` for `MOTOR_WATCHDOG_MS` (300 ms), it cuts them and `loop()` disarms. The motor test uses `waitKicking()` instead of `delay()` so it doesn't trip.
5. **Arming.** Disarmed at boot and on every (re)connect. Menu arms only with both triggers released; B brakes and disarms.
- **Brake:** the L298N fast stop (EN = PWM_MAX, IN1 = IN2 = LOW).
- **Hardware recommendation:** 10 kΩ pull-downs on ENA/ENB, since the pins float during boot or reset.
- **Remaining risk:** if the X10 only sends reports on change, holding a trigger perfectly still trips layer 2. `i` shows *pad updates/s* so this can be checked on the car.

## Serial output
- The status line shows the **PWM duty** per wheel (0–255) with FWD / REV / BRK / ---, at most 5 lines/s, only on change.
- No hex in normal output. VID/PID was removed from the connect messages, and the Bluepad32 debug log no longer switches on automatically while connecting (`v` still toggles it). Raw HID reports appear only with `r`.

## Host simulation (2 Dec 2026)
The sketch's control loop was run on a PC with simulated time and pad data:
- Full RT at a 50 % limit → PWM 173.
- 0.5 s of silence → FAILSAFE, BRK 255 for 0.3 s, then 0.
- Data back with RT held → stays at 0. Triggers released → driving again.
- 3.5 s of silence → disarmed at 3 s.
- BT disconnect → PWM 0 at once, then disarmed.
- Loop frozen 0.4 s → watchdog cut the motors, then disarmed.
- Stick right while stopped → left FWD 148, right REV 148.

## To verify on the car
1. `t` motor test with the wheels lifted. Check each wheel's direction, set `INVERT_*` as needed.
2. Arm, then make small RT/LT inputs: check proportional speed and the direction of each trigger.
3. Steering direction (stick right → turns right), forward and reverse.
4. Failsafe: switch the pad off while driving. The motors should stop within about 1 s and the car should disarm.
5. Holding RT steady for a few seconds should not trip the failsafe (watch *pad updates/s*).
6. Tune `MIN_DUTY` and `TURN_GAIN` for the actual motors and battery.
