# Step 2 — Drive a two-motor car from the gamepad

**Sketch:** `firmware/BT_Car_Drive_BP32` (Bluepad32 board). Built on the step-1 sketch: same pairing over Serial, the same diagnostics, and the same commands.

**Status:** built, and compiles with esp32-bluepad32 4.1.0 (731 KB flash, 55 %). **Not yet tested on the car.**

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
  - `drive = RT − LT` after deadzones, in −1…1.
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

## Safety
- The car is disarmed at boot and after every (re)connect. Arming is refused while a trigger is pressed.
- Disarms when the controller disconnects or the sketch switches to another controller.
- **Failsafe:** no controller data for `FAILSAFE_MS` (1 s) → the motors ramp to 0. They resume when data returns.
  - Needed because Bluepad32 4.1.0 doesn't shorten the Bluetooth link supervision timeout; the Classic default is about 20 s.
  - Risk: if the X10 only reports when something changes, holding a trigger perfectly still could trip it. `i` shows *pad updates/s* to check.
- Ramping: `RAMP_MS` = 250 ms from 0 to full scale.
- Scanning is off while a pad is connected. Bluepad32 4.1.0's `scan_stop` only stops inquiry and the ESP32 stays connectable, so the bonded pad can reconnect when Home is pressed.

## To verify on the car
1. `t` motor test with the wheels lifted. Check each wheel's direction, set `INVERT_*` as needed.
2. Arm, then make small RT/LT inputs: check proportional speed and the direction of each trigger.
3. Steering direction (stick right → turns right), forward and reverse.
4. Failsafe: switch the pad off while driving. The motors should stop within about 1 s and the car should disarm.
5. Holding RT steady for a few seconds should not trip the failsafe (watch *pad updates/s*).
6. Tune `MIN_DUTY` and `TURN_GAIN` for the actual motors and battery.
