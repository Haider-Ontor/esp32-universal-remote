# Step 2a — Controller mapper app (PC)

**App:** `tools/controller_mapper/controller_mapper.py` (Python 3.8+, Tkinter, pyserial).
**Firmware:** `firmware/BT_Car_Drive_BP32` with mapping support (the `@` host protocol, mapping stored in NVS).

**Status (2 Dec 2026):**
- The firmware compiles with esp32-bluepad32 4.1.0: 739,757 bytes flash (56 %), 89,540 bytes RAM, no warnings.
- 12 logic tests pass.
- The GUI self-test passes on Windows (Python 3.13) against the simulated car: 13 checks in about 23 s.
- **Not yet run against the real car and pad.**

## Request
A Python app to:
- map the controller;
- isolate inputs and show which button is pressed;
- handle two hall-effect thumbsticks and two pressure triggers (RT, LT);
- drive the car with the result.

## Decisions
- **The app talks to the car's ESP32 over USB serial, not to the pad directly.**
  - Windows sees the X10 through its own Xbox driver, so values would differ from what Bluepad32 gives the car.
  - Over serial, the app shows exactly what the car receives, and the mapping it writes is the one the car drives with.
  - No extra hardware is needed.
- **The mapping lives in the car** (NVS, `Preferences` namespace `carmap`, key `map`, magic `0xCA02`).
  - The car drives the same with or without the PC attached.
  - An invalid or missing map falls back to the defaults.
- **Mappable functions:**
  - axes: steer, forward, reverse, each with an invert option;
  - buttons: arm, stop, speed +, speed −;
  - deadzones: sticks and triggers, 0–50 %;
  - per-axis calibration: min / centre / max.
- **The car checks every change.**
  - A stop button is required, and arm and stop must differ.
  - Calibration ranges are checked.
  - Changing the mapping while armed disarms the car.
  - The app sends `arm NONE` first and the new arm button last, so an arm/stop swap never fails half-way.
- **Opening the port does not reset the ESP32:** the app opens it with DTR and RTS held low.

## Axis maths (firmware and app identical)
- **Triggers:**
  - `v = (raw − min) / (max − min)`, clamped to 0…1;
  - then deadzone: `v < dz → 0`, otherwise rescaled `(v − dz) / (1 − dz)`.
- **Sticks:**
  - each side of the centre uses its own span: `(raw − c) / (max − c)` or `(raw − c) / (c − min)`;
  - clamped to −1…1, then the same deadzone rescale on `|v|`.
- **Forward and reverse** take the positive part of their mapped axis, so a stick can also be used as the throttle.
- **Mixing** is unchanged from step 2: `drive = fwd − rev`, `steer × TURN_GAIN`, `l = drive + steer`, `r = drive − steer`, normalise, multiply by the limit, then `MIN_DUTY … 255`.
- **The app's preview emulates float32 (`struct`)**, so its PWM numbers match the ESP32's.
  - Compared over 5000 random cases (compiled firmware code vs app): max difference 5.5e-7.
  - 2 cases came out one PWM step apart, at exact rounding boundaries.

## Input isolation
- **Event thresholds** (with hysteresis, so noise doesn't produce events):
  - sticks: on at 0.30, off at 0.15;
  - triggers: on at 0.10, off at 0.05.
- **Learn:**
  - the first axis that moves by 0.6 or more is chosen;
  - a negative stick movement sets invert;
  - for buttons, the first newly pressed button is chosen;
  - it gives up after 12 s.
- **Calibration:** 2 s centre/rest, then 10 s of full movement.
  - The ends are pulled in by 3 %, so full deflection is reached reliably.
  - The app warns if a stick moved less than 100 per side or a trigger less than 200.
- **Raw report view:**
  - shows changed bytes and bits;
  - a byte that changes 6 or more times a second is labelled analog, which helps spot sticks and triggers in the raw report.

## Host protocol (version 1)
Every line starting with `@` is a machine command; everything else stays the normal human interface.
- `@hello` replies with `@HELLO BT_Car_Drive_BP32 1`, `@CONN`, `@MAP`, and starts the stream.
- `@stream 0|1` turns the stream on or off:
  - `@PAD seq lx ly rx ry lt rt dpad buttons misc` every 40 ms;
  - `@CAR armed failsafe needRelease dirL dutyL dirR dutyR limit padConnected msSinceData` every 100 ms.
- `@raw 0|1` turns on `@RAW len b0 …` (decimal).
- `@set <key> <val>` replies `@OK set <key>` or `@ERR set <key> <reason>`.
- Other commands: `@map?`, `@state`, `@save`, `@load`, `@defaults`, `@arm`, `@stop`, `@limit N`.
- 300 random `@set` / `@map?` round trips through the compiled parser: all accepted and echoed back identically.

## Problems found while building it
- **Arduino prototype generation.** Every new type (`CarMap`, `AxisCal`, enums) has to stay above the first function, or the IDE's generated prototypes fail to compile. Two functions used early need forward declarations.
- **First GUI screenshot problems:**
  - unreadable read-only comboboxes;
  - a clipped pad drawing;
  - the bottom tabs pushed off-screen.
  - Fixed with combobox styling, a scaled and centred canvas, and the notebook packed first at a fixed height.
- **Self-test screenshot.** A screen-area grab picked up whatever window was on top. It now captures only the app's own window (Windows `PrintWindow`).

## To verify with the real car and pad
1. Connect: the app shows *Pad: Xbox Wireless Controller*, and *Pad updates/s* is non-zero.
2. Press every button and move every axis: each is named correctly in *Last input*.
3. Calibrate. Check that both sticks reach ±1.00 and both triggers 100 % in the *Calibrated* column.
4. Send and save. Power-cycle the ESP32 and *Reload from car*: the mapping is kept.
5. With the wheels lifted: ARM, then gentle RT. The live PWM should match the yellow preview tick.
6. Hold RT perfectly still for 5 s. If FAILSAFE trips, the X10 only reports changes; raise `FAILSAFE_MS`.
