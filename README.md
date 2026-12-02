# ESP32 Universal Remote

One handheld **master remote** built on an ESP32 with physical joysticks. You pick a mode and it acts as the remote for a custom electronics project, a TV or an air conditioner, over **Bluetooth, Wi-Fi, RF or IR**. It can also **scan and read** signals on each of those.

The project is built one step at a time. **Step 1, a Bluetooth gamepad link, is working:** the ESP32 scans for Bluetooth gamepads, you pick one from the Serial Monitor, and it connects and streams the sticks and buttons. **Step 2 uses that link to drive a two-motor car.**

---

## Contents

- [Status](#status)
- [Hardware](#hardware)
- [Repository layout](#repository-layout)
- [Quick start](#quick-start)
- [Serial commands](#serial-commands)
- [Example session](#example-session)
- [Driving a car (step 2)](#driving-a-car-step-2)
- [How it works](#how-it-works)
- [Troubleshooting](#troubleshooting)
- [Acknowledgements](#acknowledgements)

---

## Status

| Step | Feature | State |
|---|---|---|
| 1 | Bluetooth gamepad link: scan Classic + BLE, pick a device over Serial, connect, read sticks and buttons | ✅ Working with the EasySMX X10 (2 Dec 2026) |
| 2 | Drive a two-motor car (L298N): RT forward, LT reverse, left stick steers, with layered connection-loss safety | 🧪 Builds; safety logic checked in a host simulation (2 Dec 2026); not yet tested on the car |
| 2b | More remote actions; mode selection | Planned |
| 3 | IR: send and learn (TV / AC codes) | Planned |
| 4 | RF (433 MHz): send and scan | Planned |
| 5 | Wi-Fi: control and scanning | Planned |

---

## Hardware

| Part | Notes |
|---|---|
| **ESP32 DevKit V1** (ESP32-WROOM-32) | Must be the **original ESP32**. It is the only ESP32 family member with Classic Bluetooth (BR/EDR). The ESP32-S3, C3 and C6 are BLE-only and can't talk to Classic gamepads. |
| **EasySMX X10** gamepad | Rear switch on **BT**. In this mode it pairs as *"Xbox Wireless Controller"* over **Classic** Bluetooth, like an Xbox One S pad. |
| USB cable | The DevKit V1 uses a CP210x USB-serial chip; it showed up as COM11 on Windows. |

---

## Repository layout

```
firmware/
├── BT_Gamepad_Select_BP32/    ← step 1: connect a pad, print its sticks/buttons (Bluepad32)
│   └── BT_Gamepad_Select_BP32.ino
├── BT_Car_Drive_BP32/         ← step 2: drive a 2-motor car through an L298N (Bluepad32)
│   └── BT_Car_Drive_BP32.ino
└── BLE_Scan_NimBLE/           ← BLE-only scanner (NimBLE), kept for BLE devices
    └── BLE_Scan_NimBLE.ino
notes/
├── 01-bt-gamepad-link.md      ← step-1 findings, decisions and debugging log
└── 02-car-drive.md            ← step-2 design: mixing, safety, tuning
```

Both `BT_…_BP32` sketches use the **Bluepad32 board**. `BLE_Scan_NimBLE` needs the **plain esp32 board**. They are not interchangeable; see [Troubleshooting](#troubleshooting).

---

## Quick start

### 1. Install board support (once)

In **Arduino IDE 2 → File → Preferences → Additional boards manager URLs**, add both:

```
https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json
https://raw.githubusercontent.com/ricardoquesada/esp32-arduino-lib-builder/master/bluepad32_files/package_esp32_bluepad32_index.json
```

Then in **Tools → Board → Boards Manager**, install **esp32** (Espressif) and **esp32_bluepad32** (Ricardo Quesada). No extra library is needed: Bluepad32 comes with its board package.

### 2. Build and upload

1. Open `firmware/BT_Gamepad_Select_BP32/BT_Gamepad_Select_BP32.ino`.
2. **Tools → Board → ESP32 + Bluepad32 Arduino → ESP32 Dev Module**.
3. Select the ESP32's COM port and click **Upload**.

Command-line build, verified on 2 Dec 2026 with esp32-bluepad32 4.1.0 (720 KB flash / 54%, 89 KB RAM):

```
arduino-cli compile --fqbn esp32-bluepad32:esp32:esp32 firmware/BT_Gamepad_Select_BP32
arduino-cli upload  --fqbn esp32-bluepad32:esp32:esp32 -p COM11 firmware/BT_Gamepad_Select_BP32
```

### 3. Pair the gamepad and test

1. Open the **Serial Monitor at 115200 baud**; any line ending works. Press **EN** on the board.
2. Check the boot text. It should show `Bluepad32 … Version: v4.1.0` and the banner `ESP32 Universal Remote - step 1 (v2): Bluetooth gamepad link`.
3. Turn off Bluetooth on any PC or phone the pad was paired with, so it doesn't reconnect there.
4. Put the X10 in pairing mode: switch on **BT**, then hold **Home ~3 s** until the LED flashes fast.
5. Type `f` (forget old pairings), then `s` (scan), then the **number** of the pad in the list.
6. Move the sticks and press buttons.

**It works** when you see `[diag] 2/4 Ready …`, then `Connected: …`, then lines like `L( 312,-140) R(0, 0) … | A` changing as you move. Once paired, pressing **Home** in BT mode should reconnect the pad to the ESP32.

---

## Serial commands

| Command | Action |
|---|---|
| `s` / `s 20` | Scan for 12 s (or the given seconds) and list gamepads, keyboards and mice, Classic and BLE |
| `1`, `2`, … | Connect to that device from the last list |
| `l` | Reprint the list (scanning keeps running in the background) |
| `x` | Cancel a pending connection |
| `d` | Disconnect |
| `i` | Status: device, link, battery, report counters |
| `f` | Forget all saved pairings |
| `r` | Show/hide raw HID report bytes |
| `v` | Show/hide Bluepad32's internal debug log |
| `h` | Help |

**Output values:** sticks run **−512 … 511**. Triggers (`LT`/`RT`) run **0 … 1023**. The D-pad shows as `N`, `NE`, `E` … `-`. Pressed buttons are listed by name: `A B X Y LB RB L2 R2 L3 R3 View Menu Home Share`.

---

## Example session

The output below shows the format only; addresses are masked and the values are illustrative.

```
> s
Scanning for 12 s (Classic + BLE) ...
  found XX:XX:XX:XX:XX:XX  gamepad   Xbox Wireless Controller

  #  RSSI  Address            Kind       Name
 --  ----  -----------------  ---------  ------------------------------
  1   -52  XX:XX:XX:XX:XX:XX  gamepad    Xbox Wireless Controller

> 1
Selected Xbox Wireless Controller [XX:XX:XX:XX:XX:XX].
[diag] 1/4 Bluetooth link up. Waiting for Bluepad32 to finish setting up the pad ...
[diag] 2/4 Ready after … ms: name "…", VID 0x…, PID 0x…, type #…, link Classic
Connected: …
[diag] 3/4 Handed to the sketch. Move a stick or press a button.
L(   0,   0) R(   0,   0) LT    0 RT    0  D-pad -  | -
L( 312,-140) R(   0,   0) LT    0 RT    0  D-pad -  | A
L(   0,   0) R(   0,   0) LT 1023 RT    0  D-pad N  | -
```

---

## Driving a car (step 2)

`firmware/BT_Car_Drive_BP32` drives a **two-motor (tank / differential) car** through an **L298N**. The ESP32 sits on the car, and the gamepad talks to it over Bluetooth. It uses the same board, the same pairing steps and the same Serial commands as step 1.

### Controls

| Pad | Action |
|---|---|
| **RT** | Forward. The harder you press, the faster. |
| **LT** | Reverse, also proportional. Pressing both triggers cancels out. |
| **Left stick ← →** | Steer. When stopped, the car turns on the spot. |
| **Menu** | **Arm** the motors (both triggers must be released). |
| **B** | **Stop** and disarm. |
| **D-pad ↑ / ↓** | Speed limit +10 % / −10 % (starts at 50 %) |

### Wiring (L298N → ESP32 DevKit V1)

| L298N | ESP32 | |
|---|---|---|
| ENA | GPIO 32 | left motor speed (PWM) |
| IN1 / IN2 | GPIO 33 / GPIO 25 | left motor direction, motor on OUT1/OUT2 |
| ENB | GPIO 13 | right motor speed (PWM) |
| IN3 / IN4 | GPIO 26 / GPIO 27 | right motor direction, motor on OUT3/OUT4 |
| GND | GND | **a common ground is required** |

- **Remove the ENA/ENB jumpers** on the L298N, or the ESP32 can't control the speed.
- Power the motors from the battery (L298N **+12V/VS**), not from the ESP32's USB. Motor current spikes will reset the board.
- **Recommended:** add a 10 kΩ resistor from ENA to GND and from ENB to GND. While the ESP32 boots, resets or crashes, its pins float. The pull-downs keep the motors off in that moment, which no software layer can cover.
- The pins avoid the ESP32's boot-strapping pins (0, 2, 5, 12, 15) and GPIO 14, which pulses at boot. Change them under *car settings* in the sketch if needed.

### Connection-loss safety

Five independent layers. Any one of them stops the car.

| # | Layer | Trigger | What happens |
|---|---|---|---|
| 1 | **Short Bluetooth link timeout** | Link dead for **2 s** (BTstack's default is ~20 s) | The link is reported lost quickly, so layer 3 fires. Set on BTstack's own thread at boot. |
| 2 | **Data watchdog** | No pad data for **0.5 s** | **Active brake** for 0.3 s, then stop. Driving resumes only after **both triggers are released**. No data for **3 s**: the car **disarms** and needs Menu. |
| 3 | **Disconnect cut** | Bluepad32 reports a disconnect | PWM is cut **immediately on the Bluetooth task**; the main loop then brakes and disarms. |
| 4 | **Motor watchdog** | The main loop stops updating the motors for **0.3 s** | An independent `esp_timer` cuts the PWM and the car disarms. |
| 5 | **Arming** | Every boot and every (re)connect | The motors stay off until **Menu** is pressed with both triggers released. **B** brakes and disarms. |

Stops use the L298N's **fast-stop brake** (EN high, IN1 = IN2) instead of letting the car roll. Speed changes are ramped over 250 ms.

All five layers were checked in a host simulation of the sketch's control loop. Pad silence, data returning while a trigger is held, a 3 s outage, a Bluetooth disconnect and a frozen loop each produced the expected brake, stop or disarm.

### Serial status line

The sketch prints the **actual PWM duty** sent to ENA/ENB (0 = off, 255 = full) and the direction of each wheel:

```
[car] left FWD pwm 173   right FWD pwm 173   (limit 50 %)
[car] FAILSAFE: no pad data - braking. Release both triggers to drive again.
[car] left BRK pwm 255   right BRK pwm 255   (limit 50 %)
[car] left --- pwm   0   right --- pwm   0   (limit 50 %)
```

`FWD` forward · `REV` reverse · `BRK` braking · `---` coasting. Type `i` for the full state: armed or failsafe, PWM, pad updates per second, time since the last data, and whether the link timeout was applied.

### First run

1. Upload with the Bluepad32 board, open the Serial Monitor, and connect the pad (`s`, then its number). The first time only, do `f` first.
2. **Lift the wheels off the ground.** Type `t`: each wheel runs forward, then backward, in turn.
   - A wheel spins the wrong way → set `INVERT_LEFT` or `INVERT_RIGHT` to `true`.
   - Left and right swapped → swap the two pin groups.
3. Press **Menu**, then squeeze **RT** gently. The Monitor shows `[car] left FWD pwm NNN   right FWD pwm NNN`.
4. On the floor, start with the 50 % limit and raise it with D-pad ↑.

### Tuning (top of the sketch)

| Setting | Default | Change it if… |
|---|---|---|
| `MIN_DUTY` | 90 / 255 | the motors hum but don't move at low throttle (raise it) or jump too hard (lower it) |
| `TURN_GAIN` | 0.7 | steering feels too sharp or too lazy |
| `STEER_DEADZONE`, `TRIGGER_DEADZONE` | 60 / 512, 30 / 1023 | the car creeps with the stick centred |
| `RAMP_MS` | 250 ms | you want snappier or smoother acceleration |
| `FAILSAFE_MS` | 500 ms | the car stops while you **hold** a trigger steady. Check `i` → *pad updates/s*: if it drops to 0 while holding, raise this value. |
| `REARM_AFTER_MS` | 3000 ms | you want a longer or shorter gap before the car fully disarms |
| `BRAKE_MS` | 300 ms | stops are too harsh (lower) or the car rolls on (raise) |
| `LINK_LOSS_TIMEOUT_MS` | 2000 ms | you see unexpected disconnects in a noisy RF area (raise it a little) |
| `MOTOR_WATCHDOG_MS` | 300 ms | rarely needs changing |

---

## How it works

- **Bluepad32 + BTstack.** The standard ESP32 Arduino core can't act as host for a Classic-Bluetooth gamepad. The `esp32_bluepad32` board package replaces the Bluetooth stack with BTstack and adds gamepad drivers, including Xbox. It handles Classic (BR/EDR) and BLE pads the same way.
- **Choosing a device over Serial.** Bluepad32 normally connects to the first gamepad it hears. The sketch replaces the platform's discovery callback (`get_arduino_platform()->on_device_discovered`). Every device heard is recorded for the list and **ignored**. Only the address you type a number for is allowed to connect.
- **Diagnostics.** The sketch wraps Bluepad32's connect, ready, data and disconnect callbacks, and adds a tap on raw HID reports. Bluepad32's own handlers still run afterwards, so normal behaviour is unchanged. This reports each connection stage, the device's VID/PID, the link type, the HID descriptor size, and counts of raw reports and decoded updates.
- **Quiet output.** Bluepad32's log functions are weak symbols, so the sketch replaces them and mutes the log by default. It turns on automatically while connecting; `v` toggles it.
- **Readable stream.** Bluetooth callbacks only copy data; all printing happens in `loop()`. Output is capped at 20 lines/s and uses a small deadband, so tiny stick jitter doesn't flood the Monitor.

---

## Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| ESP32 reboots in a loop: `Guru Meditation Error … StoreProhibited` or `task_wdt … Aborting` | The **BLE-only NimBLE sketch** was built with the **Bluepad32 board**. Two Bluetooth stacks fight over the radio. | Use `BT_Gamepad_Select_BP32` on the Bluepad32 board. The NimBLE sketch now refuses to build there. |
| The X10 never appears in the list | Running the BLE-only sketch (the X10 is Classic Bluetooth); or the pad isn't in pairing mode; or it reconnected to a PC or phone | Use the Bluepad32 sketch. Hold **Home 3 s** until the LED flashes fast. Turn off Bluetooth on other paired devices. Try `s 20`. |
| `Bluepad32.h: No such file or directory` | Plain **esp32** board selected | Select **ESP32 + Bluepad32 Arduino → ESP32 Dev Module** |
| `'…' does not name a type` when compiling | The Arduino IDE inserts function prototypes above the first function, before types defined later | Keep every `struct` above the first function in the sketch (the sketches already do) |
| `multiple definition of uni_log` | A Bluepad32 version where the log functions aren't weak | Set `MUTE_BLUEPAD32_LOGS` to `0` at the top of the sketch |
| Connects but nothing prints when moving sticks | No reports reaching the decoder | Check `[diag] raw reports` (or type `i`). `0` means the pad isn't sending. Use `r` to view the raw bytes and `v` for Bluepad32's log. |
| Pad worked before, now fails to pair | Stale pairing keys on one side | `f` on the ESP32, then put the pad back in pairing mode |
| Car sketch: wheels hum but don't turn | `MIN_DUTY` too low, or the battery is weak | Raise `MIN_DUTY`; check the battery voltage under load |
| Car sketch: ESP32 resets when the motors start | Motors powered from the ESP32's USB, or no common ground | Power the L298N from the battery; connect L298N GND to ESP32 GND |
| Car sketch: `[car] FAILSAFE` while holding a trigger steady | The pad only sends reports when something changes | Check `i` → *pad updates/s*; raise `FAILSAFE_MS` (see Tuning) |
| Car sketch: won't drive after a failsafe | By design: the triggers must be released first | Let go of RT and LT, then drive again |
| Serial port "access denied" | Another program (e.g. the IDE's Serial Monitor) has the port open | Close it, then retry |

More detail on how these were found is in [`notes/01-bt-gamepad-link.md`](notes/01-bt-gamepad-link.md).

### Using the BLE-only sketch

`firmware/BLE_Scan_NimBLE` lists **every** BLE device nearby (phones, watches, beacons, BLE gamepads) and can connect to BLE HID devices. Build it with the **plain esp32 board** (*esp32 → ESP32 Dev Module*) and install **NimBLE-Arduino** (h2zero, v2.x) from Library Manager. It **cannot** see Classic-Bluetooth devices such as the X10.

---

## Acknowledgements

- [Bluepad32](https://github.com/ricardoquesada/bluepad32) by Ricardo Quesada: gamepad host library and Arduino board package
- [BTstack](https://github.com/bluekitchen/btstack) by BlueKitchen: Bluetooth stack used by Bluepad32
- [NimBLE-Arduino](https://github.com/h2zero/NimBLE-Arduino) by h2zero: BLE stack for the BLE-only sketch
