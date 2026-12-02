# Step 1 — Bluetooth gamepad link (EasySMX X10 → ESP32 DevKit V1)

**Goal:** scan for Bluetooth devices, pick one from the Serial Monitor, connect, and read the gamepad.

**Current sketch:** `firmware/BT_Gamepad_Select_BP32`. It uses Bluepad32, supports Classic and BLE, runs at 115200 baud, and includes diagnostics.
**Earlier sketch:** `firmware/BLE_Scan_NimBLE`. It uses NimBLE and is BLE only. Keep it for BLE devices.

## Findings
- EasySMX X10 has a rear mode switch: dongle / **BT** / wired / **NS**.
  - **BT mode** pairs as **"Xbox Wireless Controller"**. Hold Home 3 s; a fast-flashing LED means pairing mode.
  - **NS mode** pairs as a Switch **"Pro Controller"**, over Classic Bluetooth.
  - X-input (blue LED) / D-input (yellow LED) toggle: hold B + S for 3 s.
- **1 Dec 2026:** the NimBLE BLE scan did **not** show the X10 in BT mode. Windows lists it as an Xbox "XINPUT input device". Windows names Classic Xbox pads "Bluetooth XINPUT compatible input device" and BLE ones "Bluetooth **LE** XINPUT …". So the X10 most likely emulates the older **Classic-Bluetooth Xbox One S** pad.
- The ESP32 Arduino core (`defconfig.esp32`) has no Classic HID host, so the Classic path needs Bluepad32.
- **2 Dec 2026:** with Bluepad32, the X10 **connects, but no input reaches the sketch.**
  - In Bluepad32 4.1.0, `uni_hid_device_process_controller()` forwards every processed report, so at least an all-zeros line should have printed.
  - Not even that appeared. So either no reports reached the parser, or the device never reached the "ready" state.
  - A diagnostics build was added to tell these apart. Waiting on its Serial output.
- **2 Dec 2026 (crash loop):** the ESP32 rebooted in a loop.
  - The serial log showed the **NimBLE** sketch running on the **Bluepad32 board package**.
  - Bluepad32 starts BTstack before `setup()`. `NimBLEDevice::init()` then panics (`StoreProhibited` on core 0) or hangs `main` until `task_wdt` aborts.
  - Fix: the NimBLE sketch now `#error`s on that board (`CONFIG_BT_CONTROLLER_ONLY` / `CONFIG_BLUEPAD32_PLATFORM_*`).
  - The local sketch folder `BT_Scan_Select_Connect` must hold the Bluepad32 sketch (`firmware/BT_Gamepad_Select_BP32`).

## Decisions
- Use **Bluepad32** (Arduino board package `esp32_bluepad32`, latest 4.1.0). It has its own BTstack stack, handles Classic + BLE, and includes an Xbox One driver.
- Serial selection works by replacing the platform callback: `get_arduino_platform()->on_device_discovered`.
  - Bluepad32 calls it for every HID device heard, over both Classic and BLE.
  - The sketch records each device and returns `UNI_ERROR_IGNORE_DEVICE`.
  - It returns `UNI_ERROR_SUCCESS` only for the address picked in the Serial Monitor.
- Diagnostics wrap these platform callbacks and then pass each call on to the original: `on_device_connected`, `on_device_disconnected`, `on_device_ready`, `on_controller_data`.
  - On "ready", the sketch also installs a `report_parser.parse_input_report` tap to capture raw HID reports.
  - Bluepad32 still runs its descriptor-based decoder afterwards, so decoding is unaffected.
- Bluepad32's own log (`uni_log`/`uni_logv`, weak symbols) is muted by default. It turns on automatically while connecting; `v` toggles it.
- Keep every struct above the first function in a sketch. The Arduino IDE inserts its auto-generated prototypes before the first function.
- Limitation: Bluepad32 only reports HID devices (gamepads, keyboards, mice). Scanning for phones, PCs and other devices will be a separate mode later.

## Next
- Read the diagnostics output: which stage it stops at, the HID descriptor size, the raw report count, and the RAW bytes.
- Fix the input path. Depending on the stage, that means one of:
  - supply the Xbox HID descriptor,
  - send a start/output report,
  - write a custom decoder from the raw bytes.
- Then: map sticks and buttons to remote actions, and move on to IR / RF / Wi-Fi modes.
