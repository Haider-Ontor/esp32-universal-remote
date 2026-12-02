# Step 1 — Bluetooth gamepad link (EasySMX X10 → ESP32 DevKit V1)

**Status: ✅ working (2 Dec 2026).** The X10 in BT mode is listed, selected over Serial, connected, and its sticks and buttons stream to the Serial Monitor with `BT_Gamepad_Select_BP32` on the Bluepad32 board.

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
- **2 Dec 2026 (mix-up):** the BLE-only sketch was then built on the plain esp32 board.
  - It ran, but could never list the X10.
  - The wrong-board `#error` and the banner were reworded to point to the Bluepad32 sketch.
  - The local folder now mirrors `firmware/` (one correctly named folder per sketch) to stop the files being swapped.
- **2 Dec 2026 (result):** with the right sketch on the right board, **the X10 connects and input streams correctly**.
  - The earlier "connected but no input" run was not reproduced.
  - The build was verified with arduino-cli: `esp32-bluepad32:esp32:esp32`, 4.1.0, 720 KB flash (54%).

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
- Confirm reconnection: after pairing, pressing Home in BT mode should reconnect the pad without a new scan.
- Record the X10's VID/PID, link type and HID descriptor size from the `[diag] 2/4` line in these notes.
- Step 2: map sticks and buttons to remote actions, and add a mode menu.
- Then: IR, RF and Wi-Fi modes.
