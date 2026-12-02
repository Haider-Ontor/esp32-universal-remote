# ESP32 Universal Remote

One handheld "master remote" built on an ESP32 with physical joysticks. You pick a mode and it acts as a remote for custom projects, TVs or air conditioners, over **Bluetooth, Wi-Fi, RF or IR**. It can also **scan and read** signals on each of those.

## Status

| Step | What | State |
|---|---|---|
| 1 | Bluetooth gamepad link: scan, pick a device over Serial, connect (EasySMX X10) | In progress: connects, input not arriving yet ([diagnostics build](firmware/BT_Gamepad_Select_BP32)) |
| 2 | Map sticks and buttons to remote actions | Planned |
| 3 | IR send/learn (TV / AC) | Planned |
| 4 | RF (433 MHz) send/scan | Planned |
| 5 | Wi-Fi control and scanning | Planned |

## Firmware

| Sketch | Stack | Use |
|---|---|---|
| [`firmware/BT_Gamepad_Select_BP32`](firmware/BT_Gamepad_Select_BP32) | Bluepad32 (BTstack) | **Use this one for the X10.** Lists Classic and BLE gamepads, keyboards and mice. You pick one in the Serial Monitor; it connects and prints sticks and buttons. Includes `[diag]` connection diagnostics. |
| [`firmware/BLE_Scan_NimBLE`](firmware/BLE_Scan_NimBLE) | NimBLE-Arduino 2.x | BLE only. Lists every BLE device, connects to the chosen one, prints its HID reports. **Can't see the EasySMX X10** or other Classic-Bluetooth pads. Not needed for step 1. |

### Build: Bluepad32 sketch (Arduino IDE)

1. **File → Preferences → Additional boards manager URLs**: add both
   - `https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json`
   - `https://raw.githubusercontent.com/ricardoquesada/esp32-arduino-lib-builder/master/bluepad32_files/package_esp32_bluepad32_index.json`
2. **Boards Manager**: install `esp32` and `esp32_bluepad32`.
3. **Board**: *ESP32 + Bluepad32 Arduino → ESP32 Dev Module*.
4. Upload, then open the Serial Monitor at **115200** baud.

Build verified on 2 Dec 2026 with arduino-cli and esp32-bluepad32 4.1.0 (FQBN `esp32-bluepad32:esp32:esp32`): 720 KB flash (54%), 89 KB RAM.

Serial commands: `s` scan · `1`,`2`… connect · `l` list · `x` cancel · `d` disconnect · `i` status · `f` forget pairings · `r` raw reports · `v` Bluepad32 log · `h` help

### Build: NimBLE sketch

Use the normal **esp32** board (*ESP32 Dev Module*). Install **NimBLE-Arduino** (h2zero, v2.x) from Library Manager. Serial Monitor at 115200.

> **Don't build it with the Bluepad32 board selected.** That board starts its own Bluetooth stack before `setup()`, so NimBLE crashes (`StoreProhibited`) or hangs (`task_wdt`) and the ESP32 reboots in a loop. The sketch now stops the build with an error if the wrong board is selected.

## Hardware

- ESP32 DevKit V1 (ESP32-WROOM-32)
- Test pad: EasySMX X10. Set the rear switch to **BT**, then hold Home for 3 s until the LED flashes fast to enter pairing mode.

## Notes

Findings and decisions are logged in [`notes/`](notes).
