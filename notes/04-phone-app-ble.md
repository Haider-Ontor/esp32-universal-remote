# Step 2c — Drive the car from a phone app (Android APK + browser)

**Branch of step 2:** the same car (ESP32 DevKit V1, L298N, two motors, tank steering, same pins), controlled from a phone app instead of the EasySMX X10.

## Update 3 Dec 2026: the car now uses Classic Bluetooth serial
- The BLE car ("ESP32-Car") never showed up on Haider's phone, while Classic Bluetooth (`firmware/BT_Announce_ID`, the app's terminal) worked. So the car sketch was moved to **Classic Bluetooth serial (SPP)** and renamed `firmware/BT_App_Car` (it was `BLE_App_Car_NimBLE`).
- **Same control logic, safety, settings and telemetry.** Each BLE packet is now sent as a frame on the serial link: `[type][payload length][payload][XOR of the bytes before]`.
  - `A5` control: phone → car, 7 bytes.
  - `5A` telemetry: car → phone, 19 bytes.
  - `C5` settings write: phone → car, 8 bytes.
  - `C6` settings read: phone → car; the car answers with `C7` (8 bytes).
  - A bad byte or checksum is skipped and both sides resynchronise.
- **Use:** pair **ESP32-Car** once in the phone's Bluetooth settings. In the app, **Connect** lists the paired devices (the car first); BLE scanning is still an option there.
- **Differences from BLE:**
  - No RSSI: Signal shows "-".
  - Classic Bluetooth only drops a lost link after about 20 s, so the 300 ms / 2 s data watchdog is what stops the car.
  - The terminal and the car share the one Classic connection: one at a time.
  - The browser version can only use BLE.
- **Tests:** firmware simulation 59 checks over the frame link (including junk bytes and bad checksums). APK bundle 52 checks (Classic car, terminal, update). Browser 39 checks.
- The BLE description below still applies to the protocol contents and the browser version.

## Downloads and the first real ESP32 compile (3 Dec 2026)
- GitHub Actions publishes three releases, each with direct download links (also in the README's Downloads table):
  - `apk-latest`: ESP32-Car-Remote.apk.
  - `car-sim-latest`: ESP32-Car-Sim.exe.
  - `firmware-latest`: every .ino plus `ESP32-Remote-sketches.zip`.
- **Before publishing, the `firmware` job compiles the sketches** with arduino-cli and the Espressif core (esp32:esp32 **4.0.0**, ESP32 Dev Module, default settings).
  - BT_App_Car: 1,109,343 bytes = 84 % of the 1.25 MB app partition.
  - BT_Announce_ID: 82 %.
  - This is the first compile against the real toolchain; both passed. Partition scheme: the default is fine.

## Steering by turn radius (3 Dec 2026)
- **Why:** Haider found the steering far too sensitive. The old arcade mixing (left = throttle + steer × turn%) spins the car in a circle as soon as the stick moves at low throttle.
- **Now the app mixes:** the stick sets the turn radius. Full stick = the **Turn radius** slider on the main screen (0.10–1.00 m, default 0.50 m, saved on the phone); half stick = twice the radius; centred = straight.
  - Wheels: `v·(1 ± d)` with `d = (steer / R) · W / 2`, where W = **wheel spacing** (Settings > Driving, default 15 cm), then normalised.
  - No throttle → no turning. Steer right always turns the nose right, in reverse too.
- **Rotate on the spot:** hold the ⟲ / ⟳ buttons (speed: Settings > Driving, default 45 %).
- **No re-flash needed:** the app sends the two wheel speeds as TANK packets, so the car's speed limit, trim, ramp and safety still apply, but its own mixing and "steering strength" are no longer used (that setting is removed from the app).
- **Checked in the browser test:** at 0.10 m the inner wheel runs at 0.143× the outer (70 % / 10 % with the speed limit at 70 %); at 1.00 m, 0.86×; full steer with no throttle = no movement; rotate = +32 / −31 %.

## PC race simulator (3 Dec 2026)
- `tools/car_sim/car_sim.py` (pygame + pyserial) drives a virtual car from the ESP32's wheel output over USB.
  - It runs a top-down track with obstacles and a second car: computer driver (default), W A S D keys, or a second ESP32 with `--port2`.
  - Each car has a simulated 2S battery and an HC-SR04-style sonar.
- **Windows app:** GitHub Actions (job `car-sim` in `.github/workflows/android-apk.yml`) packs it with PyInstaller into `ESP32-Car-Sim.exe` (one file, no Python needed) and runs a 2 s start-up test on Windows. It publishes the file on the `car-sim-latest` release; download it to the desktop and double-click.
  - PyInstaller needs `--exclude-module pkg_resources`, otherwise the app crashes at start (a pkg_resources runtime hook).
  - The app finds the ESP32 when it's plugged in later; **C** switches car 1 between ports and the arrow keys.
  - **Update button** (or U): it reads `build: N` from the release notes, compares it with the `BUILD` stamped into the .exe at build time, downloads the new .exe, renames the running one to `.old` (Windows allows this), puts the new one in place and restarts. The next start deletes `.old`. The restart uses `PYINSTALLER_RESET_ENVIRONMENT=1` so it starts fresh.
- **Serial link** (added to `BT_App_Car`; serial command `s` / `sim 1` / `sim 0`):
  - Car → PC: `@M,<ms>,<left>,<right>,<flags>` every 20 ms (wheels −1000..1000; flags 1 armed, 2 failsafe, 4 braking, 8 phone connected, 16 centre sticks).
  - PC → car: `@B,<mV>` and `@D,<cm>` replace the battery reading and sensor slot 1 while they keep arriving (2 s timeout), so the phone app shows the simulated values.
  - The simulator opens the port without resetting the ESP32 (DTR/RTS off).
  - It falls back to parsing `[car] left FWD pwm …` lines for other sketches.
- **Checked:**
  - Firmware simulation: 64 checks, including the stream and the injected battery (7.4 V → 23 %) and sonar (42 cm) reaching the app's telemetry.
  - Headless race: track bends ≥ 69 cm radius; two computer cars lap the 34 m track in about 31–34 s and slow as their batteries sag.
  - A stand-in ESP32 on a virtual serial port drove car 1 (shown as ARMED, 50 updates/s) and received battery and sonar lines 10 times a second.

**Files**
- `firmware/BT_App_Car/BT_App_Car.ino`: the car side.
  - Board: **Tools > Board > esp32 > ESP32 Dev Module** (Espressif package), *not* the Bluepad32 board.
  - No extra library: BluetoothSerial comes with the ESP32 core.
- `app/index.html`: the phone app. It's one file with no build step.

**Status (2 Dec 2026):** checked on a PC, **not yet on the car or the phone**.
- The firmware compiled cleanly (`-Wall -Wextra`) against stand-in Arduino-ESP32 and NimBLE 2.x headers. A simulation of its control logic passed 67 checks on both the core 3.x and core 2.x PWM paths. The real ESP32 toolchain could not be downloaded in that environment, so the first Arduino IDE compile is still to do.
- The app passed 39 checks in headless Chrome at phone size. It was tested against its demo car, and against a fake Web Bluetooth device that copies Android's one-operation-at-a-time rule.
- The app's decoder read the firmware's real telemetry bytes correctly (17 checks).

## Why a Web Bluetooth app
- Haider's phone is Android. Chrome on Android supports Web Bluetooth, so the app is a web page: no APK, no Play Store, no Android Studio.
- **Add to Home screen** gives it an icon and runs it full screen like an app.
- On iPhone it works in the **Bluefy** browser. Safari has no Web Bluetooth.
- **HTTPS is required.** Chrome blocks Bluetooth on `http://` and `file://` pages. Host the app on **GitHub Pages**, which serves it as `https://<user>.github.io/<repo>/app/`. Once loaded, it needs no internet.
- OpenUI (generative UI) was considered on 2 Dec 2026 and rejected for the controller. It needs an LLM call at runtime, which means latency, internet, an API key, and a layout that isn't fixed. It could work later as an optional "ask the car" panel.

## Android app (APK)
- `android-app/` wraps the same `app/index.html` with **Capacitor 8**. Bluetooth goes through Android's native BLE (`@capacitor-community/bluetooth-le`), because Android's WebView has no Web Bluetooth. It also asks for the high-priority (low-latency) connection.
- The app runs full screen in landscape and keeps the screen on. Android 12+ asks only for "Nearby devices"; Android 7-11 also ask for location, which BLE scanning needs there. Min Android 7.
- **GitHub Actions** (`.github/workflows/android-apk.yml`) builds the APK and puts **ESP32-Car-Remote.apk** on the `apk-latest` release. Each build has a higher version and the same (debug) signing key, so it installs over the old one.
- Tested on a PC: the APK's web bundle passed in headless Chrome with a stand-in for the BLE plugin (connect, arm, drive, settings writes with no overlapping BLE operations, auto-reconnect). `MainActivity.java` type-checked against stubs. The Android build itself runs only on GitHub, because Google's Android servers were blocked in the build workspace.

## Using it
1. Flash the sketch. The car advertises as **ESP32-Car** and the LED blinks slowly.
2. Open the app, tap **Connect**, and pick ESP32-Car. The app keeps the screen on, and ⛶ switches to full-screen landscape.
3. Centre the sticks, then **hold ARM for 0.5 s**. Tap the button again to disarm. **STOP** brakes and disarms at once.
4. Drive.
   - **Two sticks** (default): left = throttle, right = steer.
   - **One stick:** up/down drives, left/right steers.
   - **Tank:** one stick per side.
   - All modes are proportional (analog), −1000…1000 per axis.
5. **Speed** − / + changes the limit in 10 % steps. **Trim** ◀ / ▶ changes it in 1 % steps; hold to repeat, tap the value to reset it to 0.
6. **DEMO** drives a simulated car with the same rules, so the UI can be tried without hardware.

### Trim (balance)
- If the car **drifts left** on a straight line, press trim **right (+)**. That slows the right wheel.
- If it drifts right, press trim left (−). That slows the left wheel.
- Trim scales one wheel's output down (−30…+30 %). It never moves a stopped car and works the same in reverse.
- It takes effect at once while driving and is saved on the car.

### What the app shows (one screen)
- **Connection** pill (Connecting, Reconnecting, device name).
- **Signal:** RSSI as the car hears the phone.
- **Latency:** phone → car → phone round trip. The car echoes the sequence number of the last control packet it received.
- **Link:** packets/s the car received, out of the 50 the phone sends.
- **Battery:** voltage and %, coloured, with a low-battery warning.
- **Car state:** OFFLINE / DISARMED / ARMED / FAILSAFE / CENTRE STICKS / NO DATA, with the reason for the last stop.
- **L / R wheel output** bars (BRK while braking).
- **Three sensor tiles.** Names, units and scale are set in the app settings.

### Settings (⚙)
- **Car (saved in the ESP32's flash, written 1.5 s after the last change):** speed limit, trim, steering strength, motor start PWM (`MIN_DUTY`), acceleration ramp, failsafe time, invert left/right motor, reset to defaults.
  - Flipping an invert box while armed disarms the car.
- **This phone (browser storage):** control mode, stick deadzone, expo, floating sticks (the stick centres where the thumb lands), vibration, keep screen on, low-battery %, and sensor names/units/scale/decimals.
- **Connection info:** latency, packets sent / received / skipped, errors, telemetry rate, last stop reason, Disconnect.

## Bluetooth protocol (little-endian)
Service `7e1a0001-3c5d-4b8e-9f21-6a4c2d8e1b70`. The characteristics are `…0002` CONTROL, `…0003` TELEMETRY and `…0004` CONFIG.

| Characteristic | Direction / type | Bytes | Content |
|---|---|---|---|
| CONTROL | phone → car, write without response, 50 Hz | 8 | `A5`, seq, flags (bit0 ARM, bit1 STOP, bit2 TANK), int16 A, int16 B, aux (spare). A = throttle / left wheel, B = steer / right wheel, −1000…1000 |
| TELEMETRY | car → phone, notify, 10 Hz | 20 | `5A`, status bits, echoed seq, stop reason, battery mV, battery %, L %, R % (−128 = brake), RSSI, packets/s, speed limit, trim, sensors 1–3 (int16, 32767 = none), settings revision |
| CONFIG | read / write, saved in flash | 8 | `01`, speed %, trim % (int8), turn %, min duty, ramp/10 ms, flags (invert L/R), failsafe/10 ms. Writing the single byte `FE` resets to defaults |

- Every packet carries the full stick state, so a lost packet doesn't matter.
- All payloads are ≤ 20 bytes, so no MTU change is needed.
- The car asks for a 7.5–15 ms connection interval and a 1 s supervision timeout.
- Android allows one GATT operation at a time. The app queues settings reads/writes between control packets and skips a control packet if the link is busy (the next one comes 20 ms later).

## Safety (same layers as step 2, adapted)
1. **BLE supervision timeout of 1 s**, requested when the phone connects.
2. **Data watchdog.** The app sends 50 packets/s even with the sticks still.
   - None for the failsafe time (300 ms default, set in the app): brake for 0.3 s, then hold at 0. Driving resumes only after the sticks are centred.
   - None for 2 s: disarm.
3. **Phone disconnects:** the motors are cut at once on the BLE task, then the car brakes and disarms.
4. **Motor watchdog:** an `esp_timer` cuts the motors if `loop()` stalls for 0.3 s.
5. **Arming rules.**
   - The car is disarmed at boot and on every connect.
   - Arming needs a *fresh* ARM press (a rising edge) with both sticks centred, so an ARM left on after a safety stop can't re-arm the car.
   - The app's ARM follows the car: if the car disarms itself, the app drops ARM and shows the reason.
6. **Leaving the app** (screen off, switching apps) drops ARM and sends STOP, and the data watchdog covers the rest.
7. **App auto-reconnect:** up to 10 tries after a dropped link. It always comes back disarmed.

## Wiring additions (optional)
- **Battery %:** battery+ → 100 kΩ → **GPIO 34** → 33 kΩ → GND, for a 2S Li-ion pack (max 8.4 V → 2.08 V at the pin).
  - For 3S, use 100 k / 22 k and set `BATT_R_BOTTOM 22000` and `BATT_CELLS 3`.
  - Correct small errors with `BATT_CALIBRATION`.
  - With no divider the app shows "not wired" (or set `PIN_BATTERY -1`).
- **Sensors** (`readSensors()`):
  - Slot 1: HC-SR04 distance in cm (TRIG e.g. 18, ECHO e.g. 19 through a 1 k / 2 k divider). It's read with an interrupt, so `loop()` never waits.
  - Slots 2–3: analog mV on ADC1 pins (35, 36, 39).
  - All slots are off (−1) by default. Any other sensor can be put in `readSensors()`.

## Known limits
- **Re-flashing** is needed to switch between the gamepad car (Bluepad32 board) and the app car (esp32 board).
- **No pairing PIN.** While the car is idle and advertising, anyone nearby with the app could connect. Only one phone at a time, because advertising stops on connect. A BLE passkey can be added later.
- **Battery %** dips while the motors pull current (voltage sag). It is smoothed over about 1 s.
- **Web Bluetooth can't ask for a connection priority.** The car's 7.5–15 ms request is what sets latency, and Android usually grants it.

## To verify on the car and phone
1. Compile in the Arduino IDE (esp32 board, NimBLE-Arduino 2.x). Run `i` in the Serial Monitor.
2. Host `app/` on GitHub Pages, open it in Chrome on the phone, and connect. With the car on the bench, `i` should show an interval of 7.5–15 ms.
3. With the wheels off the ground: run `t` (motor test), then use *Invert left/right* in the app until both wheels run forward.
4. Arm and check that throttle and steer are proportional and go the right way (stick right → turns right, in reverse too). Check that STOP brakes.
5. Failsafe:
   - Lock the phone screen while driving: the car brakes within about 0.3 s and disarms within 2 s.
   - Switch the car off and on: the app reconnects and comes back disarmed.
6. Look at the Link figure: it should be about 50/50 Hz. Look at the latency.
7. Drive straight and set the trim. Tune *Motor start PWM* and *Steering strength*.
8. Wire the battery divider and compare the app's voltage with a multimeter. Set `BATT_CALIBRATION`.
