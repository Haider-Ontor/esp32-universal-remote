/*
  BT_Car_Drive_BP32.ino  -  ESP32 Universal Remote, step 2: drive a car
  ---------------------------------------------------------------------
  Drives a two-motor (tank / differential) car through an L298N from a
  Bluetooth gamepad (tested pad: EasySMX X10 in BT mode). Built on the
  step-1 sketch: pick the pad from the Serial Monitor once; after that it
  reconnects by itself when you press Home on the pad.

  Controls (defaults - change them with the PC app tools/controller_mapper)
    RT (right trigger)   forward - the harder you press, the faster
    LT (left trigger)    reverse - the harder you press, the faster
    Left stick, X axis   steer left / right (when stopped: turns on the spot)
    Menu                 ARM the motors (forward/reverse released)
    B                    STOP and disarm
    D-pad up / down      speed limit +10 % / -10 %   (starts at 50 %)
  The mapping (which stick/trigger/button does what), deadzones and the
  calibration of both hall-effect sticks and both pressure triggers are
  stored in flash (NVS) and survive power cycles.

  Connection-loss safety (layers - any one of them stops the car)
    1. Bluetooth link-loss timeout cut from ~20 s (default) to 2 s, so a
       dead link is reported quickly.                  LINK_LOSS_TIMEOUT_MS
    2. Data watchdog: no pad data for 0.5 s -> active brake, then stop.
       Driving resumes only after both triggers are released; a gap
       longer than 3 s disarms the car (Menu needed).  FAILSAFE_MS, REARM_AFTER_MS
    3. Disconnect -> motors cut at once from the Bluetooth task, then
       brake + disarm.
    4. Motor watchdog: an independent timer cuts the motors if the main
       loop stops updating them for 0.3 s.             MOTOR_WATCHDOG_MS
    5. Motors stay off until Menu is pressed after every (re)connect.
    Also: speed changes are ramped (RAMP_MS); first test with the wheels
    OFF the ground (t command).

  Wiring  L298N -> ESP32 DevKit V1          (change pins under "car settings")
    ENA -> GPIO 32   IN1 -> GPIO 33   IN2 -> GPIO 25    left motor  on OUT1/OUT2
    ENB -> GPIO 13   IN3 -> GPIO 26   IN4 -> GPIO 27    right motor on OUT3/OUT4
    L298N GND -> ESP32 GND  (a common ground is required)
    Remove the ENA / ENB jumpers on the L298N so the ESP32 can PWM them.
    Feed the motors from the battery (L298N +12V / VS). Don't power motors
    from the ESP32's USB 5 V: the current spikes reset the board.
    Recommended: 10 kOhm from ENA to GND and from ENB to GND, so the motors
    stay off while the ESP32 boots, resets or crashes (its pins float then).

  Serial status line: motor direction and the real PWM duty sent to ENA/ENB
    [car] left FWD pwm 182   right REV pwm  97   (limit 50 %)
    (0 = off, 255 = full; FWD / REV / --- coast / BRK brake)

  Board : "ESP32 + Bluepad32 Arduino" > "ESP32 Dev Module" (same as step 1)
  Serial: 115200 baud, any line ending

  Serial commands
    s / 1,2.. / l / x / d / f   scan, connect, list, cancel, disconnect, forget pairings
    a         arm (same as Menu)              k      stop + disarm (same as B)
    m 60      speed limit 60 %                t      motor test, wheel by wheel
    p         show/hide gamepad values        i      status
    r / v     raw HID reports / Bluepad32 log h      help
    @...      machine commands used by the PC mapper app (see handleHostCommand)
*/

#include <Bluepad32.h>
#include <stdarg.h>
#include <string.h>
#include <ctype.h>
#include <math.h>
#include <esp_arduino_version.h>
#include <esp_timer.h>
#include <strings.h>
#include <Preferences.h>

// ------------------------------------------------------------------ settings
static const uint32_t DEFAULT_SCAN_SECONDS = 12;  // Classic inquiry is slow: give it 10 s or more
static const uint32_t PRINT_INTERVAL_MS    = 50;  // at most 20 prints/s
static const uint32_t REMINDER_MS          = 15000;
static const int      AXIS_DEADBAND        = 8;   // sticks are -512..511
static const int      TRIGGER_DEADBAND     = 8;   // triggers are 0..1023

// --------------------------------------------------------------- car settings
// L298N pins. Left motor = ENA / IN1 / IN2, right motor = ENB / IN3 / IN4.
static const uint8_t  PIN_ENA = 32, PIN_IN1 = 33, PIN_IN2 = 25;
static const uint8_t  PIN_ENB = 13, PIN_IN3 = 26, PIN_IN4 = 27;
static const uint8_t  PIN_LED = 2;              // on-board LED: on = armed
static const bool     INVERT_LEFT  = false;     // set true if that wheel runs backwards
static const bool     INVERT_RIGHT = false;

static const uint32_t PWM_FREQ_HZ = 1000;       // the L298N works best at low PWM frequencies
static const uint8_t  PWM_BITS    = 8;          // duty 0..255
static const uint32_t PWM_MAX     = (1u << PWM_BITS) - 1;
static const uint32_t MIN_DUTY    = 90;         // below this the motors only hum; raise if they stall

static const uint8_t  DEFAULT_DZ_STICK_PCT  = 12;    // stick deadzone, % of travel (app can change)
static const uint8_t  DEFAULT_DZ_TRIG_PCT   = 3;     // trigger deadzone, % of travel (app can change)
static const float    TURN_GAIN             = 0.7f;  // how hard full stick turns (1.0 = max)
static const int      DEFAULT_MAX_SPEED_PCT = 50;    // speed limit at start (D-pad changes it)
static const uint32_t RAMP_MS               = 250;   // time to go from stop to full speed
static const uint32_t FAILSAFE_MS           = 500;   // no pad data this long -> brake + stop (0 = off)
static const uint32_t REARM_AFTER_MS        = 3000;  // no pad data this long -> disarm (Menu needed)
static const uint32_t BRAKE_MS              = 300;   // active brake time after any safety stop
static const uint32_t LINK_LOSS_TIMEOUT_MS  = 2000;  // Bluetooth supervision timeout (BTstack default 20 s)
static const uint32_t MOTOR_WATCHDOG_MS     = 300;   // cut motors if the main loop stalls this long

struct CarMotor {
  uint8_t  en, in1, in2;
  uint8_t  channel;  // LEDC channel (used by Arduino core 2.x)
  bool     invert;
  float    current;  // output after ramping, -1..1
  uint32_t duty;     // PWM duty actually written to EN (0..PWM_MAX)
  int8_t   dir;      // +1 FWD, -1 REV, 0 coast, 2 brake (as seen at the wheel)
};

// ------------------------------------------- input mapping (set by the PC app)
enum : uint8_t { MAP_AX_NONE = 0, MAP_AX_LX, MAP_AX_LY, MAP_AX_RX, MAP_AX_RY, MAP_AX_LT, MAP_AX_RT, MAP_AX_COUNT };
enum : uint8_t {
  MAP_BTN_NONE = 0, MAP_BTN_A, MAP_BTN_B, MAP_BTN_X, MAP_BTN_Y, MAP_BTN_LB, MAP_BTN_RB, MAP_BTN_L2, MAP_BTN_R2,
  MAP_BTN_L3, MAP_BTN_R3, MAP_BTN_HOME, MAP_BTN_VIEW, MAP_BTN_MENU, MAP_BTN_SHARE,
  MAP_BTN_DUP, MAP_BTN_DDOWN, MAP_BTN_DLEFT, MAP_BTN_DRIGHT, MAP_BTN_COUNT
};
static const char* const AXIS_NAMES[MAP_AX_COUNT] = {"NONE", "LX", "LY", "RX", "RY", "LT", "RT"};
static const char* const BUTTON_NAMES[MAP_BTN_COUNT] = {
    "NONE", "A", "B", "X", "Y", "LB", "RB", "L2", "R2", "L3", "R3",
    "HOME", "VIEW", "MENU", "SHARE", "DUP", "DDOWN", "DLEFT", "DRIGHT"};

struct AxisCal {
  int16_t min, center, max;  // raw Bluepad32 values (sticks: centre between; triggers: centre unused)
};
struct CarMap {
  uint16_t magic;                                     // MAP_MAGIC when valid
  uint8_t  steer, fwd, rev;                           // MAP_AX_*
  uint8_t  steerInv, fwdInv, revInv;                  // 1 = flip that stick axis
  uint8_t  armBtn, stopBtn, speedUpBtn, speedDownBtn; // MAP_BTN_*
  uint8_t  dzStickPct, dzTrigPct;                     // deadzones, % of travel
  AxisCal  cal[MAP_AX_COUNT];                         // indexed by MAP_AX_* (0 unused)
};
static const uint16_t MAP_MAGIC             = 0xCA02;
static const int      HOST_PROTOCOL_VERSION = 1;

// --------------------------------------------------------- discovered devices
struct SeenDevice {
  uint8_t  addr[6];
  char     name[32];
  uint16_t cod;        // Bluetooth Class of Device (low 16 bits)
  int8_t   rssi;       // dBm, 0 = unknown
  bool     announced;  // already printed as "found" during this scan
};
static const int    MAX_SEEN = 20;
static SeenDevice   g_seen[MAX_SEEN];  // written by the Bluetooth task
static int          g_seenCount = 0;
static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;

static SeenDevice   g_list[MAX_SEEN];  // numbered list as last printed
static int          g_listCount = 0;

// ------------------------------------------------------------- state
static uint8_t       g_target[6];
static char          g_targetName[32] = "";
static volatile bool g_haveTarget = false;
static uint32_t      g_lastReminderMs = 0;

static bool          g_scanActive = false;
static uint32_t      g_scanEndMs  = 0;

static ControllerPtr g_ctl = nullptr;

struct PadState {
  int      lx, ly, rx, ry, lt, rt;
  uint8_t  dpad;
  uint16_t buttons, misc;
};
static PadState g_pending, g_last;
static bool     g_pendingFresh = false;
static bool     g_lastValid    = false;
static uint32_t g_lastPrintMs  = 0;
static bool     g_padPrint     = false;  // p toggles the gamepad value lines

// ---------------------------------------------------------------- car state
static CarMotor g_left  = {PIN_ENA, PIN_IN1, PIN_IN2, 0, INVERT_LEFT, 0.0f, 0, 0};
static CarMotor g_right = {PIN_ENB, PIN_IN3, PIN_IN4, 1, INVERT_RIGHT, 0.0f, 0, 0};
static PadState g_pad;                    // latest controller state
static bool     g_padValid       = false;
static bool     g_armed          = false;
static bool     g_failsafe       = false;
static int      g_maxSpeedPct    = DEFAULT_MAX_SPEED_PCT;
static float    g_targetL        = 0.0f, g_targetR = 0.0f;
static uint32_t g_lastDataMs     = 0;
static uint32_t g_lastStepMs     = 0;
static uint32_t g_lastCarPrintMs = 0;
static uint32_t g_printedDutyL   = 0, g_printedDutyR = 0;
static int8_t   g_printedDirL    = 0, g_printedDirR = 0;
static bool     g_needNeutral    = false;  // after a failsafe: wait for triggers released
static uint32_t g_brakeUntilMs   = 0;

// safety flags shared with the Bluetooth task and the watchdog timer
static volatile bool     g_cutRequest    = false;  // BT task saw a disconnect
static volatile bool     g_motorsActive  = false;  // any EN pin has duty > 0
static volatile uint32_t g_motorKickMs   = 0;      // last time loop() updated the motors
static volatile bool     g_wdTripped     = false;  // watchdog cut the motors
static volatile bool     g_lstoApplied   = false;  // link-loss timeout set in BTstack
static bool              g_lstoAnnounced = false;
static btstack_context_callback_registration_t g_lstoReg;

// mapping + PC app link
static CarMap      g_map;
static Preferences g_prefs;
static bool        g_mapDirty   = false;  // changed since the last save to flash
static bool        g_hostStream = false;  // app asked for @PAD / @CAR lines
static bool        g_hostRaw    = false;  // app asked for @RAW lines
static uint32_t    g_hostPadMs  = 0;
static uint32_t    g_hostCarMs  = 0;
static uint32_t g_rateSampleMs   = 0;
static uint32_t g_rateSampleCount = 0;
static uint32_t g_dataRate       = 0;     // controller updates per second

// ------------------------------------------- diagnostics (filled on the BT task)
struct ReadyInfo {
  char     name[32];
  uint16_t vid, pid;
  int      type;      // Bluepad32 controller-type number
  uint16_t descLen;   // HID report descriptor size, 0 = none received
  int      protocol;  // 1 = Classic (BR/EDR), 2 = BLE
  int      result;    // 0 = accepted by the Arduino layer
};
static ReadyInfo         g_readyInfo;
static volatile bool     g_linkUp     = false;
static volatile bool     g_evLinkUp   = false;
static volatile bool     g_evLinkDown = false;
static volatile bool     g_evReady    = false;
static volatile uint32_t g_rawCount   = 0;  // raw HID reports received from the pad
static volatile uint32_t g_dataCount  = 0;  // decoded updates handed to the sketch
static volatile int      g_dataClass  = 0;  // 1 gamepad, 2 mouse, 3 keyboard
static uint8_t           g_raw[64];
static volatile uint8_t  g_rawLen     = 0;
static volatile bool     g_rawFresh   = false;
static bool              g_rawMode    = false; // print raw reports (r toggles)
static uint8_t           g_rawLast[64];
static uint8_t           g_rawLastLen = 0;
static uint32_t          g_rawLastPrintMs = 0;
static uint32_t          g_linkUpMs       = 0;
static uint32_t          g_lastDiagMs     = 0;
static uint32_t          g_verboseOffAtMs = 0;

// Bluepad32's own callbacks, saved so our wrappers can pass every call on
static void (*g_origOnConnected)(uni_hid_device_t* d)                   = nullptr;
static void (*g_origOnDisconnected)(uni_hid_device_t* d)                = nullptr;
static uni_error_t (*g_origOnReady)(uni_hid_device_t* d)                = nullptr;
static void (*g_origOnData)(uni_hid_device_t* d, uni_controller_t* ctl) = nullptr;
static report_parse_input_report_fn_t g_origParseRaw                   = nullptr;

// NOTE: keep every type (struct) above the first function in this file.
// The Arduino IDE auto-inserts function prototypes just before the first
// function it finds; any type defined below that point breaks the build.

// Functions used before their definition further down.
static void printMapHuman();
static void hostPrintConn();

// ------------------------------------------------- Bluepad32 log (muted by default)
// Bluepad32 prints its internal log through uni_log()/uni_logv(), which it
// declares "weak" so a sketch can replace them. We keep the Serial Monitor
// clean and let the v command switch the log on for debugging.
// If linking ever fails with "multiple definition of uni_log", set this to 0.
#define MUTE_BLUEPAD32_LOGS 1
static volatile bool g_verbose = false;
#if MUTE_BLUEPAD32_LOGS
extern "C" void uni_logv(const char* fmt, va_list args) {
  if (g_verbose) vprintf(fmt, args);
}
extern "C" void uni_log(const char* fmt, ...) {
  if (!g_verbose) return;
  va_list args;
  va_start(args, fmt);
  vprintf(fmt, args);
  va_end(args);
}
#endif

// ------------------------------------------------------------------- helpers
static void addrToStr(const uint8_t* a, char* out) {  // out: 18 bytes
  snprintf(out, 18, "%02X:%02X:%02X:%02X:%02X:%02X", a[0], a[1], a[2], a[3], a[4], a[5]);
}

static const char* codKind(uint16_t cod) {
  if ((cod & 0x1F00) != 0x0500) return "HID";  // not a "peripheral" major class
  const uint8_t minor = cod & 0xFC;
  if ((minor & 0x3C) == 0x08) return "gamepad";
  if ((minor & 0x3C) == 0x04) return "joystick";
  switch (minor & 0xC0) {
    case 0x40: return "keyboard";
    case 0x80: return "mouse";
    case 0xC0: return "kbd+mouse";
  }
  return "HID";
}

// ------------------------------------------------ the selection hook
// Bluepad32 calls this (on its Bluetooth task) for every gamepad, keyboard or
// mouse it hears, over Classic and BLE. Returning IGNORE means "don't
// connect"; we only say SUCCESS for the device picked in the Serial Monitor.
static uni_error_t onDeviceDiscovered(bd_addr_t addr, const char* name, uint16_t cod, uint8_t rssi) {
  bool connectNow = false;
  portENTER_CRITICAL(&g_mux);
  int i = 0;
  while (i < g_seenCount && memcmp(g_seen[i].addr, addr, 6) != 0) i++;
  if (i == g_seenCount && g_seenCount < MAX_SEEN) {
    memset(&g_seen[i], 0, sizeof(SeenDevice));
    memcpy(g_seen[i].addr, addr, 6);
    g_seenCount++;
  }
  if (i < g_seenCount) {
    if (name && name[0]) {
      strncpy(g_seen[i].name, name, sizeof(g_seen[i].name) - 1);
      g_seen[i].name[sizeof(g_seen[i].name) - 1] = '\0';
    }
    g_seen[i].cod  = cod;
    g_seen[i].rssi = (rssi == 255) ? 0 : (int8_t)rssi;  // BTstack gives dBm as an unsigned byte
  }
  if (g_haveTarget && memcmp(addr, g_target, 6) == 0) connectNow = true;
  portEXIT_CRITICAL(&g_mux);
  return connectNow ? UNI_ERROR_SUCCESS : UNI_ERROR_IGNORE_DEVICE;
}

// ------------------------------------------------ diagnostic wrappers (BT task)
// Each wrapper records what happened, then calls Bluepad32's original handler,
// so normal behaviour is unchanged. All printing happens later, in loop().
static void diagRawReport(struct uni_hid_device_s* d, const uint8_t* report, uint16_t len) {
  const uint16_t n = len > sizeof(g_raw) ? sizeof(g_raw) : len;
  portENTER_CRITICAL(&g_mux);
  memcpy(g_raw, report, n);
  g_rawLen   = (uint8_t)n;
  g_rawFresh = true;
  portEXIT_CRITICAL(&g_mux);
  g_rawCount = g_rawCount + 1;
  if (g_origParseRaw) g_origParseRaw(d, report, len);
}

static void diagOnConnected(uni_hid_device_t* d) {
  g_rawCount = 0;
  g_dataCount = 0;
  g_dataClass = 0;
  g_linkUp = true;
  g_evLinkUp = true;
  if (g_origOnConnected) g_origOnConnected(d);
}

static void cutMotorsRaw();  // defined with the motor code below

static void diagOnDisconnected(uni_hid_device_t* d) {
  cutMotorsRaw();       // safety layer 3: stop the wheels right now, on the BT task
  g_cutRequest = true;  // loop() then brakes and disarms
  g_linkUp = false;
  g_evLinkDown = true;
  if (g_origOnDisconnected) g_origOnDisconnected(d);
}

static uni_error_t diagOnReady(uni_hid_device_t* d) {
  const uni_error_t r = g_origOnReady ? g_origOnReady(d) : UNI_ERROR_SUCCESS;
  portENTER_CRITICAL(&g_mux);
  strncpy(g_readyInfo.name, d->name, sizeof(g_readyInfo.name) - 1);
  g_readyInfo.name[sizeof(g_readyInfo.name) - 1] = '\0';
  g_readyInfo.vid      = d->vendor_id;
  g_readyInfo.pid      = d->product_id;
  g_readyInfo.type     = (int)d->controller_type;
  g_readyInfo.descLen  = d->hid_descriptor_len;
  g_readyInfo.protocol = (int)d->conn.protocol;
  g_readyInfo.result   = (int)r;
  portEXIT_CRITICAL(&g_mux);
  // Tap the raw-report path. Bluepad32 calls parse_input_report (if set) and
  // then its descriptor-based decoder, so adding ours does not stop decoding.
  if (r == UNI_ERROR_SUCCESS && d->report_parser.parse_input_report != diagRawReport) {
    g_origParseRaw = d->report_parser.parse_input_report;
    d->report_parser.parse_input_report = diagRawReport;
  }
  g_evReady = true;
  return r;
}

static void diagOnData(uni_hid_device_t* d, uni_controller_t* ctl) {
  g_dataCount = g_dataCount + 1;
  g_dataClass = (int)ctl->klass;
  if (g_origOnData) g_origOnData(d, ctl);
}

static void installHooks() {
  struct uni_platform* plat = get_arduino_platform();
  plat->on_device_discovered = onDeviceDiscovered;  // serial selection
  g_origOnConnected    = plat->on_device_connected;
  g_origOnDisconnected = plat->on_device_disconnected;
  g_origOnReady        = plat->on_device_ready;
  g_origOnData         = plat->on_controller_data;
  plat->on_device_connected    = diagOnConnected;
  plat->on_device_disconnected = diagOnDisconnected;
  plat->on_device_ready        = diagOnReady;
  plat->on_controller_data     = diagOnData;
}

static const char* className(int k) {
  switch (k) {
    case 1:  return "gamepad";
    case 2:  return "mouse";
    case 3:  return "keyboard";
    case 4:  return "balance board";
    default: return "none yet";
  }
}

static void printDiagnostics() {  // called from loop()
  const uint32_t now = millis();

  if (g_evLinkUp) {
    g_evLinkUp = false;
    g_linkUpMs = now;
    g_lastDiagMs = now;
    Serial.println("\n[diag] 1/4 Bluetooth link up. Waiting for Bluepad32 to finish setting up the pad ...");
  }
  if (g_evReady) {
    g_evReady = false;
    ReadyInfo info;
    portENTER_CRITICAL(&g_mux);
    info = g_readyInfo;
    portEXIT_CRITICAL(&g_mux);
    Serial.printf("[diag] 2/4 Ready after %u ms: \"%s\", link %s\n",
                  (unsigned)(now - g_linkUpMs), info.name,
                  info.protocol == 2 ? "BLE" : info.protocol == 1 ? "Classic" : "?");
    Serial.printf("[diag]     HID descriptor: %u bytes%s, Arduino layer: %s\n", info.descLen,
                  info.descLen == 0 ? " (NONE - decoder has nothing to work with)" : "",
                  info.result == 0 ? "accepted" : "REJECTED");
    g_verboseOffAtMs = now + 8000;
  }
  if (g_evLinkDown) {
    g_evLinkDown = false;
    Serial.printf("[diag] Link down. Raw reports seen: %u, decoded updates: %u\n",
                  (unsigned)g_rawCount, (unsigned)g_dataCount);
  }

  // Every 3 s while linked: counters, so "nothing happens" becomes measurable.
  if (g_linkUp && (g_rawMode || g_dataCount == 0) && now - g_lastDiagMs >= 3000) {
    g_lastDiagMs = now;
    Serial.printf("[diag] raw reports: %u   decoded updates: %u   class: %s%s\n",
                  (unsigned)g_rawCount, (unsigned)g_dataCount, className(g_dataClass),
                  g_rawCount == 0 ? "   <- pad is not sending input yet" : "");
  }

  // Raw report bytes: human hex lines (r) and/or decimal @RAW lines for the PC app.
  if ((g_rawMode || g_hostRaw) && g_rawFresh && now - g_rawLastPrintMs >= 50) {
    uint8_t buf[64];
    uint8_t len;
    portENTER_CRITICAL(&g_mux);
    len = g_rawLen;
    memcpy(buf, g_raw, len);
    g_rawFresh = false;
    portEXIT_CRITICAL(&g_mux);
    const bool changed = len != g_rawLastLen || memcmp(buf, g_rawLast, len) != 0;
    if (g_hostRaw) {
      Serial.printf("@RAW %u", (unsigned)len);
      for (uint8_t k = 0; k < len; k++) Serial.printf(" %u", (unsigned)buf[k]);
      Serial.println();
    }
    if (g_rawMode && changed) {
      Serial.printf("RAW %2u B:", (unsigned)len);
      for (uint8_t k = 0; k < len; k++) Serial.printf(" %02X", buf[k]);
      Serial.println();
    }
    memcpy(g_rawLast, buf, len);
    g_rawLastLen = len;
    g_rawLastPrintMs = now;
  }

  // Debug log was switched on for the connection; switch it off again.
  if (g_verboseOffAtMs && (int32_t)(now - g_verboseOffAtMs) >= 0) {
    g_verboseOffAtMs = 0;
    if (g_verbose) {
      g_verbose = false;
      Serial.println("[diag] Bluepad32 debug log off again (v turns it back on).");
    }
  }
}

// --------------------------------------------------------------------- help
static void printHelp() {
  Serial.println();
  Serial.println("Commands:");
  Serial.println("  s        scan 12 s and list devices   (s 20 = scan 20 s)");
  Serial.println("  1,2,...  connect to that device from the list");
  Serial.println("  l        refresh the list");
  Serial.println("  x        cancel a pending connection");
  Serial.println("  d        disconnect");
  Serial.println("  i        status");
  Serial.println("  f        forget all saved pairings");
  Serial.println("  a        arm the motors (same as Menu on the pad)");
  Serial.println("  k        stop + disarm (same as B on the pad)");
  Serial.println("  m 60     set the speed limit to 60 %");
  Serial.println("  t        motor test, wheel by wheel (wheels off the ground!)");
  Serial.println("  p        show/hide gamepad values");
  Serial.println("  r        show/hide raw HID reports");
  Serial.println("  v        show/hide Bluepad32 debug log");
  Serial.println("  h        this help");
}

static void printBanner() {
  Serial.println();
  Serial.println("==============================================================");
  Serial.println(" ESP32 Universal Remote - step 2: Bluetooth car (L298N, 2 motors)");
  Serial.println("==============================================================");
  Serial.println(" First time: X10 on BT, hold Home 3 s (fast flash), type s,");
  Serial.println(" then its number. After that, Home on the pad reconnects it.");
  Serial.println(" Controls are mapped in flash (PC app: tools/controller_mapper):");
  printMapHuman();
  printHelp();
}

// ------------------------------------------------------------------- motors
static void pwmAttach(CarMotor& m) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(m.en, PWM_FREQ_HZ, PWM_BITS);
#else
  ledcSetup(m.channel, PWM_FREQ_HZ, PWM_BITS);
  ledcAttachPin(m.en, m.channel);
#endif
}

static void pwmWrite(const CarMotor& m, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(m.en, duty);
#else
  ledcWrite(m.channel, duty);
#endif
}

static void motorInit(CarMotor& m) {
  pinMode(m.in1, OUTPUT);
  pinMode(m.in2, OUTPUT);
  digitalWrite(m.in1, LOW);
  digitalWrite(m.in2, LOW);
  pwmAttach(m);
  pwmWrite(m, 0);
  m.current = 0.0f;
}

static void refreshActiveFlag() {
  g_motorsActive = (g_left.duty > 0) || (g_right.duty > 0);
}

// cmd: -1 = full reverse ... 0 = coast ... +1 = full forward
static void motorOutput(CarMotor& m, float cmd) {
  const float wheelCmd = cmd;  // direction as the driver sees it (before INVERT)
  if (m.invert) cmd = -cmd;
  const float mag = fabsf(cmd);
  if (mag < 0.01f) {
    pwmWrite(m, 0);
    digitalWrite(m.in1, LOW);
    digitalWrite(m.in2, LOW);
    m.duty = 0;
    m.dir = 0;
    refreshActiveFlag();
    return;
  }
  digitalWrite(m.in1, cmd > 0 ? HIGH : LOW);
  digitalWrite(m.in2, cmd > 0 ? LOW : HIGH);
  // Map 0..1 onto MIN_DUTY..PWM_MAX so small inputs still move the car.
  uint32_t duty = MIN_DUTY + (uint32_t)(fminf(mag, 1.0f) * (float)(PWM_MAX - MIN_DUTY) + 0.5f);
  if (duty > PWM_MAX) duty = PWM_MAX;
  pwmWrite(m, duty);
  m.duty = duty;
  m.dir = wheelCmd > 0 ? 1 : -1;
  refreshActiveFlag();
}

// L298N "fast motor stop": EN high with IN1 = IN2 shorts the motor.
static void motorBrake(CarMotor& m) {
  digitalWrite(m.in1, LOW);
  digitalWrite(m.in2, LOW);
  pwmWrite(m, PWM_MAX);
  m.duty = PWM_MAX;
  m.dir = 2;
  m.current = 0.0f;
  refreshActiveFlag();
}

// Hardware-only cut (EN off, IN low). Safe to call from the Bluetooth task or
// the watchdog timer; loop() does the bookkeeping afterwards.
static void cutMotorsRaw() {
  pwmWrite(g_left, 0);
  pwmWrite(g_right, 0);
  digitalWrite(g_left.in1, LOW);
  digitalWrite(g_left.in2, LOW);
  digitalWrite(g_right.in1, LOW);
  digitalWrite(g_right.in2, LOW);
  g_motorsActive = false;
}

// Stop with a short active brake (BRAKE_MS), then coast. Used by all safety stops.
static void brakeStop() {
  g_targetL = g_targetR = 0.0f;
  motorBrake(g_left);
  motorBrake(g_right);
  g_brakeUntilMs = millis() + BRAKE_MS;
}

// Safety layer 4: runs every 50 ms on the esp_timer task, independent of loop().
static void motorWatchdogCb(void* arg) {
  (void)arg;
  if (g_motorsActive && millis() - g_motorKickMs > MOTOR_WATCHDOG_MS) {
    cutMotorsRaw();
    g_wdTripped = true;
  }
}

static void startMotorWatchdog() {
  esp_timer_create_args_t args = {};
  args.callback = &motorWatchdogCb;
  args.name = "motor_wd";
  esp_timer_handle_t timer;
  if (esp_timer_create(&args, &timer) == ESP_OK) esp_timer_start_periodic(timer, 50 * 1000);
}

// Safety layer 1: shorter Bluetooth link-loss timeout. BTstack state may only
// be touched on its own thread, so this is queued onto it from setup().
static void applyLinkLossTimeout(void* ctx) {
  (void)ctx;
  gap_set_link_supervision_timeout((uint16_t)(LINK_LOSS_TIMEOUT_MS * 1000UL / 625UL));  // 0.625 ms units
  g_lstoApplied = true;
}

static float rampToward(float current, float target, float maxStep) {
  if (target > current + maxStep) return current + maxStep;
  if (target < current - maxStep) return current - maxStep;
  return target;
}

// ------------------------------------------------------------------ mapping
static void setDefaultMap(CarMap& m) {
  memset(&m, 0, sizeof(m));
  m.magic = MAP_MAGIC;
  m.steer = MAP_AX_LX;
  m.fwd = MAP_AX_RT;
  m.rev = MAP_AX_LT;
  m.armBtn = MAP_BTN_MENU;
  m.stopBtn = MAP_BTN_B;
  m.speedUpBtn = MAP_BTN_DUP;
  m.speedDownBtn = MAP_BTN_DDOWN;
  m.dzStickPct = DEFAULT_DZ_STICK_PCT;
  m.dzTrigPct = DEFAULT_DZ_TRIG_PCT;
  for (int i = MAP_AX_LX; i <= MAP_AX_RY; i++) m.cal[i] = {-512, 0, 511};
  m.cal[MAP_AX_LT] = {0, 0, 1023};
  m.cal[MAP_AX_RT] = {0, 0, 1023};
}

static bool isTriggerAxis(uint8_t id) { return id == MAP_AX_LT || id == MAP_AX_RT; }

static bool mapLooksValid(const CarMap& m) {
  if (m.magic != MAP_MAGIC) return false;
  if (m.steer >= MAP_AX_COUNT || m.fwd >= MAP_AX_COUNT || m.rev >= MAP_AX_COUNT) return false;
  if (m.armBtn >= MAP_BTN_COUNT || m.stopBtn >= MAP_BTN_COUNT || m.stopBtn == MAP_BTN_NONE) return false;
  if (m.speedUpBtn >= MAP_BTN_COUNT || m.speedDownBtn >= MAP_BTN_COUNT) return false;
  if (m.dzStickPct > 50 || m.dzTrigPct > 50) return false;
  for (int i = MAP_AX_LX; i < MAP_AX_COUNT; i++) {
    const AxisCal& c = m.cal[i];
    if (isTriggerAxis(i) ? !(c.max > c.min) : !(c.min < c.center && c.center < c.max)) return false;
  }
  return true;
}

static int rawAxis(uint8_t id, const PadState& s) {
  switch (id) {
    case MAP_AX_LX: return s.lx;
    case MAP_AX_LY: return s.ly;
    case MAP_AX_RX: return s.rx;
    case MAP_AX_RY: return s.ry;
    case MAP_AX_LT: return s.lt;
    case MAP_AX_RT: return s.rt;
    default:        return 0;
  }
}

// Calibrated value with deadzone: sticks -1..1, triggers 0..1.
// (tools/controller_mapper/controller_mapper.py mirrors this exactly.)
static float axisValue(uint8_t id, const PadState& s) {
  if (id == MAP_AX_NONE || id >= MAP_AX_COUNT) return 0.0f;
  const AxisCal& c = g_map.cal[id];
  const int raw = rawAxis(id, s);
  if (isTriggerAxis(id)) {
    const int span = c.max - c.min;
    if (span <= 0) return 0.0f;
    float v = (float)(raw - c.min) / (float)span;
    v = fminf(fmaxf(v, 0.0f), 1.0f);
    const float dz = (float)g_map.dzTrigPct / 100.0f;
    return v <= dz ? 0.0f : (v - dz) / (1.0f - dz);
  }
  const int d = raw - c.center;
  const int span = d >= 0 ? (c.max - c.center) : (c.center - c.min);
  if (span <= 0) return 0.0f;
  float v = (float)d / (float)span;
  v = fminf(fmaxf(v, -1.0f), 1.0f);
  const float dz = (float)g_map.dzStickPct / 100.0f;
  const float a = fabsf(v);
  if (a <= dz) return 0.0f;
  const float out = (a - dz) / (1.0f - dz);
  return v < 0 ? -out : out;
}

static float mappedAxis(uint8_t id, uint8_t invert, const PadState& s) {
  const float v = axisValue(id, s);
  return invert ? -v : v;
}

static bool buttonDown(uint8_t id, const PadState& s) {
  switch (id) {
    case MAP_BTN_A:      return (s.buttons & BUTTON_A) != 0;
    case MAP_BTN_B:      return (s.buttons & BUTTON_B) != 0;
    case MAP_BTN_X:      return (s.buttons & BUTTON_X) != 0;
    case MAP_BTN_Y:      return (s.buttons & BUTTON_Y) != 0;
    case MAP_BTN_LB:     return (s.buttons & BUTTON_SHOULDER_L) != 0;
    case MAP_BTN_RB:     return (s.buttons & BUTTON_SHOULDER_R) != 0;
    case MAP_BTN_L2:     return (s.buttons & BUTTON_TRIGGER_L) != 0;
    case MAP_BTN_R2:     return (s.buttons & BUTTON_TRIGGER_R) != 0;
    case MAP_BTN_L3:     return (s.buttons & BUTTON_THUMB_L) != 0;
    case MAP_BTN_R3:     return (s.buttons & BUTTON_THUMB_R) != 0;
    case MAP_BTN_HOME:   return (s.misc & MISC_BUTTON_SYSTEM) != 0;
    case MAP_BTN_VIEW:   return (s.misc & MISC_BUTTON_SELECT) != 0;
    case MAP_BTN_MENU:   return (s.misc & MISC_BUTTON_START) != 0;
    case MAP_BTN_SHARE:  return (s.misc & MISC_BUTTON_CAPTURE) != 0;
    case MAP_BTN_DUP:    return (s.dpad & DPAD_UP) != 0;
    case MAP_BTN_DDOWN:  return (s.dpad & DPAD_DOWN) != 0;
    case MAP_BTN_DLEFT:  return (s.dpad & DPAD_LEFT) != 0;
    case MAP_BTN_DRIGHT: return (s.dpad & DPAD_RIGHT) != 0;
    default:             return false;
  }
}

static bool buttonPressed(uint8_t id, const PadState& now, const PadState& before) {
  return buttonDown(id, now) && !buttonDown(id, before);
}

static float forwardInput(const PadState& s) { return fmaxf(0.0f, mappedAxis(g_map.fwd, g_map.fwdInv, s)); }
static float reverseInput(const PadState& s) { return fmaxf(0.0f, mappedAxis(g_map.rev, g_map.revInv, s)); }

static bool driveReleased() {
  return g_padValid && forwardInput(g_pad) == 0.0f && reverseInput(g_pad) == 0.0f;
}

static void printMapHuman() {
  Serial.printf("[map] forward=%s%s reverse=%s%s steer=%s%s | arm=%s stop=%s speed=%s/%s | deadzone stick %u %% trigger %u %%%s\n",
                AXIS_NAMES[g_map.fwd], g_map.fwdInv ? "(inv)" : "", AXIS_NAMES[g_map.rev], g_map.revInv ? "(inv)" : "",
                AXIS_NAMES[g_map.steer], g_map.steerInv ? "(inv)" : "", BUTTON_NAMES[g_map.armBtn],
                BUTTON_NAMES[g_map.stopBtn], BUTTON_NAMES[g_map.speedUpBtn], BUTTON_NAMES[g_map.speedDownBtn],
                (unsigned)g_map.dzStickPct, (unsigned)g_map.dzTrigPct, g_mapDirty ? "  (not saved)" : "");
}

static void loadMap() {
  setDefaultMap(g_map);
  CarMap stored;
  bool ok = false;
  if (g_prefs.begin("carmap", false)) {
    if (g_prefs.getBytesLength("map") == sizeof(CarMap) &&
        g_prefs.getBytes("map", &stored, sizeof(CarMap)) == sizeof(CarMap) && mapLooksValid(stored)) {
      g_map = stored;
      ok = true;
    }
    g_prefs.end();
  }
  g_mapDirty = false;
  Serial.println(ok ? "[map] Loaded from flash." : "[map] No saved mapping - using defaults.");
}

static bool saveMap() {
  if (!g_prefs.begin("carmap", false)) return false;
  const size_t n = g_prefs.putBytes("map", &g_map, sizeof(CarMap));
  g_prefs.end();
  if (n == sizeof(CarMap)) g_mapDirty = false;
  return n == sizeof(CarMap);
}

// ---------------------------------------------------------------- car logic
// Mapped forward/reverse (proportional) and steering -> left/right wheel targets.
static void computeTargets(const PadState& s) {
  const float drive = forwardInput(s) - reverseInput(s);
  const float steer = mappedAxis(g_map.steer, g_map.steerInv, s) * TURN_GAIN;
  float l = drive + steer;  // steer right -> left wheel faster -> car turns right
  float r = drive - steer;
  const float biggest = fmaxf(fabsf(l), fabsf(r));
  if (biggest > 1.0f) {     // keep the turn ratio when both are saturated
    l /= biggest;
    r /= biggest;
  }
  const float limit = (float)g_maxSpeedPct / 100.0f;
  g_targetL = l * limit;
  g_targetR = r * limit;
}

static void disarm(const char* why) {
  brakeStop();
  const bool wasArmed = g_armed;
  g_armed = false;
  g_failsafe = false;
  g_needNeutral = false;
  digitalWrite(PIN_LED, LOW);
  if (wasArmed) Serial.printf("[car] STOPPED and disarmed (%s). Press %s to arm again.\n", why, BUTTON_NAMES[g_map.armBtn]);
}

static void arm() {
  if (!(g_ctl && g_ctl->isConnected())) {
    Serial.println("[car] Connect the pad first.");
    return;
  }
  if (g_armed) {
    Serial.println("[car] Already armed.");
    return;
  }
  if (g_padValid && !driveReleased()) {
    Serial.printf("[car] Release %s and %s first, then arm again.\n", AXIS_NAMES[g_map.fwd], AXIS_NAMES[g_map.rev]);
    return;
  }
  g_armed = true;
  g_failsafe = false;
  g_needNeutral = false;
  g_lastDataMs = millis();
  digitalWrite(PIN_LED, HIGH);
  Serial.printf("[car] ARMED. %s forward, %s reverse, %s steers, %s stops. Limit %d %%.\n", AXIS_NAMES[g_map.fwd],
                AXIS_NAMES[g_map.rev], AXIS_NAMES[g_map.steer], BUTTON_NAMES[g_map.stopBtn], g_maxSpeedPct);
}

static void setMaxSpeed(int pct) {
  if (pct < 10)  pct = 10;
  if (pct > 100) pct = 100;
  g_maxSpeedPct = pct;
  if (g_padValid) computeTargets(g_pad);
  Serial.printf("[car] Speed limit %d %%\n", g_maxSpeedPct);
}

static void handlePadButtons(const PadState& now, const PadState& before) {
  if (buttonPressed(g_map.stopBtn, now, before))      disarm("stop button");
  else if (buttonPressed(g_map.armBtn, now, before))  arm();
  if (buttonPressed(g_map.speedUpBtn, now, before))   setMaxSpeed(g_maxSpeedPct + 10);
  if (buttonPressed(g_map.speedDownBtn, now, before)) setMaxSpeed(g_maxSpeedPct - 10);
}

static const char* dirText(int8_t dir) {
  switch (dir) {
    case 1:  return "FWD";
    case -1: return "REV";
    case 2:  return "BRK";
    default: return "---";
  }
}

// Runs every 10 ms: safety checks, ramping, motor output, status line.
static void updateCar() {
  const uint32_t now = millis();
  const uint32_t dt = now - g_lastStepMs;
  if (dt < 10) return;
  g_lastStepMs = now;

  if (now - g_rateSampleMs >= 1000) {  // controller updates per second, for i
    g_dataRate = g_dataCount - g_rateSampleCount;
    g_rateSampleCount = g_dataCount;
    g_rateSampleMs = now;
  }

  // ---- safety checks (any of them stops the car)
  if (g_cutRequest) {                        // layer 3: BT task reported a disconnect
    g_cutRequest = false;
    disarm("Bluetooth link lost");
  }
  if (g_wdTripped) {                         // layer 4: watchdog had to cut the motors
    g_wdTripped = false;
    disarm("motor watchdog: control loop stalled");
  }
  if (g_armed && !(g_ctl && g_ctl->isConnected())) disarm("controller lost");

  const uint32_t silentMs = now - g_lastDataMs;
  if (g_armed && REARM_AFTER_MS > 0 && silentMs > REARM_AFTER_MS) {
    disarm("no pad data for 3 s");           // layer 2b: long gap -> disarm
  }
  const bool fs = g_armed && FAILSAFE_MS > 0 && silentMs > FAILSAFE_MS;
  if (fs && !g_failsafe) {                   // layer 2: short gap -> brake, hold
    g_failsafe = true;
    g_needNeutral = true;
    brakeStop();
    Serial.println("[car] FAILSAFE: no pad data - braking. Release forward/reverse to drive again.");
  } else if (!fs && g_failsafe) {
    g_failsafe = false;
    Serial.println("[car] Pad data back. Release forward/reverse to drive again.");
  }
  if (g_armed && g_needNeutral && !g_failsafe && driveReleased()) {
    g_needNeutral = false;
    Serial.println("[car] Forward/reverse released - driving enabled again.");
  }

  // ---- motor output: brake window, then ramp toward the target
  g_motorKickMs = now;  // tells the motor watchdog that loop() is alive
  if ((int32_t)(g_brakeUntilMs - now) > 0) {
    motorBrake(g_left);
    motorBrake(g_right);
  } else {
    float tl = 0.0f, tr = 0.0f;
    if (g_armed && !g_failsafe && !g_needNeutral) {
      tl = g_targetL;
      tr = g_targetR;
    }
    const float step = (float)dt / (float)RAMP_MS;
    g_left.current  = rampToward(g_left.current, tl, step);
    g_right.current = rampToward(g_right.current, tr, step);
    motorOutput(g_left, g_left.current);
    motorOutput(g_right, g_right.current);
  }

  // ---- status: PWM duty per wheel, at most 5 lines/s, only when it changes
  const bool changed = g_left.dir != g_printedDirL || g_right.dir != g_printedDirR ||
                       abs((int)g_left.duty - (int)g_printedDutyL) > 3 ||
                       abs((int)g_right.duty - (int)g_printedDutyR) > 3;
  if (changed && !g_hostStream && now - g_lastCarPrintMs >= 200) {  // the app gets @CAR instead
    g_lastCarPrintMs = now;
    g_printedDutyL = g_left.duty;
    g_printedDutyR = g_right.duty;
    g_printedDirL = g_left.dir;
    g_printedDirR = g_right.dir;
    Serial.printf("[car] left %s pwm %3u   right %s pwm %3u   (limit %d %%)\n",
                  dirText(g_left.dir), (unsigned)g_left.duty,
                  dirText(g_right.dir), (unsigned)g_right.duty, g_maxSpeedPct);
  }
}

static void waitKicking(uint32_t ms) {  // delay() that keeps the motor watchdog fed
  const uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    g_motorKickMs = millis();
    delay(10);
  }
}

static void motorTest() {
  disarm("motor test");
  waitKicking(BRAKE_MS);
  Serial.println("[test] Wheels OFF the ground! Each step runs 0.6 s at 40 % of full speed.");
  CarMotor* motors[4] = {&g_left, &g_left, &g_right, &g_right};
  const float values[4] = {0.4f, -0.4f, 0.4f, -0.4f};
  const char* labels[4] = {"LEFT forward", "LEFT reverse", "RIGHT forward", "RIGHT reverse"};
  for (int i = 0; i < 4; i++) {
    motorOutput(*motors[i], values[i]);
    Serial.printf("[test] %-13s  %s pwm %u\n", labels[i], dirText(motors[i]->dir), (unsigned)motors[i]->duty);
    waitKicking(600);
    motorOutput(*motors[i], 0.0f);
    waitKicking(400);
  }
  Serial.println("[test] Done. Wrong direction on a wheel: set INVERT_LEFT / INVERT_RIGHT.");
  Serial.println("[test] Left and right swapped: swap the two motor pin groups.");
}

// --------------------------------------------------------------------- list
static void buildAndPrintList() {
  portENTER_CRITICAL(&g_mux);
  g_listCount = g_seenCount;
  memcpy(g_list, g_seen, sizeof(SeenDevice) * g_seenCount);
  portEXIT_CRITICAL(&g_mux);

  // strongest signal first; unknown RSSI (0) last
  for (int a = 1; a < g_listCount; a++) {
    SeenDevice key = g_list[a];
    const int keyR = key.rssi ? key.rssi : -128;
    int b = a - 1;
    while (b >= 0 && (g_list[b].rssi ? g_list[b].rssi : -128) < keyR) {
      g_list[b + 1] = g_list[b];
      b--;
    }
    g_list[b + 1] = key;
  }

  if (g_listCount == 0) {
    Serial.println("No Bluetooth gamepads/keyboards/mice heard yet.");
    Serial.println("Is the X10 flashing fast (pairing mode)? Phones, PCs and headphones are not listed.");
    return;
  }
  Serial.println();
  Serial.println("  #  RSSI  Address            Kind       Name");
  Serial.println(" --  ----  -----------------  ---------  ------------------------------");
  for (int i = 0; i < g_listCount; i++) {
    char a[18];
    addrToStr(g_list[i].addr, a);
    char rssi[6];
    if (g_list[i].rssi) snprintf(rssi, sizeof(rssi), "%4d", g_list[i].rssi);
    else                snprintf(rssi, sizeof(rssi), "   ?");
    Serial.printf(" %2d  %s  %s  %-9s  %s\n", i + 1, rssi, a, codKind(g_list[i].cod),
                  g_list[i].name[0] ? g_list[i].name : "(no name yet)");
  }
  Serial.println();
  Serial.println("Type the device number and press Enter to connect. Scanning continues; l refreshes.");
}

static void announceNewFinds() {
  SeenDevice fresh[MAX_SEEN];
  int n = 0;
  portENTER_CRITICAL(&g_mux);
  for (int i = 0; i < g_seenCount; i++) {
    if (!g_seen[i].announced) {
      g_seen[i].announced = true;
      fresh[n++] = g_seen[i];
    }
  }
  portEXIT_CRITICAL(&g_mux);
  for (int i = 0; i < n; i++) {
    char a[18];
    addrToStr(fresh[i].addr, a);
    Serial.printf("  found %s  %-9s %s\n", a, codKind(fresh[i].cod),
                  fresh[i].name[0] ? fresh[i].name : "(name not received yet)");
  }
}

static void startScan(uint32_t seconds) {
  if (seconds < 3)  seconds = 3;
  if (seconds > 60) seconds = 60;
  portENTER_CRITICAL(&g_mux);
  g_seenCount = 0;
  portEXIT_CRITICAL(&g_mux);
  g_scanActive = true;
  g_scanEndMs  = millis() + seconds * 1000;
  BP32.enableNewBluetoothConnections(true);
  Serial.printf("\nScanning for %u s (Classic + BLE) ...\n", (unsigned)seconds);
}

// ------------------------------------------------------------------- select
static void selectDevice(int n) {
  const SeenDevice d = g_list[n - 1];
  char a[18];
  addrToStr(d.addr, a);

  if (g_ctl) {
    disarm("switching controller");
    Serial.println("Disconnecting the current controller first.");
    ControllerPtr old = g_ctl;
    g_ctl = nullptr;  // so its disconnect callback stays quiet
    old->disconnect();
  }

  portENTER_CRITICAL(&g_mux);
  memcpy(g_target, d.addr, 6);
  g_haveTarget = true;
  portEXIT_CRITICAL(&g_mux);
  strncpy(g_targetName, d.name[0] ? d.name : a, sizeof(g_targetName) - 1);
  g_targetName[sizeof(g_targetName) - 1] = '\0';
  g_lastReminderMs = millis();

  BP32.enableNewBluetoothConnections(true);
  Serial.printf("\nSelected %s [%s].\n", g_targetName, a);
  Serial.println("Connecting the next time it is heard (usually within 15 s). Keep it in pairing mode. x cancels.");
}

// ------------------------------------------------- Bluepad32 callbacks
static void onConnectedController(ControllerPtr ctl) {
  if (g_ctl != nullptr && g_ctl != ctl) {
    Serial.println("A second controller connected - disconnecting it (one at a time).");
    ctl->disconnect();
    return;
  }
  g_ctl = ctl;
  g_haveTarget = false;
  g_lastValid = false;
  g_pendingFresh = false;
  g_padValid = false;
  g_lastDataMs = millis();
  BP32.enableNewBluetoothConnections(false);  // stop scanning: lower latency, less radio noise

  ControllerProperties p = ctl->getProperties();
  char a[18];
  addrToStr(p.btaddr, a);
  const char* link = "unknown";
  uni_hid_device_t* dev = uni_hid_device_get_instance_for_address(p.btaddr);
  if (dev) {
    if (dev->conn.protocol == UNI_BT_CONN_PROTOCOL_BLE)    link = "BLE";
    if (dev->conn.protocol == UNI_BT_CONN_PROTOCOL_BR_EDR) link = "Classic (BR/EDR)";
  }
  Serial.println();
  Serial.printf("Connected: %s [%s]\n", ctl->getModelName().c_str(), a);
  Serial.printf("  link: %s\n", link);
  if (ctl->battery() > 0) Serial.printf("  battery: %d%%\n", ctl->battery() * 100 / 255);
  Serial.printf("[car] Pad ready. Press %s to arm, then %s to drive (wheels off the ground for the first try).\n",
                BUTTON_NAMES[g_map.armBtn], AXIS_NAMES[g_map.fwd]);
  if (g_hostStream) hostPrintConn();
}

static void onDisconnectedController(ControllerPtr ctl) {
  if (ctl != g_ctl) return;
  disarm("controller disconnected");
  g_ctl = nullptr;
  g_padValid = false;
  if (g_hostStream) hostPrintConn();
  Serial.println("\nController disconnected.");
  Serial.println("It is paired now, so pressing Home in BT mode should bring it back. Or type s to scan.");
}

// ----------------------------------------------------------- gamepad output
static PadState readPad(ControllerPtr ctl) {
  PadState s;
  s.lx = ctl->axisX();   s.ly = ctl->axisY();
  s.rx = ctl->axisRX();  s.ry = ctl->axisRY();
  s.lt = ctl->brake();   s.rt = ctl->throttle();
  s.dpad = ctl->dpad();  s.buttons = ctl->buttons();  s.misc = ctl->miscButtons();
  return s;
}

static bool padChanged(const PadState& a, const PadState& b) {
  return abs(a.lx - b.lx) > AXIS_DEADBAND || abs(a.ly - b.ly) > AXIS_DEADBAND ||
         abs(a.rx - b.rx) > AXIS_DEADBAND || abs(a.ry - b.ry) > AXIS_DEADBAND ||
         abs(a.lt - b.lt) > TRIGGER_DEADBAND || abs(a.rt - b.rt) > TRIGGER_DEADBAND ||
         a.dpad != b.dpad || a.buttons != b.buttons || a.misc != b.misc;
}

static const char* dpadText(uint8_t d) {
  const bool u = d & DPAD_UP, dn = d & DPAD_DOWN, r = d & DPAD_RIGHT, l = d & DPAD_LEFT;
  if (u && r)  return "NE";
  if (u && l)  return "NW";
  if (dn && r) return "SE";
  if (dn && l) return "SW";
  if (u)  return "N";
  if (dn) return "S";
  if (r)  return "E";
  if (l)  return "W";
  return "-";
}

static void printPad(const PadState& s) {
  char btn[80] = "";
  auto add = [&](bool on, const char* label) {
    if (on) { strcat(btn, label); strcat(btn, " "); }
  };
  add(s.buttons & BUTTON_A, "A");            add(s.buttons & BUTTON_B, "B");
  add(s.buttons & BUTTON_X, "X");            add(s.buttons & BUTTON_Y, "Y");
  add(s.buttons & BUTTON_SHOULDER_L, "LB");  add(s.buttons & BUTTON_SHOULDER_R, "RB");
  add(s.buttons & BUTTON_TRIGGER_L, "L2");   add(s.buttons & BUTTON_TRIGGER_R, "R2");
  add(s.buttons & BUTTON_THUMB_L, "L3");     add(s.buttons & BUTTON_THUMB_R, "R3");
  add(s.misc & MISC_BUTTON_SELECT, "View");  add(s.misc & MISC_BUTTON_START, "Menu");
  add(s.misc & MISC_BUTTON_SYSTEM, "Home");  add(s.misc & MISC_BUTTON_CAPTURE, "Share");

  Serial.printf("L(%4d,%4d) R(%4d,%4d) LT %4d RT %4d  D-pad %-2s | %s\n",
                s.lx, s.ly, s.rx, s.ry, s.lt, s.rt, dpadText(s.dpad), btn[0] ? btn : "-");
}

// --------------------------------------------------- PC app protocol (@ lines)
// Lines from the ESP32 that start with '@' are for the app; everything else is
// for humans. The app sends '@' commands; humans can keep typing s, 1, a, ...
//   @hello            -> @HELLO <sketch> <protocol>, @CONN ..., @MAP ...; starts the stream
//   @stream 0|1       pad/car stream (@PAD every 40 ms, @CAR every 100 ms)
//   @raw 0|1          raw HID reports as decimal bytes (@RAW len b0 b1 ...)
//   @map?             -> @MAP key=value ...
//   @set <key> <val>  steer|fwd|rev = LX..RT|NONE, steer_inv|fwd_inv|rev_inv = 0|1,
//                     arm|stop|spd_up|spd_down = A..DRIGHT|NONE, dz_stick|dz_trig = 0..50,
//                     cal_<axis> = min,center,max      -> @OK set <key> | @ERR set <key> <why>
//   @save / @load / @defaults   flash save, reload, factory mapping (load/defaults reply @MAP)
//   @arm / @stop / @limit <pct> / @state
static int findName(const char* const* names, int count, const char* s) {
  for (int i = 0; i < count; i++) {
    if (strcasecmp(names[i], s) == 0) return i;
  }
  return -1;
}

static void hostPrintConn() {
  if (g_ctl && g_ctl->isConnected()) Serial.printf("@CONN 1 %s\n", g_ctl->getModelName().c_str());
  else                               Serial.println("@CONN 0");
}

static void hostPrintMap() {
  Serial.printf("@MAP steer=%s fwd=%s rev=%s steer_inv=%u fwd_inv=%u rev_inv=%u arm=%s stop=%s spd_up=%s spd_down=%s"
                " dz_stick=%u dz_trig=%u",
                AXIS_NAMES[g_map.steer], AXIS_NAMES[g_map.fwd], AXIS_NAMES[g_map.rev], (unsigned)g_map.steerInv,
                (unsigned)g_map.fwdInv, (unsigned)g_map.revInv, BUTTON_NAMES[g_map.armBtn], BUTTON_NAMES[g_map.stopBtn],
                BUTTON_NAMES[g_map.speedUpBtn], BUTTON_NAMES[g_map.speedDownBtn], (unsigned)g_map.dzStickPct,
                (unsigned)g_map.dzTrigPct);
  for (int i = MAP_AX_LX; i < MAP_AX_COUNT; i++) {
    Serial.printf(" cal_%s=%d,%d,%d", AXIS_NAMES[i], g_map.cal[i].min, g_map.cal[i].center, g_map.cal[i].max);
  }
  Serial.printf(" saved=%u\n", g_mapDirty ? 0u : 1u);
}

// Validates on a copy; only a fully valid mapping replaces the live one.
static const char* hostSet(const char* key, const char* val) {
  CarMap m = g_map;
  int idx;
  if (!strcasecmp(key, "steer") || !strcasecmp(key, "fwd") || !strcasecmp(key, "rev")) {
    idx = findName(AXIS_NAMES, MAP_AX_COUNT, val);
    if (idx < 0) return "unknown_axis";
    if (!strcasecmp(key, "steer")) m.steer = (uint8_t)idx;
    else if (!strcasecmp(key, "fwd")) m.fwd = (uint8_t)idx;
    else m.rev = (uint8_t)idx;
  } else if (!strcasecmp(key, "steer_inv")) {
    m.steerInv = atoi(val) ? 1 : 0;
  } else if (!strcasecmp(key, "fwd_inv")) {
    m.fwdInv = atoi(val) ? 1 : 0;
  } else if (!strcasecmp(key, "rev_inv")) {
    m.revInv = atoi(val) ? 1 : 0;
  } else if (!strcasecmp(key, "arm") || !strcasecmp(key, "stop") || !strcasecmp(key, "spd_up") ||
             !strcasecmp(key, "spd_down")) {
    idx = findName(BUTTON_NAMES, MAP_BTN_COUNT, val);
    if (idx < 0) return "unknown_button";
    if (!strcasecmp(key, "arm")) m.armBtn = (uint8_t)idx;
    else if (!strcasecmp(key, "stop")) m.stopBtn = (uint8_t)idx;
    else if (!strcasecmp(key, "spd_up")) m.speedUpBtn = (uint8_t)idx;
    else m.speedDownBtn = (uint8_t)idx;
  } else if (!strcasecmp(key, "dz_stick") || !strcasecmp(key, "dz_trig")) {
    const int v = atoi(val);
    if (v < 0 || v > 50) return "deadzone_0_to_50";
    if (!strcasecmp(key, "dz_stick")) m.dzStickPct = (uint8_t)v;
    else m.dzTrigPct = (uint8_t)v;
  } else if (!strncasecmp(key, "cal_", 4)) {
    idx = findName(AXIS_NAMES, MAP_AX_COUNT, key + 4);
    if (idx <= 0) return "unknown_axis";
    int lo, mid, hi;
    if (sscanf(val, "%d,%d,%d", &lo, &mid, &hi) != 3) return "use_min,center,max";
    if (lo < -32768 || hi > 32767) return "out_of_range";
    if (isTriggerAxis(idx) ? (hi - lo < 100) : (mid - lo < 50 || hi - mid < 50)) return "range_too_small";
    m.cal[idx].min = (int16_t)lo;
    m.cal[idx].center = (int16_t)mid;
    m.cal[idx].max = (int16_t)hi;
  } else {
    return "unknown_key";
  }
  if (m.stopBtn == MAP_BTN_NONE) return "stop_button_required";
  if (m.armBtn != MAP_BTN_NONE && m.armBtn == m.stopBtn) return "arm_and_stop_must_differ";
  if (!mapLooksValid(m)) return "invalid_mapping";
  if (memcmp(&m, &g_map, sizeof(CarMap)) != 0) {
    if (g_armed) disarm("mapping changed");
    g_map = m;
    g_mapDirty = true;
    if (g_padValid) computeTargets(g_pad);
  }
  return nullptr;
}

static void handleHostCommand(char* cmd) {
  char* arg = strchr(cmd, ' ');
  if (arg) {
    *arg++ = '\0';
    while (*arg == ' ') arg++;
  }
  const char* a = arg ? arg : "";
  if (!strcasecmp(cmd, "hello")) {
    g_hostStream = true;
    Serial.printf("@HELLO BT_Car_Drive_BP32 %d\n", HOST_PROTOCOL_VERSION);
    hostPrintConn();
    hostPrintMap();
  } else if (!strcasecmp(cmd, "stream")) {
    g_hostStream = atoi(a) != 0;
    Serial.printf("@OK stream %d\n", g_hostStream ? 1 : 0);
  } else if (!strcasecmp(cmd, "raw")) {
    g_hostRaw = atoi(a) != 0;
    Serial.printf("@OK raw %d\n", g_hostRaw ? 1 : 0);
  } else if (!strcasecmp(cmd, "map?") || !strcasecmp(cmd, "state")) {
    if (!strcasecmp(cmd, "state")) hostPrintConn();
    hostPrintMap();
  } else if (!strcasecmp(cmd, "set")) {
    char key[24] = "";
    char val[40] = "";
    if (sscanf(a, "%23s %39s", key, val) != 2) {
      Serial.println("@ERR set ? usage_set_key_value");
      return;
    }
    const char* err = hostSet(key, val);
    if (err) Serial.printf("@ERR set %s %s\n", key, err);
    else     Serial.printf("@OK set %s\n", key);
  } else if (!strcasecmp(cmd, "save")) {
    if (saveMap()) Serial.println("@OK save");
    else           Serial.println("@ERR save flash_write_failed");
  } else if (!strcasecmp(cmd, "load")) {
    if (g_armed) disarm("mapping reloaded");
    loadMap();
    if (g_padValid) computeTargets(g_pad);
    hostPrintMap();
  } else if (!strcasecmp(cmd, "defaults")) {
    if (g_armed) disarm("mapping reset");
    setDefaultMap(g_map);
    g_mapDirty = true;
    if (g_padValid) computeTargets(g_pad);
    hostPrintMap();
  } else if (!strcasecmp(cmd, "arm")) {
    arm();
    Serial.printf("@OK arm %d\n", g_armed ? 1 : 0);
  } else if (!strcasecmp(cmd, "stop")) {
    disarm("stop from the app");
    Serial.println("@OK stop");
  } else if (!strcasecmp(cmd, "limit")) {
    setMaxSpeed(atoi(a));
    Serial.printf("@OK limit %d\n", g_maxSpeedPct);
  } else {
    Serial.printf("@ERR %s unknown_command\n", cmd);
  }
}

// @PAD seq lx ly rx ry lt rt dpad buttons misc       (raw Bluepad32 values)
// @CAR armed failsafe needRelease dirL dutyL dirR dutyR limit padConnected msSinceData
static void hostStreamTick() {
  if (!g_hostStream) return;
  const uint32_t now = millis();
  if (now - g_hostPadMs >= 40) {
    g_hostPadMs = now;
    if (g_padValid) {
      const PadState& s = g_pad;
      Serial.printf("@PAD %u %d %d %d %d %d %d %u %u %u\n", (unsigned)g_dataCount, s.lx, s.ly, s.rx, s.ry, s.lt, s.rt,
                    (unsigned)s.dpad, (unsigned)s.buttons, (unsigned)s.misc);
    }
  }
  if (now - g_hostCarMs >= 100) {
    g_hostCarMs = now;
    Serial.printf("@CAR %d %d %d %d %u %d %u %d %d %u\n", g_armed ? 1 : 0, g_failsafe ? 1 : 0, g_needNeutral ? 1 : 0,
                  (int)g_left.dir, (unsigned)g_left.duty, (int)g_right.dir, (unsigned)g_right.duty, g_maxSpeedPct,
                  (g_ctl && g_ctl->isConnected()) ? 1 : 0, (unsigned)(now - g_lastDataMs));
  }
}

// ------------------------------------------------------------- serial input
static void printStatus() {
  if (g_ctl && g_ctl->isConnected()) {
    ControllerProperties p = g_ctl->getProperties();
    char a[18];
    addrToStr(p.btaddr, a);
    Serial.printf("Connected to %s [%s]", g_ctl->getModelName().c_str(), a);
    if (g_ctl->battery() > 0) Serial.printf(", battery %d%%", g_ctl->battery() * 100 / 255);
    Serial.println();
  } else {
    Serial.println("Not connected.");
  }
  if (g_haveTarget) Serial.printf("Waiting to connect to %s.\n", g_targetName);
  Serial.printf("Car: %s%s%s, limit %d %%, left %s pwm %u, right %s pwm %u\n",
                g_armed ? "ARMED" : "disarmed", g_failsafe ? " (FAILSAFE)" : "",
                g_needNeutral ? " (release triggers)" : "", g_maxSpeedPct,
                dirText(g_left.dir), (unsigned)g_left.duty, dirText(g_right.dir), (unsigned)g_right.duty);
  printMapHuman();
  Serial.printf("Safety: pad updates %u/s, last data %u ms ago, failsafe %u ms, link-loss timeout %s\n",
                (unsigned)g_dataRate, (unsigned)(millis() - g_lastDataMs), (unsigned)FAILSAFE_MS,
                g_lstoApplied ? "2 s (set)" : "default (not set yet)");
  Serial.printf("Link: %s, raw reports: %u, decoded updates: %u, class: %s\n", g_linkUp ? "up" : "down",
                (unsigned)g_rawCount, (unsigned)g_dataCount, className(g_dataClass));
  Serial.printf("Raw report printing: %s, Bluepad32 debug log: %s\n", g_rawMode ? "on" : "off",
                g_verbose ? "on" : "off");
}

static void handleCommand(char* line) {
  while (*line == ' ') line++;
  if (*line == '\0') return;
  if (line[0] == '@') {  // machine command from the PC app
    handleHostCommand(line + 1);
    return;
  }

  if (isdigit((unsigned char)line[0])) {
    const int n = atoi(line);
    if (g_listCount == 0)            Serial.println("Nothing to pick yet - type s to scan first.");
    else if (n < 1 || n > g_listCount) Serial.printf("Pick a number from 1 to %d.\n", g_listCount);
    else                             selectDevice(n);
    return;
  }

  switch (tolower((unsigned char)line[0])) {
    case 's': {
      const int secs = atoi(line + 1);  // "s", "s 20", "s20"
      startScan(secs > 0 ? (uint32_t)secs : DEFAULT_SCAN_SECONDS);
      break;
    }
    case 'l':
      buildAndPrintList();
      break;
    case 'x':
      if (g_haveTarget) {
        g_haveTarget = false;
        Serial.println("Cancelled.");
      } else {
        Serial.println("Nothing pending.");
      }
      break;
    case 'd':
      if (g_ctl) {
        Serial.println("Disconnecting ...");
        g_ctl->disconnect();
      } else {
        Serial.println("Not connected.");
      }
      break;
    case 'i':
      printStatus();
      break;
    case 'f':
      BP32.forgetBluetoothKeys();
      Serial.println("Saved pairings deleted. Put the pad in pairing mode before connecting again.");
      break;
    case 'a':
      arm();
      break;
    case 'k':
      if (g_armed) disarm("k command");
      else         Serial.println("[car] Not armed.");
      break;
    case 'm': {
      const int pct = atoi(line + 1);  // "m 60"
      if (pct > 0) setMaxSpeed(pct);
      else         Serial.printf("[car] Speed limit %d %%. Usage: m 60\n", g_maxSpeedPct);
      break;
    }
    case 't':
      motorTest();
      break;
    case 'p':
      g_padPrint = !g_padPrint;
      g_lastValid = false;
      Serial.printf("Gamepad value lines %s.\n", g_padPrint ? "ON" : "off");
      break;
    case 'r':
      g_rawMode = !g_rawMode;
      g_rawLastLen = 0;  // reprint the current report
      Serial.printf("Raw report printing %s.\n", g_rawMode ? "ON" : "off");
      break;
    case 'v':
      g_verbose = !g_verbose;
      g_verboseOffAtMs = 0;
      Serial.printf("Bluepad32 debug log %s.\n", g_verbose ? "ON" : "off");
      break;
    case 'h':
    case '?':
      printHelp();
      break;
    default:
      Serial.printf("Unknown command '%s'. Type h for help.\n", line);
      break;
  }
}

static void readSerial() {
  static char     buf[96];
  static uint8_t  len        = 0;
  static uint32_t lastCharMs = 0;

  while (Serial.available()) {
    const char c = (char)Serial.read();
    lastCharMs = millis();
    if (c == '\r' || c == '\n') {
      if (len) { buf[len] = '\0'; len = 0; handleCommand(buf); }
      continue;
    }
    if (len < sizeof(buf) - 1) buf[len++] = c;
  }
  // Serial Monitor set to "No line ending": run the command after a short pause.
  if (len && millis() - lastCharMs > 150) {
    buf[len] = '\0';
    len = 0;
    handleCommand(buf);
  }
}

// ------------------------------------------------------------- setup / loop
void setup() {
  // Motors off before anything else.
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);
  motorInit(g_left);
  motorInit(g_right);
  startMotorWatchdog();

  // Install the selection hook and diagnostic wrappers before Bluepad32
  // connects to anything.
  installHooks();

  Serial.begin(115200);
  delay(300);

  BP32.setup(&onConnectedController, &onDisconnectedController);
  BP32.enableVirtualDevice(false);  // no extra "mouse" device for touchpad pads

  loadMap();

  g_lstoReg.callback = &applyLinkLossTimeout;
  g_lstoReg.context = nullptr;
  btstack_run_loop_execute_on_main_thread(&g_lstoReg);

  printBanner();
}

void loop() {
  readSerial();

  if (g_scanActive) {
    announceNewFinds();
    if ((int32_t)(millis() - g_scanEndMs) >= 0) {
      g_scanActive = false;
      buildAndPrintList();
    }
  }

  if (g_haveTarget && millis() - g_lastReminderMs > REMINDER_MS) {
    g_lastReminderMs = millis();
    Serial.printf("Still waiting for %s ... is its LED flashing fast? (x to cancel)\n", g_targetName);
  }

  printDiagnostics();

  BP32.update();
  if (g_ctl && g_ctl->isConnected() && g_ctl->hasData()) {
    const PadState s = readPad(g_ctl);
    g_lastDataMs = millis();
    if (g_padValid) handlePadButtons(s, g_pad);
    g_pad = s;
    g_padValid = true;
    computeTargets(s);
    g_pending = s;
    g_pendingFresh = true;
  }
  updateCar();
  hostStreamTick();
  if (g_lstoApplied && !g_lstoAnnounced) {
    g_lstoAnnounced = true;
    Serial.println("[safety] Bluetooth link-loss timeout set to 2 s (BTstack default is 20 s).");
  }

  const uint32_t now = millis();
  if (g_padPrint && g_pendingFresh && now - g_lastPrintMs >= PRINT_INTERVAL_MS) {
    g_pendingFresh = false;
    if (!g_lastValid || padChanged(g_pending, g_last)) {
      printPad(g_pending);
      g_last = g_pending;
      g_lastValid = true;
      g_lastPrintMs = now;
    }
  }

  delay(1);  // let the idle task run (keeps the watchdog happy)
}
