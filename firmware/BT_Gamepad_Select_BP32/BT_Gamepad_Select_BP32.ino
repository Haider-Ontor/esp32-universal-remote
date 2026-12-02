/*
  BT_Gamepad_Select_BP32.ino  -  ESP32 Universal Remote, step 1 (v2)
  -------------------------------------------------------------------
  Lists Bluetooth gamepads (Classic AND BLE), lets you pick one from the
  Serial Monitor, connects to it and prints sticks and buttons.

  Why this version: the EasySMX X10 in BT mode copies an Xbox One S pad,
  which uses Classic Bluetooth. The normal ESP32 Arduino core cannot host
  Classic gamepads, so this sketch uses Bluepad32, which brings its own
  Bluetooth stack (BTstack) and an Xbox driver.

  Setup (Arduino IDE)
    1. File > Preferences > Additional boards manager URLs - add both:
         https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json
         https://raw.githubusercontent.com/ricardoquesada/esp32-arduino-lib-builder/master/bluepad32_files/package_esp32_bluepad32_index.json
    2. Tools > Board > Boards Manager: install "esp32" and "esp32_bluepad32".
    3. Tools > Board > "ESP32 + Bluepad32 Arduino" > "ESP32 Dev Module".
    4. Upload, open Serial Monitor at 115200 baud (any line ending).
  No extra library is needed: Bluepad32 comes with that board package.

  Serial commands
    s         scan 12 s and list gamepads/keyboards/mice   (s 20 -> 20 s)
    1, 2 ...  connect to that device from the list
    l         refresh the list (scanning continues in the background)
    x         cancel a pending connection
    d         disconnect
    i         status
    f         forget all saved pairings
    r         show/hide raw HID reports (bytes exactly as the pad sends them)
    v         show/hide Bluepad32's own debug log
    h         help

  Diagnostics (v2.1): lines starting with [diag] show each connection stage
  (link up -> ready -> raw reports -> decoded data). The Bluepad32 debug log
  switches on by itself while connecting and off 8 s after the pad is ready.
*/

#include <Bluepad32.h>
#include <stdarg.h>
#include <string.h>
#include <ctype.h>

// ------------------------------------------------------------------ settings
static const uint32_t DEFAULT_SCAN_SECONDS = 12;  // Classic inquiry is slow: give it 10 s or more
static const uint32_t PRINT_INTERVAL_MS    = 50;  // at most 20 prints/s
static const uint32_t REMINDER_MS          = 15000;
static const int      AXIS_DEADBAND        = 8;   // sticks are -512..511
static const int      TRIGGER_DEADBAND     = 8;   // triggers are 0..1023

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
static bool              g_rawMode    = true;  // print raw reports (r toggles)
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

static void diagOnDisconnected(uni_hid_device_t* d) {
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
    Serial.printf("[diag] 2/4 Ready after %u ms: name \"%s\", VID 0x%04X, PID 0x%04X, type #%d, link %s\n",
                  (unsigned)(now - g_linkUpMs), info.name, info.vid, info.pid, info.type,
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
  if (g_linkUp && now - g_lastDiagMs >= 3000) {
    g_lastDiagMs = now;
    Serial.printf("[diag] raw reports: %u   decoded updates: %u   class: %s%s\n",
                  (unsigned)g_rawCount, (unsigned)g_dataCount, className(g_dataClass),
                  g_rawCount == 0 ? "   <- pad is not sending input yet" : "");
  }

  // Raw report bytes, on change, at most 10 per second.
  if (g_rawMode && g_rawFresh && now - g_rawLastPrintMs >= 100) {
    uint8_t buf[64];
    uint8_t len;
    portENTER_CRITICAL(&g_mux);
    len = g_rawLen;
    memcpy(buf, g_raw, len);
    g_rawFresh = false;
    portEXIT_CRITICAL(&g_mux);
    if (len != g_rawLastLen || memcmp(buf, g_rawLast, len) != 0) {
      Serial.printf("RAW %2u B:", (unsigned)len);
      for (uint8_t k = 0; k < len; k++) Serial.printf(" %02X", buf[k]);
      Serial.println();
      memcpy(g_rawLast, buf, len);
      g_rawLastLen = len;
      g_rawLastPrintMs = now;
    }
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
  Serial.println("  r        show/hide raw HID reports");
  Serial.println("  v        show/hide Bluepad32 debug log");
  Serial.println("  h        this help");
}

static void printBanner() {
  Serial.println();
  Serial.println("==============================================================");
  Serial.println(" ESP32 Universal Remote - step 1 (v2): Bluetooth gamepad link");
  Serial.println(" Bluepad32: Classic + BLE. Lists gamepads, keyboards and mice.");
  Serial.println("==============================================================");
  Serial.println(" EasySMX X10: rear switch to BT, hold Home 3 s until the LED");
  Serial.println(" flashes fast. Turn off Bluetooth on your PC/phone first so the");
  Serial.println(" pad doesn't reconnect there. Then type s and press Enter.");
  printHelp();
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
  g_verbose = true;  // show Bluepad32's own messages while it connects
  g_verboseOffAtMs = 0;
  Serial.printf("\nSelected %s [%s].\n", g_targetName, a);
  Serial.println("Connecting the next time it is heard (usually within 15 s). Keep it in pairing mode. x cancels.");
  Serial.println("(Bluepad32 debug log is ON while connecting - please copy everything from here on.)");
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
  Serial.printf("  VID 0x%04X  PID 0x%04X  link: %s\n", p.vendor_id, p.product_id, link);
  if (ctl->battery() > 0) Serial.printf("  battery: %d%%\n", ctl->battery() * 100 / 255);
  Serial.println("[diag] 3/4 Handed to the sketch. Move a stick or press a button.");
}

static void onDisconnectedController(ControllerPtr ctl) {
  if (ctl != g_ctl) return;
  g_ctl = nullptr;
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
  Serial.printf("Link: %s, raw reports: %u, decoded updates: %u, class: %s\n", g_linkUp ? "up" : "down",
                (unsigned)g_rawCount, (unsigned)g_dataCount, className(g_dataClass));
  Serial.printf("Raw report printing: %s, Bluepad32 debug log: %s\n", g_rawMode ? "on" : "off",
                g_verbose ? "on" : "off");
}

static void handleCommand(char* line) {
  while (*line == ' ') line++;
  if (*line == '\0') return;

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
  static char     buf[32];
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
  // Install the selection hook and diagnostic wrappers before Bluepad32
  // connects to anything.
  installHooks();

  Serial.begin(115200);
  delay(300);

  BP32.setup(&onConnectedController, &onDisconnectedController);
  BP32.enableVirtualDevice(false);  // no extra "mouse" device for touchpad pads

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
    g_pending = readPad(g_ctl);
    g_pendingFresh = true;
  }
  const uint32_t now = millis();
  if (g_pendingFresh && now - g_lastPrintMs >= PRINT_INTERVAL_MS) {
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
