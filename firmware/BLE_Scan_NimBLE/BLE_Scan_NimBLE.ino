/*
  BLE_Scan_NimBLE.ino  -  ESP32 Universal Remote, step 1 (BLE only)
  ----------------------------------------------------------------
  Scan for Bluetooth Low Energy (BLE) devices, pick one from the Serial
  Monitor, connect, pair, and print the gamepad's input reports.

  Target pad : EasySMX X10, rear switch on "BT". In this mode it presents
               itself as "Xbox Wireless Controller".
  Board      : ESP32 DevKit V1  ->  Tools > Board > esp32 > "ESP32 Dev Module"
                                    (or "DOIT ESP32 DEVKIT V1")
               NOT "ESP32 + Bluepad32 Arduino": that board starts its own
               Bluetooth stack first, and this sketch then crash-loops.
  Library    : NimBLE-Arduino by h2zero, version 2.x (Library Manager)
               PlatformIO: lib_deps = h2zero/NimBLE-Arduino@^2.6.0
  Serial     : 115200 baud, any line-ending setting works

  Serial commands
    s         scan for 5 s and list devices      (s 10 -> scan 10 s)
    1, 2 ...  connect to that device from the list
    l         show the last list again
    d         disconnect
    r         toggle raw hex / decoded gamepad output
    i         connection status
    f         forget all saved pairings
    h         help

  BLE only: the ESP32 Arduino core has no Classic-Bluetooth HID host, so
  Classic pads will NOT show up. That includes the EasySMX X10 in BT mode
  (it copies the Classic Xbox One S pad). For the X10 use
  firmware/BT_Gamepad_Select_BP32 (Bluepad32 board) instead.
*/

#include <NimBLEDevice.h>
#include <vector>
#include <algorithm>
#include <string.h>
#include <ctype.h>

// Stop the build on the Bluepad32 board package instead of crash-looping at boot.
#if defined(CONFIG_BLUEPAD32_PLATFORM_CUSTOM) || defined(CONFIG_BLUEPAD32_PLATFORM_ARDUINO) || defined(CONFIG_BT_CONTROLLER_ONLY)
#error "This is the BLE-only NimBLE sketch. It cannot see the EasySMX X10 (Classic Bluetooth). For the X10 use firmware/BT_Gamepad_Select_BP32 on this Bluepad32 board. Only if you really want this BLE-only sketch: Tools > Board > esp32 > ESP32 Dev Module."
#endif

// ------------------------------------------------------------------ settings
static const uint32_t DEFAULT_SCAN_SECONDS = 5;
static const size_t   MAX_LIST_ROWS        = 40;
static const uint32_t PRINT_INTERVAL_MS    = 50;   // at most 20 prints/s per report
static const int      AXIS_DEADBAND        = 512;  // decoded mode: ignore stick jitter (of 65535)
static const int      TRIGGER_DEADBAND     = 8;    // decoded mode: ignore trigger jitter (of 1023)

// ------------------------------------------------------- GATT UUIDs (16-bit)
static const NimBLEUUID UUID_HID_SERVICE     ((uint16_t)0x1812);
static const NimBLEUUID UUID_HID_REPORT      ((uint16_t)0x2A4D);
static const NimBLEUUID UUID_HID_REPORT_MAP  ((uint16_t)0x2A4B);
static const NimBLEUUID UUID_REPORT_REFERENCE((uint16_t)0x2908);
static const NimBLEUUID UUID_BATTERY_SERVICE ((uint16_t)0x180F);
static const NimBLEUUID UUID_BATTERY_LEVEL   ((uint16_t)0x2A19);

// -------------------------------------------------------------- scan results
struct FoundDevice {
  NimBLEAddress address;
  std::string   name;
  int           rssi        = 0;
  uint16_t      appearance  = 0;
  bool          hidService  = false;  // advertises the HID service (0x1812)
  bool          connectable = false;
  bool          xboxAdvert  = false;  // Xbox-controller style manufacturer data
  bool          xboxPairing = false;  // ...and that data says "pairing mode"
};
static std::vector<FoundDevice> g_devices;

// ---------------------------------------------------------- connection state
static NimBLEClient*     g_client            = nullptr;
static std::string       g_connectedName;
static volatile bool     g_disconnectPending = false;
static volatile int      g_disconnectReason  = 0;
static volatile uint32_t g_reportCount       = 0;
static volatile int      g_battery           = -1;
static volatile bool     g_batteryFresh      = false;
static bool              g_rawMode           = false;
static bool              g_firstReportShown  = false;

// ------------------------------------------- report buffers (BLE task -> loop)
// Notifications arrive on the BLE host task. We only copy them here and do
// all Serial printing from loop(), so slow printing never stalls Bluetooth.
struct ReportSlot {
  uint16_t handle;        // characteristic handle, 0 = slot unused
  uint8_t  len;
  uint8_t  data[64];
  bool     fresh;
  // used by loop() only
  uint8_t  lastLen;
  uint8_t  last[64];
  uint32_t lastPrintMs;
  bool     printedOnce;
};
static const int    MAX_SLOTS = 6;
static ReportSlot   g_slots[MAX_SLOTS];
static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;

static void resetReportSlots() {
  portENTER_CRITICAL(&g_mux);
  memset(g_slots, 0, sizeof(g_slots));
  portEXIT_CRITICAL(&g_mux);
  g_reportCount      = 0;
  g_battery          = -1;
  g_firstReportShown = false;
}

static void onReport(NimBLERemoteCharacteristic* chr, uint8_t* data, size_t len, bool isNotify) {
  (void)isNotify;
  const uint16_t handle = chr->getHandle();
  if (len > sizeof(g_slots[0].data)) len = sizeof(g_slots[0].data);
  portENTER_CRITICAL(&g_mux);
  for (int i = 0; i < MAX_SLOTS; i++) {
    if (g_slots[i].handle == handle || g_slots[i].handle == 0) {
      g_slots[i].handle = handle;
      memcpy(g_slots[i].data, data, len);
      g_slots[i].len   = (uint8_t)len;
      g_slots[i].fresh = true;
      break;
    }
  }
  portEXIT_CRITICAL(&g_mux);
  g_reportCount = g_reportCount + 1;
}

static void onBattery(NimBLERemoteCharacteristic* chr, uint8_t* data, size_t len, bool isNotify) {
  (void)chr; (void)isNotify;
  if (len > 0) {
    g_battery      = data[0];
    g_batteryFresh = true;
  }
}

// ---------------------------------------------------------- client callbacks
class ClientCallbacks : public NimBLEClientCallbacks {
 public:
  void onDisconnect(NimBLEClient* client, int reason) override {
    (void)client;
    g_disconnectReason  = reason;
    g_disconnectPending = true;
  }
  // "Just Works" pairing has no PIN. These only run if a device asks for one.
  void onPassKeyEntry(NimBLEConnInfo& info) override {
    NimBLEDevice::injectPassKey(info, 0);
  }
  void onConfirmPasskey(NimBLEConnInfo& info, uint32_t pin) override {
    (void)pin;
    NimBLEDevice::injectConfirmPasskey(info, true);
  }
};
static ClientCallbacks g_clientCallbacks;

// ------------------------------------------------------------------- helpers
static const char* reasonText(int rc) {
  switch (rc) {
    case 0x205: return "authentication failed";
    case 0x206: return "saved pairing key rejected - type f, then pair again";
    case 0x208: return "link lost - out of range or switched off";
    case 0x213: return "the device ended the connection";
    case 0x216: return "disconnected by the ESP32";
    case 0x23E: return "connection could not be established";
    case 13:    return "timed out";
    default:    return "";
  }
}

static const char* appearanceText(uint16_t a) {
  switch (a) {
    case 0x03C1: return "keyboard";
    case 0x03C2: return "mouse";
    case 0x03C3: return "joystick";
    case 0x03C4: return "gamepad";
    case 0x03C5: return "tablet";
    default:     return ((a >> 6) == 0x0F) ? "HID" : nullptr;  // other HID appearances
  }
}

static bool looksLikeHid(const FoundDevice& d) {
  return d.hidService || d.xboxAdvert || appearanceText(d.appearance) != nullptr;
}

static int listRank(const FoundDevice& d) {
  if (looksLikeHid(d)) return 0;   // gamepads, keyboards, mice first
  if (!d.name.empty()) return 1;   // then anything with a name
  return 2;                        // then anonymous devices
}

static void printHex(const uint8_t* data, size_t len, size_t perLine, const char* indent) {
  for (size_t i = 0; i < len; i++) {
    if (i % perLine == 0) Serial.print(indent);
    Serial.printf("%02X ", data[i]);
    if (i % perLine == perLine - 1 || i == len - 1) Serial.println();
  }
}

static inline int u16le(const uint8_t* p) { return p[0] | (p[1] << 8); }

static size_t listRows() {  // rows actually shown (and selectable)
  return g_devices.size() < MAX_LIST_ROWS ? g_devices.size() : MAX_LIST_ROWS;
}

// --------------------------------------------------------------------- help
static void printHelp() {
  Serial.println();
  Serial.println("Commands:");
  Serial.println("  s        scan 5 s and list devices   (s 10 = scan 10 s)");
  Serial.println("  1,2,...  connect to that device from the list");
  Serial.println("  l        show the last list again");
  Serial.println("  d        disconnect");
  Serial.println("  r        toggle raw hex / decoded gamepad output");
  Serial.println("  i        connection status");
  Serial.println("  f        forget all saved pairings");
  Serial.println("  h        this help");
}

static void printBanner() {
  Serial.println();
  Serial.println("==============================================================");
  Serial.println(" ESP32 Universal Remote - step 1: BLE scan, select, connect");
  Serial.println("==============================================================");
  Serial.println(" BLE ONLY. Classic-Bluetooth pads, including the EasySMX X10");
  Serial.println(" in BT mode, will NOT appear. For the X10 use the Bluepad32");
  Serial.println(" sketch BT_Gamepad_Select_BP32 with the Bluepad32 board.");
  Serial.println(" EasySMX X10: rear switch to BT, then hold Home for 3 s until");
  Serial.println(" the LED flashes fast (pairing mode). Then type s and Enter.");
  Serial.println(" If the pad was paired to your PC or phone before, switch off");
  Serial.println(" Bluetooth there first, or it may reconnect to that instead.");
  printHelp();
}

// --------------------------------------------------------------------- scan
static void printDeviceList() {
  if (g_devices.empty()) {
    Serial.println("No BLE devices found. Check the pad is in pairing mode (fast flashing LED), then s again.");
    return;
  }
  Serial.println();
  Serial.println("  #  RSSI  Address            Type  Name                          Notes");
  Serial.println(" --  ----  -----------------  ----  ----------------------------  ---------------------");
  const size_t rows = listRows();
  for (size_t i = 0; i < rows; i++) {
    const FoundDevice& d = g_devices[i];
    String notes;
    const char* app = appearanceText(d.appearance);
    if (app)               notes += app;
    else if (d.hidService) notes += "HID";
    if (d.xboxAdvert)      notes += notes.length() ? ", Xbox-style" : "Xbox-style";
    if (d.xboxPairing)     notes += " (pairing)";
    if (!d.connectable)    notes += notes.length() ? ", not connectable" : "not connectable";
    Serial.printf(" %2u  %4d  %s  %-4s  %-28.28s  %s\n",
                  (unsigned)(i + 1), d.rssi, d.address.toString().c_str(),
                  d.address.getType() == 0 ? "pub" : "rand",   // 0 = public address
                  d.name.empty() ? "(no name)" : d.name.c_str(), notes.c_str());
  }
  if (g_devices.size() > rows) {
    Serial.printf("  ... and %u more without a name (not shown)\n", (unsigned)(g_devices.size() - rows));
  }
  Serial.println();
  Serial.println("Type the device number and press Enter to connect (or s to scan again).");
}

static void scanDevices(uint32_t seconds) {
  if (seconds < 1)  seconds = 1;
  if (seconds > 30) seconds = 30;
  Serial.printf("\nScanning for %u s ...\n", (unsigned)seconds);

  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setActiveScan(true);   // request scan responses, which usually carry the name
  scan->setInterval(100);
  scan->setWindow(100);
  NimBLEScanResults results = scan->getResults(seconds * 1000, false);  // blocks

  g_devices.clear();
  for (int i = 0; i < results.getCount(); i++) {
    const NimBLEAdvertisedDevice* adv = results.getDevice(i);
    if (!adv) continue;
    FoundDevice d;
    d.address     = adv->getAddress();
    d.name        = adv->haveName() ? adv->getName() : "";
    d.rssi        = adv->getRSSI();
    d.appearance  = adv->haveAppearance() ? adv->getAppearance() : 0;
    d.hidService  = adv->isAdvertisingService(UUID_HID_SERVICE);
    d.connectable = adv->isConnectable();
    if (adv->haveManufacturerData()) {
      // Xbox BLE pads advertise Microsoft data 06 00 00 (normal) or 06 00 03 00 80 (pairing).
      const std::string m = adv->getManufacturerData();
      const uint8_t* p = (const uint8_t*)m.data();
      d.xboxPairing = m.size() == 5 && p[0] == 0x06 && p[1] == 0x00 && p[2] == 0x03 && p[3] == 0x00 && p[4] == 0x80;
      d.xboxAdvert  = d.xboxPairing || (m.size() == 3 && p[0] == 0x06 && p[1] == 0x00 && p[2] == 0x00);
    }
    g_devices.push_back(d);
  }
  scan->clearResults();  // free the library's copy; we keep our own list

  std::sort(g_devices.begin(), g_devices.end(), [](const FoundDevice& a, const FoundDevice& b) {
    const int ra = listRank(a), rb = listRank(b);
    if (ra != rb) return ra < rb;
    return a.rssi > b.rssi;  // stronger signal first
  });

  Serial.printf("Found %u device(s).\n", (unsigned)g_devices.size());
  printDeviceList();
}

// ------------------------------------------------------------------- connect
static bool stillConnected() {
  if (g_client && g_client->isConnected()) return true;
  Serial.println("The device dropped the connection during setup. Put it in pairing mode and try again.");
  return false;
}

static int subscribeHidReports(NimBLERemoteService* hid) {
  // 1) The report map describes the byte layout of every report. Print it once:
  //    it is what we need later to decode any non-Xbox gamepad.
  for (NimBLERemoteCharacteristic* chr : hid->getCharacteristics(true)) {
    if (chr->getUUID() == UUID_HID_REPORT_MAP && chr->canRead()) {
      NimBLEAttValue map = chr->readValue();
      Serial.printf("HID report map (%u bytes):\n", (unsigned)map.size());
      printHex(map.data(), map.size(), 16, "  ");
    }
  }

  // 2) Subscribe to every input report.
  int subscribed = 0;
  Serial.println("HID reports:");
  for (NimBLERemoteCharacteristic* chr : hid->getCharacteristics()) {
    if (!(chr->getUUID() == UUID_HID_REPORT)) continue;

    int reportId = -1, reportType = -1;  // from the Report Reference descriptor
    NimBLERemoteDescriptor* ref = chr->getDescriptor(UUID_REPORT_REFERENCE);
    if (ref) {
      NimBLEAttValue v = ref->readValue();
      if (v.size() >= 2) {
        reportId   = v.data()[0];
        reportType = v.data()[1];
      }
    }
    const char* typeName = reportType == 1 ? "input" : reportType == 2 ? "output"
                         : reportType == 3 ? "feature" : "unknown";
    Serial.printf("  handle 0x%04X  report ID %d  %-7s", chr->getHandle(), reportId, typeName);

    if (chr->canNotify() && (reportType == 1 || reportType == -1)) {
      if (chr->subscribe(true, onReport)) {
        subscribed++;
        Serial.println("  -> subscribed");
      } else {
        Serial.println("  -> subscribe FAILED");
      }
    } else {
      Serial.println();
    }
  }
  return subscribed;
}

static void readBattery() {
  NimBLERemoteService* bat = g_client->getService(UUID_BATTERY_SERVICE);
  if (!bat) return;
  NimBLERemoteCharacteristic* level = bat->getCharacteristic(UUID_BATTERY_LEVEL);
  if (!level) return;
  if (level->canRead()) {
    NimBLEAttValue v = level->readValue();
    if (v.size() > 0) {
      g_battery = v.data()[0];
      Serial.printf("Battery: %d%%\n", (int)g_battery);
    }
  }
  if (level->canNotify()) level->subscribe(true, onBattery);
}

static void connectToDevice(size_t index) {
  const FoundDevice d = g_devices[index];  // copy: a new scan may replace the list
  const std::string label = d.name.empty() ? d.address.toString() : d.name;

  if (!d.connectable) {
    Serial.println("That device only broadcasts and does not accept connections. Pick another one.");
    return;
  }

  if (g_client && g_client->isConnected()) {
    Serial.printf("Disconnecting from %s first ...\n", g_connectedName.c_str());
    g_client->disconnect();
    const uint32_t t0 = millis();
    while (g_client->isConnected() && millis() - t0 < 3000) delay(10);
  }
  resetReportSlots();

  if (!g_client) {
    g_client = NimBLEDevice::createClient();
    g_client->setClientCallbacks(&g_clientCallbacks, false);
    g_client->setConnectTimeout(10 * 1000);  // ms
  }

  Serial.printf("\nConnecting to %s [%s] ...\n", label.c_str(), d.address.toString().c_str());
  if (!g_client->connect(d.address)) {
    const int rc = g_client->getLastError();
    Serial.printf("Connection failed (rc=%d %s).\n", rc, reasonText(rc));
    Serial.println("The pad may have left pairing mode: hold Home 3 s, then s and pick it again.");
    return;
  }
  g_connectedName = label;
  Serial.printf("Connected (RSSI %d dBm). Pairing and encrypting the link ...\n", g_client->getRssi());

  if (g_client->secureConnection()) {
    NimBLEConnInfo info = g_client->getConnInfo();
    Serial.printf("Link encrypted%s.\n", info.isBonded() ? " and bonded (pairing saved on the ESP32)" : "");
  } else {
    const int rc = g_client->getLastError();
    Serial.printf("Pairing did not complete (rc=%d %s). Trying to continue ...\n", rc, reasonText(rc));
  }
  if (!stillConnected()) return;

  NimBLERemoteService* hid = g_client->getService(UUID_HID_SERVICE);
  if (!hid) {
    if (!stillConnected()) return;
    Serial.println("This device has no HID service, so it is not a gamepad/keyboard/mouse.");
    Serial.println("Its services are:");
    for (NimBLERemoteService* s : g_client->getServices(true)) {
      Serial.printf("  %s\n", s->getUUID().toString().c_str());
    }
    Serial.println("Type d to disconnect.");
    return;
  }

  const int subscribed = subscribeHidReports(hid);
  if (!stillConnected()) return;
  readBattery();

  if (subscribed == 0) {
    Serial.println("No input reports could be subscribed. Try f (forget pairings), re-pair, and connect again.");
    return;
  }
  Serial.printf("\nReady: listening to %d input report(s) from %s.\n", subscribed, label.c_str());
  Serial.printf("Move a stick or press a button. Output mode: %s (r to toggle).\n", g_rawMode ? "raw hex" : "decoded");
}

// ----------------------------------------------------------- report printing
// Decoded view assumes the 16-byte Xbox BLE report layout (what the X10 should
// send in BT mode, since it presents itself as an Xbox Wireless Controller).
static bool xboxChanged(const uint8_t* a, const uint8_t* b) {
  for (int k = 0; k < 4; k++) {  // LX, LY, RX, RY
    if (abs(u16le(a + 2 * k) - u16le(b + 2 * k)) > AXIS_DEADBAND) return true;
  }
  for (int k = 4; k < 6; k++) {  // LT, RT
    if (abs(u16le(a + 2 * k) - u16le(b + 2 * k)) > TRIGGER_DEADBAND) return true;
  }
  return memcmp(a + 12, b + 12, 4) != 0;  // d-pad + buttons
}

static void printXbox(const uint8_t* d) {
  static const char* HAT[] = {"-", "N", "NE", "E", "SE", "S", "SW", "W", "NW"};
  const uint8_t hat = d[12], b1 = d[13], b2 = d[14], b3 = d[15];
  char buttons[64] = "";
  auto add = [&](bool on, const char* label) {
    if (on) { strcat(buttons, label); strcat(buttons, " "); }
  };
  add(b1 & 0x01, "A");    add(b1 & 0x02, "B");    add(b1 & 0x08, "X");    add(b1 & 0x10, "Y");
  add(b1 & 0x40, "LB");   add(b1 & 0x80, "RB");   add(b2 & 0x04, "View"); add(b2 & 0x08, "Menu");
  add(b2 & 0x10, "Home"); add(b2 & 0x20, "LS");   add(b2 & 0x40, "RS");   add(b3 & 0x01, "Share");

  Serial.printf("L(%6d,%6d) R(%6d,%6d) LT %4d RT %4d  D-pad %-2s | %s\n",
                u16le(d + 0) - 32768, u16le(d + 2) - 32768,
                u16le(d + 4) - 32768, u16le(d + 6) - 32768,
                u16le(d + 8), u16le(d + 10),
                hat <= 8 ? HAT[hat] : "?", buttons[0] ? buttons : "-");
}

static void printReports() {
  const uint32_t now = millis();
  for (int i = 0; i < MAX_SLOTS; i++) {
    ReportSlot& s = g_slots[i];
    if (s.handle == 0) continue;
    if (now - s.lastPrintMs < PRINT_INTERVAL_MS) continue;  // rate limit, keep data for later

    uint8_t buf[64];
    uint8_t len;
    bool fresh;
    portENTER_CRITICAL(&g_mux);
    fresh = s.fresh;
    len   = s.len;
    if (fresh) memcpy(buf, s.data, len);
    s.fresh = false;
    portEXIT_CRITICAL(&g_mux);
    if (!fresh) continue;

    const bool xbox = !g_rawMode && len == 16;
    bool changed = !s.printedOnce || len != s.lastLen;
    if (!changed) changed = xbox ? xboxChanged(buf, s.last) : memcmp(buf, s.last, len) != 0;
    if (!changed) continue;

    if (!g_firstReportShown) {
      g_firstReportShown = true;
      Serial.println("First input report received - the controller is talking to the ESP32.");
    }
    if (xbox) {
      printXbox(buf);
    } else {
      Serial.printf("[%04X] %2u B:", s.handle, (unsigned)len);
      for (uint8_t k = 0; k < len; k++) Serial.printf(" %02X", buf[k]);
      Serial.println();
    }
    memcpy(s.last, buf, len);
    s.lastLen     = len;
    s.lastPrintMs = now;
    s.printedOnce = true;
  }
}

// ------------------------------------------------------------ serial input
static void printStatus() {
  if (!(g_client && g_client->isConnected())) {
    Serial.println("Not connected.");
    return;
  }
  NimBLEConnInfo info = g_client->getConnInfo();
  Serial.printf("Connected to %s [%s], RSSI %d dBm, %s%s, reports received: %u, battery: ",
                g_connectedName.c_str(), g_client->getPeerAddress().toString().c_str(),
                g_client->getRssi(), info.isEncrypted() ? "encrypted" : "NOT encrypted",
                info.isBonded() ? ", bonded" : "", (unsigned)g_reportCount);
  if (g_battery >= 0) Serial.printf("%d%%\n", (int)g_battery);
  else                Serial.println("n/a");
}

static void handleCommand(char* line) {
  while (*line == ' ') line++;
  if (*line == '\0') return;

  if (isdigit((unsigned char)line[0])) {
    const int n = atoi(line);
    if (g_devices.empty()) {
      Serial.println("Nothing to pick yet - type s to scan first.");
    } else if (n < 1 || n > (int)listRows()) {
      Serial.printf("Pick a number from 1 to %u.\n", (unsigned)listRows());
    } else {
      connectToDevice((size_t)(n - 1));
    }
    return;
  }

  switch (tolower((unsigned char)line[0])) {
    case 's': {
      const int secs = atoi(line + 1);  // "s", "s 10", "s10"
      scanDevices(secs > 0 ? (uint32_t)secs : DEFAULT_SCAN_SECONDS);
      break;
    }
    case 'l':
      printDeviceList();
      break;
    case 'd':
      if (g_client && g_client->isConnected()) {
        Serial.println("Disconnecting ...");
        g_client->disconnect();
      } else {
        Serial.println("Not connected.");
      }
      break;
    case 'r':
      g_rawMode = !g_rawMode;
      for (int i = 0; i < MAX_SLOTS; i++) g_slots[i].printedOnce = false;  // reprint current state
      Serial.printf("Output mode: %s\n", g_rawMode ? "raw hex" : "decoded (Xbox layout, raw for other sizes)");
      break;
    case 'i':
      printStatus();
      break;
    case 'f':
      Serial.printf("Deleting %d saved pairing(s).\n", NimBLEDevice::getNumBonds());
      NimBLEDevice::deleteAllBonds();
      Serial.println("Done. Put the pad back in pairing mode before connecting again.");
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
  Serial.begin(115200);
  delay(500);

  NimBLEDevice::init("ESP32-Remote");
  NimBLEDevice::setPower(9);                                  // +9 dBm, the ESP32 maximum
  NimBLEDevice::setSecurityAuth(true, false, false);          // bond, no MITM, legacy pairing
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);  // "Just Works", no PIN

  printBanner();
}

void loop() {
  readSerial();

  if (g_disconnectPending) {
    g_disconnectPending = false;
    if (!(g_client && g_client->isConnected())) {
      const int r = g_disconnectReason;
      Serial.printf("\nDisconnected from %s (reason 0x%03X %s).\n", g_connectedName.c_str(), r, reasonText(r));
      Serial.println("Type s to scan, or l and a number to reconnect.");
    }
  }

  if (g_batteryFresh) {
    g_batteryFresh = false;
    Serial.printf("Battery: %d%%\n", (int)g_battery);
  }

  printReports();
  delay(1);
}
