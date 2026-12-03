// Host simulation of firmware/BLE_App_Car_NimBLE with simulated time.
// The phone side uses packets encoded by the app's own JavaScript (gen/packets.h).
#include "Arduino.h"
#include "esp_timer.h"
#include "Preferences.h"
#include "NimBLEDevice.h"
#include <map>
#include <functional>

uint64_t g_simUs = 0;
int g_pinMode[64], g_pinLevel[64], g_ledcChannelPin[16];
uint32_t g_ledcDuty[64], g_analogMv[64];
HostSerial Serial;
std::map<std::string, std::vector<uint8_t>> g_nvs;
std::string NimBLEDevice::name;
int NimBLEDevice::power = 0;
NimBLEServer* NimBLEDevice::server = nullptr;
NimBLEAdvertising* NimBLEDevice::advertising = nullptr;

static int8_t g_mockRssi = -58;
int ble_gap_conn_rssi(uint16_t, int8_t* o) { *o = g_mockRssi; return 0; }
int ble_gap_conn_find(uint16_t, ble_gap_conn_desc* d) { d->conn_itvl = 12; d->conn_latency = 0; d->supervision_timeout = 100; return 0; }

struct host_timer { esp_timer_cb_t cb; void* arg; uint64_t period, next; bool on; };
static std::vector<host_timer*> g_timers;
esp_err_t esp_timer_create(const esp_timer_create_args_t* a, esp_timer_handle_t* out) {
  auto* t = new host_timer{a->callback, a->arg, 0, 0, false};
  g_timers.push_back(t); *out = t; return ESP_OK;
}
esp_err_t esp_timer_start_periodic(esp_timer_handle_t t, uint64_t us) { t->period = us; t->next = g_simUs + us; t->on = true; return ESP_OK; }
void simRunTimers() {
  for (auto* t : g_timers) while (t->on && g_simUs >= t->next) { t->cb(t->arg); t->next += t->period; }
}

#include "../../firmware/BLE_App_Car_NimBLE/BLE_App_Car_NimBLE.ino"
#include "gen/packets.h"

// ------------------------------------------------------------------ harness
static int g_fail = 0, g_pass = 0;
#define CHECK(cond, ...) do { if (cond) { g_pass++; } else { g_fail++; printf("  FAIL line %d: %s  ", __LINE__, #cond); printf(__VA_ARGS__); printf("\n"); } } while (0)

static NimBLECharacteristic *CTRL, *TELEM, *CFG;
static FILE* g_telemDump;
static uint8_t g_seq = 0;

static std::vector<uint8_t> withSeq(std::vector<uint8_t> p) { p[1] = ++g_seq; return p; }
// run loop() for `ms`, sending `pkt` every 20 ms (nullptr = phone silent)
static void run(uint32_t ms, const std::vector<uint8_t>* pkt = nullptr) {
  const uint64_t end = g_simUs + (uint64_t)ms * 1000;
  uint64_t nextPkt = g_simUs;
  while (g_simUs < end) {
    if (pkt && g_simUs >= nextPkt) { CTRL->phoneWrite(withSeq(*pkt)); nextPkt += 20000; }
    loop();  // ~1 ms each (delay(1))
  }
}
static uint32_t dutyL() { return g_ledcDuty[PIN_ENA]; }
static uint32_t dutyR() { return g_ledcDuty[PIN_ENB]; }
static const char* dirOf(uint8_t en, uint8_t a, uint8_t b) {
  if (g_ledcDuty[en] == 0) return "off";
  if (g_pinLevel[a] == g_pinLevel[b]) return "brake";
  return g_pinLevel[a] ? "fwd" : "rev";
}
static std::vector<uint8_t> lastTelem() { return TELEM->notified.empty() ? std::vector<uint8_t>() : TELEM->notified.back(); }
static void dump(const char* label) {
  auto t = lastTelem();
  fprintf(g_telemDump, "%s ", label);
  for (auto b : t) fprintf(g_telemDump, "%02x", b);
  fprintf(g_telemDump, "\n");
}
static int16_t s16(const std::vector<uint8_t>& t, int o) { return (int16_t)(t[o] | (t[o + 1] << 8)); }
static void connectPhone() {
  NimBLEConnInfo ci;
  NimBLEDevice::getAdvertising()->advertising = false;  // the controller stops advertising on connect
  g_server->cb->onConnect(g_server, ci);
}
static void disconnectPhone() { NimBLEConnInfo ci; g_server->cb->onDisconnect(g_server, ci, 0x213); }
static void armCleanly() { run(60, &js_ctrl_idle); run(60, &js_ctrl_arm); }

int main() {
  Serial.quiet = true;
  g_telemDump = fopen("gen/telemetry.txt", "w");
  g_analogMv[PIN_BATTERY] = 2000;  // 2.000 V at the pin = 8.06 V pack with 100k/33k

  printf("== boot\n");
  setup();
  run(50);
  auto* adv = NimBLEDevice::getAdvertising();
  CHECK(adv->isAdvertising(), "advertising after boot");
  CHECK(adv->adv.uuids.size() == 1 && adv->adv.uuids[0] == UUID_SERVICE, "service UUID in the advert");
  CHECK(adv->scanResp && adv->scan.name == "ESP32-Car", "name in scan response");
  CHECK(adv->adv.shortName == "ESP32-C", "short name in the main advert");
  CHECK(adv->adv.payloadSize() <= 31 && adv->scan.payloadSize() <= 31, "advert %zu bytes, scan response %zu bytes (max 31)",
        adv->adv.payloadSize(), adv->scan.payloadSize());
  CHECK(adv->connMode == BLE_GAP_CONN_MODE_UND && adv->discMode == BLE_GAP_DISC_MODE_GEN, "connectable + general discoverable");
  CHECK(adv->minInt == 32 && adv->maxInt == 64, "fast advertising 20-40 ms");
  CHECK(Serial.log.find("[ble] Advertising as \"ESP32-Car\", address 24:6f:28:aa:bb:cc") != std::string::npos, "boot log shows advertising + address");
  CHECK(NimBLEDevice::power == 9, "tx power %d", NimBLEDevice::power);
  CHECK(dutyL() == 0 && dutyR() == 0, "motors off at boot");
  CTRL = g_server->find(UUID_CONTROL); TELEM = g_server->find(UUID_TELEMETRY); CFG = g_server->find(UUID_CONFIG);
  CHECK(CTRL && TELEM && CFG, "3 characteristics");
  CHECK((CTRL->props & NIMBLE_PROPERTY::WRITE_NR) && (TELEM->props & NIMBLE_PROPERTY::NOTIFY), "properties");
  CHECK(CFG->value.size() == 8 && CFG->value[1] == 60 && CFG->value[7] == 30, "config readable with defaults");
  CHECK(TELEM->notified.empty(), "no telemetry before a phone connects");

  printf("== connect, stale ARM must not arm\n");
  connectPhone();
  CHECK(g_server->reqMin == 6 && g_server->reqMax == 12 && g_server->reqTimeout == 100, "conn params %u-%u to %u",
        g_server->reqMin, g_server->reqMax, g_server->reqTimeout);
  run(200, &js_ctrl_arm);
  CHECK(!g_armed, "ARM already on at connect does not arm");
  CHECK(TELEM->notified.size() >= 1 && lastTelem().size() == 20 && lastTelem()[0] == 0x5A, "telemetry 20 bytes, magic");
  dump("connected_disarmed");
  CHECK(lastTelem()[3] == REASON_BOOT, "reason boot");

  printf("== arm and drive straight\n");
  armCleanly();
  CHECK(g_armed, "armed on ARM rising edge with centred sticks");
  run(600, &js_ctrl_full_fwd);
  CHECK(dutyL() == 189 && dutyR() == 189, "full fwd at 60%% -> pwm %u / %u (want 189)", dutyL(), dutyR());
  CHECK(!strcmp(dirOf(PIN_ENA, PIN_IN1, PIN_IN2), "fwd") && !strcmp(dirOf(PIN_ENB, PIN_IN3, PIN_IN4), "fwd"), "both forward");
  run(1000, &js_ctrl_full_fwd);  // let rate counter settle
  auto t = lastTelem();
  CHECK(t[1] & ST_ARMED, "telemetry armed bit");
  CHECK((int8_t)t[7] == 60 && (int8_t)t[8] == 60, "wheel %% %d %d", (int8_t)t[7], (int8_t)t[8]);
  CHECK(t[10] >= 48 && t[10] <= 51, "packets/s %u", t[10]);
  CHECK((int8_t)t[9] == -58, "rssi %d", (int8_t)t[9]);
  CHECK(t[2] == g_seq, "seq echo %u vs %u", t[2], g_seq);
  dump("armed_full_fwd");

  printf("== trim +10 while driving (app config write)\n");
  CFG->phoneWrite(js_cfg_trim_p10);
  run(150, &js_ctrl_full_fwd);
  CHECK(dutyL() == 189 && dutyR() == 179, "trim +10 slows right: %u / %u (want 189 / 179)", dutyL(), dutyR());
  t = lastTelem();
  CHECK((int8_t)t[12] == 10 && t[19] == 1, "telemetry trim %d rev %u", (int8_t)t[12], t[19]);
  CHECK(CFG->value[2] == 10, "config characteristic updated");
  CHECK(g_nvs.empty(), "not saved yet (debounced)");
  run(1600, &js_ctrl_full_fwd);
  CHECK(g_nvs.count("bleCar/cfg") && g_nvs["bleCar/cfg"][2] == 10, "saved to flash after 1.5 s");
  CFG->phoneWrite(js_cfg_trim_n15);
  run(150, &js_ctrl_full_fwd);
  CHECK(dutyR() == 189 && dutyL() == 174, "trim -15 slows left: %u / %u (want 174 / 189)", dutyL(), dutyR());
  CFG->phoneWrite(js_cfg_trim_p10);

  printf("== forward + full right steer\n");
  run(400, &js_ctrl_fwd_right);
  CHECK(dutyL() == 189 && dutyR() == 105, "fwd-right %u / %u (want 189 / 105)", dutyL(), dutyR());
  CHECK(!strcmp(dirOf(PIN_ENB, PIN_IN3, PIN_IN4), "rev"), "right wheel reverses");
  dump("fwd_right");

  printf("== failsafe: phone silent 450 ms\n");
  run(450);  // failsafe at ~300 ms; the next 100 ms telemetry carries it
  CHECK(g_failsafe && g_armed, "failsafe, still armed");
  CHECK(!strcmp(dirOf(PIN_ENA, PIN_IN1, PIN_IN2), "brake") || dutyL() == 0, "braking");
  dump("failsafe");
  CHECK(lastTelem()[1] & ST_FAILSAFE, "telemetry failsafe bit");
  run(300, &js_ctrl_full_fwd);  // data back but stick still pushed
  CHECK(!g_failsafe && g_needNeutral && dutyL() == 0 && dutyR() == 0, "holds at 0 until sticks centred (%u/%u)", dutyL(), dutyR());
  CHECK(lastTelem()[1] & ST_CENTRE, "telemetry centre-sticks bit");
  run(100, &js_ctrl_arm);
  CHECK(!g_needNeutral, "centred -> enabled");
  run(400, &js_ctrl_full_fwd);
  CHECK(dutyL() == 189, "drives again %u", dutyL());

  printf("== long silence disarms\n");
  run(2100);
  CHECK(!g_armed && g_stopReason == REASON_NO_DATA, "disarmed, reason %u", g_stopReason);
  run(300, &js_ctrl_full_fwd);
  CHECK(!g_armed && dutyL() == 0, "stale ARM does not re-arm");
  dump("no_data_disarmed");

  printf("== arm refused when sticks not centred\n");
  run(60, &js_ctrl_idle);
  { auto p = js_ctrl_full_fwd; run(100, &p); }
  CHECK(!g_armed, "not armed with throttle pushed");
  CHECK(lastTelem()[1] & ST_ARM_REFUSED, "telemetry arm-refused bit");
  dump("arm_refused");

  printf("== STOP\n");
  armCleanly();
  run(400, &js_ctrl_full_fwd);
  CHECK(g_armed && dutyL() > 0, "driving");
  run(40, &js_ctrl_stop);
  CHECK(!g_armed && g_stopReason == REASON_STOP_BUTTON, "STOP disarms, reason %u", g_stopReason);
  CHECK(dutyL() == 255 && !strcmp(dirOf(PIN_ENA, PIN_IN1, PIN_IN2), "brake"), "active brake");
  run(400, &js_ctrl_idle);
  CHECK(dutyL() == 0, "then coast");

  printf("== invert while armed disarms; inverted direction\n");
  armCleanly();
  run(300, &js_ctrl_full_fwd);
  CFG->phoneWrite(js_cfg_inv_left);
  run(30, &js_ctrl_full_fwd);
  CHECK(!g_armed && g_stopReason == REASON_SETTINGS, "disarmed, reason %u", g_stopReason);
  run(400, &js_ctrl_idle);
  armCleanly();
  run(400, &js_ctrl_full_fwd);
  CHECK(!strcmp(dirOf(PIN_ENA, PIN_IN1, PIN_IN2), "rev") && !strcmp(dirOf(PIN_ENB, PIN_IN3, PIN_IN4), "fwd"), "left pins inverted");
  t = lastTelem();
  CHECK((int8_t)t[7] == 60, "telemetry shows commanded direction (+60), got %d", (int8_t)t[7]);

  printf("== config clamping and reset\n");
  CFG->phoneWrite(js_cfg_wild);
  run(30, &js_ctrl_idle);
  CHECK(g_cfg.maxSpeedPct == 100 && g_cfg.trimPct == -30 && g_cfg.turnPct == 20 && g_cfg.minDuty == 200 &&
        g_cfg.rampMs10 == 100 && g_cfg.failsafeMs10 == 10, "clamped: %u %d %u %u %u %u", g_cfg.maxSpeedPct, g_cfg.trimPct,
        g_cfg.turnPct, g_cfg.minDuty, g_cfg.rampMs10, g_cfg.failsafeMs10);
  CHECK(CFG->value[1] == 100 && (int8_t)CFG->value[2] == -30, "app reads back the clamped values");
  const uint8_t revBefore = g_cfgRev;
  CFG->phoneWrite(js_cfg_reset);
  run(30, &js_ctrl_idle);
  CHECK(memcmp(&g_cfg, &CONFIG_DEFAULTS, sizeof(CarConfig)) == 0 && g_cfgRev == (uint8_t)(revBefore + 1), "reset to defaults");

  printf("== tank mode\n");
  armCleanly();
  run(500, &js_ctrl_tank);
  CHECK(dutyL() == 189 && dutyR() == 140 && !strcmp(dirOf(PIN_ENB, PIN_IN3, PIN_IN4), "rev"), "tank %u / %u (want 189 / 140 rev)", dutyL(), dutyR());
  CHECK(lastTelem()[1] & ST_TANK, "telemetry tank bit");
  dump("tank");
  // App clamped 5000/-5000 to 1000/-1000; arcade mode: full forward + full LEFT
  // -> l = 0.3, r = 1.7 -> normalised l 0.18, r 1 -> x0.6 -> pwm 107 / 189.
  run(500, &js_ctrl_clamped);
  CHECK(dutyL() == 107 && dutyR() == 189, "full fwd + full left: %u / %u (want 107 / 189)", dutyL(), dutyR());

  printf("== motor watchdog (loop stalls)\n");
  armCleanly();
  run(400, &js_ctrl_full_fwd);
  CHECK(dutyL() == 189, "driving");
  delay(400);  // loop() not called: timers still run
  CHECK(dutyL() == 0 && dutyR() == 0, "watchdog cut motors (%u)", dutyL());
  run(20, &js_ctrl_full_fwd);
  CHECK(!g_armed && g_stopReason == REASON_WATCHDOG, "disarmed, reason %u", g_stopReason);

  printf("== phone disconnects while driving\n");
  run(60, &js_ctrl_idle); armCleanly();
  run(400, &js_ctrl_full_fwd);
  CHECK(dutyL() == 189, "driving");
  disconnectPhone();
  CHECK(dutyL() == 0 && dutyR() == 0, "cut immediately on the BLE task");
  run(20);
  CHECK(!g_armed && g_stopReason == REASON_LINK_LOST, "disarmed, reason %u", g_stopReason);
  const size_t nTelem = TELEM->notified.size();
  run(1100);
  CHECK(NimBLEDevice::getAdvertising()->isAdvertising(), "advertising again");
  CHECK(TELEM->notified.size() == nTelem, "no telemetry while disconnected");

  printf("== reconnect: battery, sensors, persistence\n");
  connectPhone();
  run(300, &js_ctrl_idle);
  t = lastTelem();
  const uint16_t mv = (uint16_t)(t[4] | (t[5] << 8));
  CHECK(mv >= 8050 && mv <= 8070 && t[6] == 77, "battery %u mV %u %% (want ~8061, 77)", mv, t[6]);
  CHECK(s16(t, 13) == SENSOR_NONE && s16(t, 15) == SENSOR_NONE, "unused sensors = none");
  dump("battery_8v06");
  g_analogMv[PIN_BATTERY] = 0;
  run(300, &js_ctrl_idle);
  t = lastTelem();
  CHECK(t[6] == 255 && (t[1] & ST_NO_BATTERY), "no divider -> not wired");
  dump("battery_missing");
  CFG->phoneWrite(js_cfg_trim_p10);
  run(1700, &js_ctrl_idle);
  g_cfg = CONFIG_DEFAULTS;
  loadConfig();  // as after a reboot
  CHECK(g_cfg.trimPct == 10, "trim survives reboot (%d)", g_cfg.trimPct);

  printf("== waiting reminder\n");
  disconnectPhone(); Serial.log.clear(); run(10500);
  CHECK(Serial.log.find("[ble] Waiting for the phone - advertising as \"ESP32-Car\"") != std::string::npos, "reminder while waiting");
  connectPhone(); run(100, &js_ctrl_idle);

  printf("== serial commands\n");
  Serial.log.clear();
  for (const char* c : {"i\n", "c\n", "h\n"}) { for (const char* p = c; *p; p++) Serial.in.push_back(*p); run(5, &js_ctrl_idle); }
  CHECK(Serial.log.find("Phone connected: interval 15.00 ms") != std::string::npos, "status shows interval");
  CHECK(Serial.log.find("Battery: not wired") != std::string::npos, "status shows battery");

  fclose(g_telemDump);
  printf("\n%d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
