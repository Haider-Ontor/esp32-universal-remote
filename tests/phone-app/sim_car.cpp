// Host simulation of firmware/BT_App_Car (Classic Bluetooth serial) with simulated time.
// The phone side uses packets encoded by the app's own JavaScript (gen/packets.h),
// wrapped in frames exactly as the app's ClassicLink does.
#include "Arduino.h"
#include "esp_timer.h"
#include "Preferences.h"
#include "BluetoothSerial.h"
#include <map>

uint64_t g_simUs = 0;
int g_pinMode[64], g_pinLevel[64], g_ledcChannelPin[16];
uint32_t g_ledcDuty[64], g_analogMv[64];
HostSerial Serial;
std::map<std::string, std::vector<uint8_t>> g_nvs;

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

#include "../../firmware/BT_App_Car/BT_App_Car.ino"
#include "gen/packets.h"

// ------------------------------------------------------------------ harness
static int g_fail = 0, g_pass = 0;
#define CHECK(cond, ...) do { if (cond) { g_pass++; } else { g_fail++; printf("  FAIL line %d: %s  ", __LINE__, #cond); printf(__VA_ARGS__); printf("\n"); } } while (0)

static FILE* g_telemDump;
static uint8_t g_seq = 0;

// phone -> car: [type][len][payload][xor]
static void phoneFrame(uint8_t type, const std::vector<uint8_t>& payload) {
  std::vector<uint8_t> f = {type, (uint8_t)payload.size()};
  f.insert(f.end(), payload.begin(), payload.end());
  uint8_t x = 0;
  for (auto b : f) x ^= b;
  f.push_back(x);
  for (auto b : f) SerialBT.rx.push_back(b);
}
static void ctrl(std::vector<uint8_t> pkt) {  // an app control packet (8 bytes, A5 ...)
  pkt[1] = ++g_seq;
  phoneFrame(0xA5, std::vector<uint8_t>(pkt.begin() + 1, pkt.end()));
}
static void cfgWrite(const std::vector<uint8_t>& c) {  // an app config packet (8 bytes, or [FE])
  std::vector<uint8_t> p(8, 0);
  for (size_t i = 0; i < c.size() && i < 8; i++) p[i] = c[i];
  phoneFrame(0xC5, p);
}
// car -> phone: decode every frame sent so far
struct Frames { std::vector<std::vector<uint8_t>> telem, cfg; int bad = 0; };
static Frames parseTx() {
  Frames r;
  const auto& t = SerialBT.tx;
  size_t i = 0;
  while (i + 3 <= t.size()) {
    const uint8_t type = t[i], len = t[i + 1];
    if ((type != 0x5A && type != 0xC7) || i + len + 3 > t.size()) { r.bad++; i++; continue; }
    uint8_t x = 0;
    for (size_t k = i; k < i + len + 2; k++) x ^= t[k];
    if (x != t[i + len + 2]) { r.bad++; i++; continue; }
    std::vector<uint8_t> p(t.begin() + i + 2, t.begin() + i + 2 + len);
    if (type == 0x5A) { p.insert(p.begin(), 0x5A); r.telem.push_back(p); } else r.cfg.push_back(p);
    i += len + 3;
  }
  return r;
}
static std::vector<uint8_t> lastTelem() { auto f = parseTx(); return f.telem.empty() ? std::vector<uint8_t>() : f.telem.back(); }
static std::vector<uint8_t> readCfg() { phoneFrame(0xC6, {}); loop(); loop(); auto f = parseTx(); return f.cfg.empty() ? std::vector<uint8_t>() : f.cfg.back(); }

// run loop() for `ms`, sending `pkt` every 20 ms (nullptr = phone silent)
static void run(uint32_t ms, const std::vector<uint8_t>* pkt = nullptr) {
  const uint64_t end = g_simUs + (uint64_t)ms * 1000;
  uint64_t nextPkt = g_simUs;
  while (g_simUs < end) {
    if (pkt && g_simUs >= nextPkt) { ctrl(*pkt); nextPkt += 20000; }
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
static void dump(const char* label) {
  auto t = lastTelem();
  fprintf(g_telemDump, "%s ", label);
  for (auto b : t) fprintf(g_telemDump, "%02x", b);
  fprintf(g_telemDump, "\n");
}
static int16_t s16(const std::vector<uint8_t>& t, int o) { return (int16_t)(t[o] | (t[o + 1] << 8)); }
static void connectPhone() { SerialBT.client = true; SerialBT.rx.clear(); }
static void disconnectPhone() { SerialBT.client = false; }
static void armCleanly() { run(60, &js_ctrl_idle); run(60, &js_ctrl_arm); }

int main() {
  Serial.quiet = true;
  g_telemDump = fopen("gen/telemetry.txt", "w");
  g_analogMv[PIN_BATTERY] = 2000;  // 2.000 V at the pin = 8.06 V pack with 100k/33k

  printf("== boot\n");
  setup();
  run(50);
  CHECK(SerialBT.name == "ESP32-Car", "Bluetooth name '%s'", SerialBT.name.c_str());
  CHECK(Serial.log.find("[bt] Ready as \"ESP32-Car\", address 24:6F:28:A1:B2:C3") != std::string::npos, "boot log shows name + address");
  CHECK(dutyL() == 0 && dutyR() == 0, "motors off at boot");
  CHECK(SerialBT.tx.empty(), "nothing sent before a phone connects");

  printf("== connect, settings read, stale ARM must not arm\n");
  connectPhone();
  run(20);
  auto cfg = readCfg();
  CHECK(cfg.size() == 8 && cfg[0] == 1 && cfg[1] == 60 && cfg[7] == 30, "settings read back (defaults)");
  run(200, &js_ctrl_arm);
  CHECK(!g_armed, "ARM already on at connect does not arm");
  CHECK(lastTelem().size() == 20 && parseTx().bad == 0, "telemetry frames: 20 bytes, all checksums good");
  dump("connected_disarmed");
  CHECK(lastTelem()[3] == REASON_BOOT, "reason boot");

  printf("== arm and drive straight\n");
  armCleanly();
  CHECK(g_armed, "armed on ARM rising edge with centred sticks");
  run(600, &js_ctrl_full_fwd);
  CHECK(dutyL() == 189 && dutyR() == 189, "full fwd at 60%% -> pwm %u / %u (want 189)", dutyL(), dutyR());
  CHECK(!strcmp(dirOf(PIN_ENA, PIN_IN1, PIN_IN2), "fwd") && !strcmp(dirOf(PIN_ENB, PIN_IN3, PIN_IN4), "fwd"), "both forward");
  run(1000, &js_ctrl_full_fwd);
  auto t = lastTelem();
  CHECK(t[1] & ST_ARMED, "telemetry armed bit");
  CHECK((int8_t)t[7] == 60 && (int8_t)t[8] == 60, "wheel %% %d %d", (int8_t)t[7], (int8_t)t[8]);
  CHECK(t[10] >= 48 && t[10] <= 51, "packets/s %u", t[10]);
  CHECK((uint8_t)(g_seq - t[2]) <= 5, "seq echo %u vs %u (last status is at most 100 ms old)", t[2], g_seq);
  dump("armed_full_fwd");

  printf("== stream errors: garbage, bad checksum, split frames\n");
  for (uint8_t b : {0x00, 0xFF, 0x13, 0xA5, 0x09}) SerialBT.rx.push_back(b);  // junk + a wrong length
  { std::vector<uint8_t> bad = {0xA5, 7, 1, 0, 0, 0, 0, 0, 0, 0x00}; for (auto b : bad) SerialBT.rx.push_back(b); }  // wrong XOR, STOP-less
  const uint32_t badBefore = g_badPackets;
  run(200, &js_ctrl_full_fwd);
  CHECK(g_armed && dutyL() == 189 && g_badPackets > badBefore, "junk skipped, still driving (bad %u)", (unsigned)(g_badPackets - badBefore));

  printf("== trim +10 while driving\n");
  cfgWrite(js_cfg_trim_p10);
  run(150, &js_ctrl_full_fwd);
  CHECK(dutyL() == 189 && dutyR() == 179, "trim +10 slows right: %u / %u (want 189 / 179)", dutyL(), dutyR());
  t = lastTelem();
  CHECK((int8_t)t[12] == 10 && t[19] == 1, "telemetry trim %d rev %u", (int8_t)t[12], t[19]);
  CHECK(readCfg()[2] == 10, "settings read back with trim");
  CHECK(g_nvs.empty(), "not saved yet (debounced)");
  run(1600, &js_ctrl_full_fwd);
  CHECK(g_nvs.count("bleCar/cfg") && g_nvs["bleCar/cfg"][2] == 10, "saved to flash after 1.5 s");
  cfgWrite(js_cfg_trim_n15);
  run(150, &js_ctrl_full_fwd);
  CHECK(dutyR() == 189 && dutyL() == 174, "trim -15 slows left: %u / %u (want 174 / 189)", dutyL(), dutyR());
  cfgWrite(js_cfg_trim_p10);

  printf("== forward + full right steer\n");
  run(400, &js_ctrl_fwd_right);
  CHECK(dutyL() == 189 && dutyR() == 105, "fwd-right %u / %u (want 189 / 105)", dutyL(), dutyR());
  CHECK(!strcmp(dirOf(PIN_ENB, PIN_IN3, PIN_IN4), "rev"), "right wheel reverses");
  dump("fwd_right");

  printf("== failsafe: phone silent 450 ms\n");
  run(450);
  CHECK(g_failsafe && g_armed, "failsafe, still armed");
  dump("failsafe");
  CHECK(lastTelem()[1] & ST_FAILSAFE, "telemetry failsafe bit");
  run(300, &js_ctrl_full_fwd);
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
  run(100, &js_ctrl_full_fwd);
  CHECK(!g_armed, "not armed with throttle pushed");
  CHECK(lastTelem()[1] & ST_ARM_REFUSED, "telemetry arm-refused bit");
  dump("arm_refused");

  printf("== STOP (one packet is enough)\n");
  armCleanly();
  run(400, &js_ctrl_full_fwd);
  CHECK(g_armed && dutyL() > 0, "driving");
  ctrl(js_ctrl_stop); loop();
  CHECK(!g_armed && g_stopReason == REASON_STOP_BUTTON, "STOP disarms, reason %u", g_stopReason);
  CHECK(dutyL() == 255 && !strcmp(dirOf(PIN_ENA, PIN_IN1, PIN_IN2), "brake"), "active brake");
  run(400, &js_ctrl_idle);
  CHECK(dutyL() == 0, "then coast");

  printf("== invert while armed disarms; inverted direction\n");
  armCleanly();
  run(300, &js_ctrl_full_fwd);
  cfgWrite(js_cfg_inv_left);
  run(30, &js_ctrl_full_fwd);
  CHECK(!g_armed && g_stopReason == REASON_SETTINGS, "disarmed, reason %u", g_stopReason);
  run(400, &js_ctrl_idle);
  armCleanly();
  run(400, &js_ctrl_full_fwd);
  CHECK(!strcmp(dirOf(PIN_ENA, PIN_IN1, PIN_IN2), "rev") && !strcmp(dirOf(PIN_ENB, PIN_IN3, PIN_IN4), "fwd"), "left pins inverted");

  printf("== config clamping and reset\n");
  cfgWrite(js_cfg_wild);
  run(30, &js_ctrl_idle);
  CHECK(g_cfg.maxSpeedPct == 100 && g_cfg.trimPct == -30 && g_cfg.turnPct == 20 && g_cfg.minDuty == 200 &&
        g_cfg.rampMs10 == 100 && g_cfg.failsafeMs10 == 10, "clamped");
  cfg = readCfg();
  CHECK(cfg[1] == 100 && (int8_t)cfg[2] == -30, "app reads back the clamped values");
  const uint8_t revBefore = g_cfgRev;
  cfgWrite(js_cfg_reset);
  run(30, &js_ctrl_idle);
  CHECK(memcmp(&g_cfg, &CONFIG_DEFAULTS, sizeof(CarConfig)) == 0 && g_cfgRev == (uint8_t)(revBefore + 1), "reset to defaults");

  printf("== tank mode\n");
  armCleanly();
  run(500, &js_ctrl_tank);
  CHECK(dutyL() == 189 && dutyR() == 140 && !strcmp(dirOf(PIN_ENB, PIN_IN3, PIN_IN4), "rev"), "tank %u / %u (want 189 / 140 rev)", dutyL(), dutyR());
  CHECK(lastTelem()[1] & ST_TANK, "telemetry tank bit");
  dump("tank");

  printf("== motor watchdog (loop stalls)\n");
  run(60, &js_ctrl_idle); armCleanly();
  run(400, &js_ctrl_full_fwd);
  delay(400);  // loop() not called: timers still run
  CHECK(dutyL() == 0 && dutyR() == 0, "watchdog cut motors (%u)", dutyL());
  run(20, &js_ctrl_full_fwd);
  CHECK(!g_armed && g_stopReason == REASON_WATCHDOG, "disarmed, reason %u", g_stopReason);

  printf("== phone disconnects while driving\n");
  run(60, &js_ctrl_idle); armCleanly();
  run(400, &js_ctrl_full_fwd);
  CHECK(dutyL() == 189, "driving");
  disconnectPhone();
  loop();
  CHECK(!g_armed && g_stopReason == REASON_LINK_LOST, "disarmed at once, reason %u", g_stopReason);
  run(400);
  CHECK(dutyL() == 0 && dutyR() == 0, "stopped");
  const size_t txBefore = SerialBT.tx.size();
  Serial.log.clear();
  run(10500);
  CHECK(SerialBT.tx.size() == txBefore, "nothing sent while disconnected");
  CHECK(Serial.log.find("[bt] Waiting for the phone as \"ESP32-Car\"") != std::string::npos, "waiting reminder");

  printf("== reconnect: battery, sensors, persistence\n");
  connectPhone();
  run(300, &js_ctrl_idle);
  t = lastTelem();
  const uint16_t mv = (uint16_t)(t[4] | (t[5] << 8));
  CHECK(mv >= 8050 && mv <= 8070 && t[6] == 77, "battery %u mV %u %% (want ~8061, 77)", mv, t[6]);
  CHECK(s16(t, 13) == SENSOR_NONE && s16(t, 15) == SENSOR_NONE, "unused sensors = none");
  g_analogMv[PIN_BATTERY] = 0;
  run(300, &js_ctrl_idle);
  t = lastTelem();
  CHECK(t[6] == 255 && (t[1] & ST_NO_BATTERY), "no divider -> not wired");
  dump("battery_missing");
  cfgWrite(js_cfg_trim_p10);
  run(1700, &js_ctrl_idle);
  g_cfg = CONFIG_DEFAULTS;
  loadConfig();  // as after a reboot
  CHECK(g_cfg.trimPct == 10, "trim survives reboot (%d)", g_cfg.trimPct);
  CHECK(parseTx().bad == 0, "every frame the car sent has a good checksum");

  printf("== serial commands\n");
  Serial.log.clear();
  for (const char* c : {"i\n", "c\n", "h\n"}) { for (const char* p = c; *p; p++) Serial.in.push_back(*p); run(5, &js_ctrl_idle); }
  CHECK(Serial.log.find("Phone connected over Classic Bluetooth") != std::string::npos, "status shows the link");
  CHECK(Serial.log.find("Battery: not wired") != std::string::npos, "status shows battery");

  printf("== PC simulator link\n");
  auto say = [](const char* text) { for (const char* p = text; *p; p++) Serial.in.push_back(*p); };
  Serial.log.clear();
  say("sim 1\n");
  run(60, &js_ctrl_idle);
  CHECK(Serial.log.find("[sim] stream ON") != std::string::npos && Serial.log.find("@M,") != std::string::npos, "stream on");
  run(60, &js_ctrl_idle); armCleanly();
  run(600, &js_ctrl_fwd_right);
  {
    const size_t at = Serial.log.rfind("@M,");
    long ms = 0, l = 0, r = 0; unsigned f = 0;
    sscanf(Serial.log.c_str() + at, "@M,%ld,%ld,%ld,%u", &ms, &l, &r, &f);
    CHECK(l == 600 && r == -90 && (f & 1) && (f & 8), "stream line: left %ld right %ld flags %u (want 600 -90, armed+phone)", l, r, f);
  }
  say("@B,7400\n"); say("@D,42\n");
  run(300, &js_ctrl_fwd_right);
  t = lastTelem();
  CHECK((t[4] | (t[5] << 8)) == 7400 && t[6] == 23 && s16(t, 13) == 42, "simulated battery %u mV %u %%, sonar %d cm reach the app",
        (unsigned)(t[4] | (t[5] << 8)), t[6], s16(t, 13));
  run(2300, &js_ctrl_fwd_right);
  t = lastTelem();
  CHECK(t[6] == 255 && s16(t, 13) == SENSOR_NONE, "simulated values expire after 2 s");
  say("sim 0\n"); run(30, &js_ctrl_idle); Serial.log.clear(); run(100, &js_ctrl_idle);
  CHECK(Serial.log.find("@M,") == std::string::npos, "stream off");

  fclose(g_telemDump);
  printf("\n%d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
