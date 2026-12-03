/*
  BLE_App_Car_NimBLE.ino  -  ESP32 Universal Remote, step 2c: drive the car from a phone app
  -----------------------------------------------------------------------------------------
  Same two-motor car as step 2 (L298N, tank steering, same pins), but the
  controller is a phone. The ESP32 is a Bluetooth Low Energy peripheral called
  "ESP32-Car"; the app (app/index.html, opened in Chrome on Android) connects
  to it. The app sends analog joystick values 50 times a second and shows the
  car's status 10 times a second: armed / failsafe, battery, signal strength,
  latency, wheel output and up to three sensor readings. Speed limit, trim
  (balance) and the other car settings are changed from the app and saved in
  the ESP32's flash.

  Board  : Tools > Board > esp32 > "ESP32 Dev Module"   (Espressif package)
           NOT "ESP32 + Bluepad32 Arduino": that board owns the radio for the
           X10 sketches. Going between the gamepad car (step 2) and the app
           car (this sketch) means flashing the other sketch.
  Library: NimBLE-Arduino by h2zero, version 2.x (Library Manager) - the
           same library as BLE_Scan_NimBLE.
  Serial : 115200 baud. Optional: the car runs without a PC.

  Driving (in the app)
    Hold ARM for 0.5 s to arm (sticks centred). Tap it again to disarm.
    STOP brakes and disarms.
    Modes: dual sticks (left = throttle, right = steer), single stick, tank.
    Trim: if the car drifts LEFT on a straight line, press trim RIGHT (+).
          + slows the right wheel, - slows the left wheel. Saved on the car.

  Safety (any one of these stops the car)
    1. BLE link-loss timeout of 1 s, asked of the phone when it connects.
    2. Data watchdog. The app sends 50 packets/s even when the sticks are
       still. None for FAILSAFE (300 ms default, app setting) -> brake, then
       hold at 0; driving resumes only after the sticks are centred.
       None for 2 s -> disarm.
    3. Phone disconnects -> motors cut at once on the BLE task, then disarm.
    4. Motor watchdog timer: loop() stalls for 0.3 s -> motors cut.
    5. Disarmed at boot and on every connect. Arming needs a fresh ARM press
       with both sticks centred. Changing a motor direction in the settings
       disarms. Leaving the app (screen off, another app) stops the packets,
       so 2. stops the car.

  Wiring  L298N -> ESP32 DevKit V1 (same as step 2)
    ENA 32  IN1 33  IN2 25  (left motor)    ENB 13  IN3 26  IN4 27  (right motor)
    LED 2: slow blink = waiting for the phone, off = connected, on = armed,
           fast blink = failsafe.
  Battery voltage (optional, for the battery % in the app)
    battery+ -> 100k -> GPIO 34 -> 33k -> GND     (2S Li-ion pack, max 8.4 V)
    3S pack (12.6 V): use 100k / 22k, set BATT_R_BOTTOM 22000 and BATT_CELLS 3.
  Sensors (optional): see "sensors" below. Unused slots show "-" in the app.

  Serial commands:  i status   c car settings   t motor test   r reset settings   h help

  Bluetooth protocol (little-endian), service UUID_SERVICE below
    CONTROL   phone -> car   write without response   8 bytes   ~50 Hz
      [0] 0xA5   [1] sequence   [2] flags   [3..4] int16 A   [5..6] int16 B   [7] aux (spare)
      flags: bit0 ARM switch, bit1 STOP, bit2 TANK
      A, B are -1000..1000. Normal: A = throttle (+ forward), B = steer (+ right).
                            Tank:   A = left wheel, B = right wheel.
    TELEMETRY car -> phone   notify   20 bytes   10 Hz      (layout: sendTelemetry())
    CONFIG    read / write   8 bytes, saved in flash        (layout: configToBytes())
*/

#include <NimBLEDevice.h>
#include <Preferences.h>
#include <esp_arduino_version.h>
#include <esp_timer.h>
#include <math.h>
#include <string.h>
#include <ctype.h>

// Stop the build on the Bluepad32 board package instead of crash-looping at boot.
#if defined(CONFIG_BLUEPAD32_PLATFORM_CUSTOM) || defined(CONFIG_BLUEPAD32_PLATFORM_ARDUINO) || defined(CONFIG_BT_CONTROLLER_ONLY)
#error "This is the phone-app car sketch (NimBLE). Select Tools > Board > esp32 > ESP32 Dev Module, not the Bluepad32 board."
#endif

// ------------------------------------------------------------------ Bluetooth
static const char* DEVICE_NAME = "ESP32-Car";  // full name, shown in the app's Connect list
static const char* SHORT_NAME  = "ESP32-C";    // fits in the main advert beside the 128-bit service UUID
#define UUID_SERVICE   "7e1a0001-3c5d-4b8e-9f21-6a4c2d8e1b70"
#define UUID_CONTROL   "7e1a0002-3c5d-4b8e-9f21-6a4c2d8e1b70"
#define UUID_TELEMETRY "7e1a0003-3c5d-4b8e-9f21-6a4c2d8e1b70"
#define UUID_CONFIG    "7e1a0004-3c5d-4b8e-9f21-6a4c2d8e1b70"

static const uint16_t CONN_INTERVAL_MIN = 6;    // 7.5 ms (units of 1.25 ms), asked of the phone
static const uint16_t CONN_INTERVAL_MAX = 12;   // 15 ms
static const uint16_t CONN_TIMEOUT_10MS = 100;  // 1 s: the link counts as lost after this
static const uint32_t TELEMETRY_MS      = 100;  // status to the app, 10 times a second
static const uint16_t ADV_INTERVAL_MIN  = 32;   // advertise every 20-40 ms (units of 0.625 ms):
static const uint16_t ADV_INTERVAL_MAX  = 64;   //   phones find the car within a second

// --------------------------------------------------------------- car settings
// L298N pins. Left motor = ENA / IN1 / IN2, right motor = ENB / IN3 / IN4.
static const uint8_t  PIN_ENA = 32, PIN_IN1 = 33, PIN_IN2 = 25;
static const uint8_t  PIN_ENB = 13, PIN_IN3 = 26, PIN_IN4 = 27;
static const uint8_t  PIN_LED = 2;

static const uint32_t PWM_FREQ_HZ       = 1000;  // the L298N works best at low PWM frequencies
static const uint8_t  PWM_BITS          = 8;     // duty 0..255
static const uint32_t PWM_MAX           = (1u << PWM_BITS) - 1;
static const int      STICK_CENTRED     = 60;    // of 1000: at or below this a stick counts as centred
static const uint32_t REARM_AFTER_MS    = 2000;  // no app data this long -> disarm
static const uint32_t BRAKE_MS          = 300;   // active brake after any safety stop
static const uint32_t MOTOR_WATCHDOG_MS = 300;   // cut the motors if loop() stalls this long
static const uint32_t SAVE_DELAY_MS     = 1500;  // write settings to flash this long after the last change

// Settings changed from the app and saved in flash. All fields are bytes, so
// the struct has no padding and can be compared with memcmp().
struct CarConfig {
  uint8_t maxSpeedPct;   // 10..100  speed limit, %
  int8_t  trimPct;       // -30..30  balance, %: + slows the RIGHT wheel, - slows the LEFT wheel
  uint8_t turnPct;       // 20..100  how hard full steer turns
  uint8_t minDuty;       // 0..200   PWM duty where the motors start to turn
  uint8_t rampMs10;      // 0..100   0 -> full speed in this many x10 ms (0 = no ramp)
  uint8_t flags;         // bit0 invert left motor, bit1 invert right motor
  uint8_t failsafeMs10;  // 10..100  no app data for this many x10 ms -> brake
};
static const CarConfig CONFIG_DEFAULTS = {
  60,  // maxSpeedPct
  0,   // trimPct
  70,  // turnPct
  90,  // minDuty  (below this the motors only hum; raise it if they stall)
  25,  // rampMs10 (250 ms)
  0,   // flags
  30,  // failsafeMs10 (300 ms = 15 missed packets)
};

// ------------------------------------------------------------------- battery
static const int   PIN_BATTERY      = 34;         // ADC1 pin (input only); -1 = not wired
static const float BATT_R_TOP       = 100000.0f;  // battery+ -> R_TOP -> pin
static const float BATT_R_BOTTOM    = 33000.0f;   // pin -> R_BOTTOM -> GND
static const int   BATT_CELLS       = 2;          // Li-ion / LiPo cells in series
static const float BATT_CALIBRATION = 1.000f;     // (multimeter volts) / (volts shown in the app)

// ------------------------------------------------------------------- sensors
// Three slots, shown in the app as tiles (names and units are set in the app).
// -1 = not fitted: the app shows "-". Replace readSensors() with your own code
// if you fit something else; send whole numbers that fit in -32767..32766.
static const int PIN_US_TRIG = -1;  // slot 1: HC-SR04 ultrasonic distance in cm, e.g. TRIG 18
static const int PIN_US_ECHO = -1;  //         ECHO e.g. 19, through a 5 V -> 3.3 V divider (1k / 2k)
static const int PIN_SENSOR2 = -1;  // slot 2: analog input in mV. ADC1 pins only: 35, 36, 39
static const int PIN_SENSOR3 = -1;  // slot 3: analog input in mV

// ------------------------------------------------------------------ protocol
static const uint8_t CTRL_MAGIC  = 0xA5;
static const uint8_t TELEM_MAGIC = 0x5A;
static const uint8_t CFG_VERSION = 1;
static const uint8_t CFG_RESET   = 0xFE;  // a 1-byte CONFIG write of 0xFE restores the defaults

static const uint8_t CTRL_ARM  = 0x01;
static const uint8_t CTRL_STOP = 0x02;
static const uint8_t CTRL_TANK = 0x04;

static const uint8_t ST_ARMED       = 0x01;
static const uint8_t ST_FAILSAFE    = 0x02;
static const uint8_t ST_CENTRE      = 0x04;  // waiting for the sticks to be centred
static const uint8_t ST_BRAKING     = 0x08;
static const uint8_t ST_ARM_REFUSED = 0x10;  // last ARM press refused: sticks not centred
static const uint8_t ST_NO_BATTERY  = 0x20;  // battery sensing not wired
static const uint8_t ST_TANK        = 0x40;

static const uint8_t CFG_INVERT_LEFT  = 0x01;
static const uint8_t CFG_INVERT_RIGHT = 0x02;

static const int16_t SENSOR_NONE = 32767;
static const int8_t  WHEEL_BRAKE = -128;     // telemetry wheel value while braking

enum StopReason : uint8_t {
  REASON_NONE = 0,
  REASON_STOP_BUTTON,  // 1 STOP pressed in the app
  REASON_APP_OFF,      // 2 disarmed in the app
  REASON_NO_DATA,      // 3 no data from the app for 2 s
  REASON_WATCHDOG,     // 4 loop() stalled, motor watchdog cut the motors
  REASON_LINK_LOST,    // 5 phone disconnected while armed
  REASON_BOOT,         // 6 car just started
  REASON_SETTINGS,     // 7 motor direction changed in the settings
};

// ------------------------------------------------------------------- types
struct CarMotor {
  uint8_t  en, in1, in2;
  uint8_t  channel;    // LEDC channel (Arduino core 2.x)
  uint8_t  invertBit;  // CFG_INVERT_LEFT / CFG_INVERT_RIGHT
  float    current;    // output after ramping, -1..1
  uint32_t duty;       // PWM duty actually written to EN (0..PWM_MAX)
  int8_t   dir;        // +1 FWD, -1 REV, 0 coast, 2 brake (as commanded, before inverting)
};

struct ControlPacket {
  uint8_t seq, flags, aux;
  int16_t a, b;
};

// NOTE: keep every type (struct / enum) above the first function in this file.
// The Arduino IDE inserts function prototypes just before the first function;
// a type defined below that point breaks the build.

// ------------------------------------------------------------------- state
static CarConfig g_cfg = CONFIG_DEFAULTS;
static CarMotor  g_left  = {PIN_ENA, PIN_IN1, PIN_IN2, 0, CFG_INVERT_LEFT, 0.0f, 0, 0};
static CarMotor  g_right = {PIN_ENB, PIN_IN3, PIN_IN4, 1, CFG_INVERT_RIGHT, 0.0f, 0, 0};

static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;

// written on the BLE task, read in loop()
static ControlPacket     g_rxPacket;
static volatile bool     g_rxFresh          = false;
static volatile uint32_t g_rxCount          = 0;
static volatile uint32_t g_badPackets       = 0;
static CarConfig         g_cfgIncoming;
static volatile bool     g_cfgIncomingFresh = false;
static volatile bool     g_cfgResetRequest  = false;
static volatile bool     g_linkUp           = false;
static volatile bool     g_evConnected      = false;
static volatile bool     g_evDisconnected   = false;
static volatile uint16_t g_connHandle       = 0xFFFF;
static volatile int      g_disconnectReason = 0;
static volatile uint16_t g_mtu              = 23;

// safety flags shared with the BLE task and the watchdog timer
static volatile bool     g_cutRequest   = false;  // BLE task saw a disconnect
static volatile bool     g_motorsActive = false;  // any EN pin has duty > 0
static volatile uint32_t g_motorKickMs  = 0;      // last time loop() updated the motors
static volatile bool     g_wdTripped    = false;  // watchdog cut the motors

// loop() only
static ControlPacket g_ctl         = {0, 0, 0, 0, 0};  // latest packet from the app
static bool          g_prevArmFlag = true;   // ARM must be seen OFF before it can arm
static bool          g_armed       = false;
static bool          g_failsafe    = false;
static bool          g_needNeutral = false;  // after a failsafe: wait for centred sticks
static uint8_t       g_stopReason  = REASON_BOOT;
static uint32_t      g_armRefusedUntilMs = 0;
static float         g_targetL = 0.0f, g_targetR = 0.0f;
static uint32_t      g_lastDataMs  = 0;
static uint32_t      g_lastStepMs  = 0;
static uint32_t      g_brakeUntilMs = 0;
static uint32_t      g_rateSampleMs = 0, g_rateSampleCount = 0, g_rxRate = 0;
static int8_t        g_rssi        = 0;       // dBm as the car hears the phone, 0 = unknown
static uint32_t      g_lastRssiMs  = 0;
static uint32_t      g_lastTelemetryMs = 0;
static uint32_t      g_lastAdvCheckMs  = 0;
static uint32_t      g_lastWaitMsgMs   = 0;
static bool          g_advOk           = false;  // advertising started without an error
static uint8_t       g_cfgRev      = 0;       // +1 on every settings change (the app re-reads them)
static uint32_t      g_cfgSaveAtMs = 0;       // 0 = nothing to save
static uint16_t      g_battMv      = 0;
static uint8_t       g_battPct     = 255;     // 255 = unknown
static float         g_battFiltV   = 0.0f;
static uint32_t      g_lastBattMs  = 0;
static int16_t       g_sensor[3]   = {SENSOR_NONE, SENSOR_NONE, SENSOR_NONE};
static uint32_t      g_lastSensorMs = 0, g_usLastOkMs = 0;
static volatile uint32_t g_echoRiseUs = 0, g_echoWidthUs = 0;
static volatile bool     g_echoNew    = false;
static uint32_t      g_lastCarPrintMs = 0;
static uint32_t      g_printedDutyL = 0, g_printedDutyR = 0;
static int8_t        g_printedDirL = 0, g_printedDirR = 0;
static uint32_t      g_lastLedMs = 0;
static bool          g_ledOn = false;

static NimBLEServer*         g_server       = nullptr;
static NimBLECharacteristic* g_telemetryChr = nullptr;
static NimBLECharacteristic* g_configChr    = nullptr;
static Preferences           g_prefs;

// ------------------------------------------------------------------- helpers
static inline void put16(uint8_t* p, uint16_t v) {
  p[0] = (uint8_t)(v & 0xFF);
  p[1] = (uint8_t)(v >> 8);
}
static inline int16_t get16(const uint8_t* p) { return (int16_t)(p[0] | (p[1] << 8)); }
static int clampInt(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

// -------------------------------------------------------------- car settings
static void clampConfig(CarConfig& c) {
  c.maxSpeedPct  = (uint8_t)clampInt(c.maxSpeedPct, 10, 100);
  c.trimPct      = (int8_t)clampInt(c.trimPct, -30, 30);
  c.turnPct      = (uint8_t)clampInt(c.turnPct, 20, 100);
  c.minDuty      = (uint8_t)clampInt(c.minDuty, 0, 200);
  c.rampMs10     = (uint8_t)clampInt(c.rampMs10, 0, 100);
  c.flags       &= (uint8_t)(CFG_INVERT_LEFT | CFG_INVERT_RIGHT);
  c.failsafeMs10 = (uint8_t)clampInt(c.failsafeMs10, 10, 100);
}

// CONFIG characteristic, 8 bytes:
//   [0] version (1)   [1] speed limit %   [2] trim % (int8)   [3] turn %
//   [4] min PWM duty  [5] ramp (x10 ms)   [6] flags           [7] failsafe (x10 ms)
static void configToBytes(const CarConfig& c, uint8_t* out) {
  out[0] = CFG_VERSION;
  out[1] = c.maxSpeedPct;
  out[2] = (uint8_t)c.trimPct;
  out[3] = c.turnPct;
  out[4] = c.minDuty;
  out[5] = c.rampMs10;
  out[6] = c.flags;
  out[7] = c.failsafeMs10;
}

static void bytesToConfig(const uint8_t* in, CarConfig& c) {
  c.maxSpeedPct  = in[1];
  c.trimPct      = (int8_t)in[2];
  c.turnPct      = in[3];
  c.minDuty      = in[4];
  c.rampMs10     = in[5];
  c.flags        = in[6];
  c.failsafeMs10 = in[7];
}

static void loadConfig() {
  g_cfg = CONFIG_DEFAULTS;
  if (g_prefs.begin("bleCar", false)) {
    uint8_t b[8];
    if (g_prefs.isKey("cfg") && g_prefs.getBytes("cfg", b, sizeof(b)) == sizeof(b) && b[0] == CFG_VERSION) {
      bytesToConfig(b, g_cfg);
    }
    g_prefs.end();
  }
  clampConfig(g_cfg);
}

static void saveConfig() {
  uint8_t b[8];
  configToBytes(g_cfg, b);
  if (g_prefs.begin("bleCar", false)) {
    g_prefs.putBytes("cfg", b, sizeof(b));
    g_prefs.end();
  }
}

static void publishConfig() {  // what the app reads from the CONFIG characteristic
  if (!g_configChr) return;
  uint8_t b[8];
  configToBytes(g_cfg, b);
  g_configChr->setValue(b, sizeof(b));
}

static void printConfig() {
  Serial.printf("[cfg] speed limit %u %%, trim %+d %%, turn %u %%, min PWM %u, ramp %u ms, failsafe %u ms%s%s\n",
                g_cfg.maxSpeedPct, g_cfg.trimPct, g_cfg.turnPct, g_cfg.minDuty, g_cfg.rampMs10 * 10u,
                g_cfg.failsafeMs10 * 10u, (g_cfg.flags & CFG_INVERT_LEFT) ? ", left inverted" : "",
                (g_cfg.flags & CFG_INVERT_RIGHT) ? ", right inverted" : "");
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
  const float wheelCmd = cmd;  // direction as commanded (before inverting)
  if (g_cfg.flags & m.invertBit) cmd = -cmd;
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
  // Map 0..1 onto minDuty..PWM_MAX so small inputs still move the car.
  const uint32_t minDuty = g_cfg.minDuty;
  uint32_t duty = minDuty + (uint32_t)(fminf(mag, 1.0f) * (float)(PWM_MAX - minDuty) + 0.5f);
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

// Hardware-only cut (EN off, IN low). Safe to call from the BLE task or the
// watchdog timer; loop() does the bookkeeping afterwards.
static void cutMotorsRaw() {
  pwmWrite(g_left, 0);
  pwmWrite(g_right, 0);
  digitalWrite(g_left.in1, LOW);
  digitalWrite(g_left.in2, LOW);
  digitalWrite(g_right.in1, LOW);
  digitalWrite(g_right.in2, LOW);
  g_motorsActive = false;
}

// Stop with a short active brake (BRAKE_MS), then coast. Used by all stops.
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

static float rampToward(float current, float target, float maxStep) {
  if (target > current + maxStep) return current + maxStep;
  if (target < current - maxStep) return current - maxStep;
  return target;
}

// ------------------------------------------------------------ BLE callbacks
// These run on the NimBLE host task. They only copy data and set flags;
// loop() does the rest (except the immediate motor cut on disconnect).
class ServerCallbacks : public NimBLEServerCallbacks {
 public:
  void onConnect(NimBLEServer* server, NimBLEConnInfo& info) override {
    g_connHandle = info.getConnHandle();
    // Ask for a short connection interval (low latency) and a 1 s link-loss timeout.
    server->updateConnParams(info.getConnHandle(), CONN_INTERVAL_MIN, CONN_INTERVAL_MAX, 0, CONN_TIMEOUT_10MS);
    g_linkUp = true;
    g_evConnected = true;
  }
  void onDisconnect(NimBLEServer* server, NimBLEConnInfo& info, int reason) override {
    (void)server;
    (void)info;
    cutMotorsRaw();       // safety layer 3: stop the wheels right now, on the BLE task
    g_cutRequest = true;  // loop() then brakes and disarms
    g_linkUp = false;
    g_connHandle = 0xFFFF;
    g_disconnectReason = reason;
    g_evDisconnected = true;
  }
  void onMTUChange(uint16_t mtu, NimBLEConnInfo& info) override {
    (void)info;
    g_mtu = mtu;
  }
};

class ControlCallbacks : public NimBLECharacteristicCallbacks {
 public:
  void onWrite(NimBLECharacteristic* chr, NimBLEConnInfo& info) override {
    (void)info;
    NimBLEAttValue v = chr->getValue();
    const uint8_t* p = v.data();
    if (v.size() < 8 || p[0] != CTRL_MAGIC) {
      g_badPackets = g_badPackets + 1;
      return;
    }
    ControlPacket k;
    k.seq   = p[1];
    k.flags = p[2];
    k.a     = get16(p + 3);
    k.b     = get16(p + 5);
    k.aux   = p[7];
    portENTER_CRITICAL(&g_mux);
    g_rxPacket = k;
    g_rxFresh = true;
    portEXIT_CRITICAL(&g_mux);
    g_rxCount = g_rxCount + 1;
  }
};

class ConfigCallbacks : public NimBLECharacteristicCallbacks {
 public:
  void onWrite(NimBLECharacteristic* chr, NimBLEConnInfo& info) override {
    (void)info;
    NimBLEAttValue v = chr->getValue();
    const uint8_t* p = v.data();
    if (v.size() >= 1 && p[0] == CFG_RESET) {
      g_cfgResetRequest = true;
      g_cfgIncomingFresh = true;
      return;
    }
    if (v.size() < 8 || p[0] != CFG_VERSION) return;
    CarConfig c;
    bytesToConfig(p, c);
    portENTER_CRITICAL(&g_mux);
    g_cfgIncoming = c;
    g_cfgIncomingFresh = true;
    portEXIT_CRITICAL(&g_mux);
  }
};

static ServerCallbacks  g_serverCallbacks;
static ControlCallbacks g_controlCallbacks;
static ConfigCallbacks  g_configCallbacks;

static void setupBle() {
  NimBLEDevice::init(DEVICE_NAME);
  NimBLEDevice::setPower(9);  // +9 dBm, the ESP32 maximum: best range

  g_server = NimBLEDevice::createServer();
  g_server->setCallbacks(&g_serverCallbacks, false);

  NimBLEService* svc = g_server->createService(UUID_SERVICE);
  NimBLECharacteristic* control =
      svc->createCharacteristic(UUID_CONTROL, NIMBLE_PROPERTY::WRITE_NR | NIMBLE_PROPERTY::WRITE);
  control->setCallbacks(&g_controlCallbacks);
  g_telemetryChr = svc->createCharacteristic(UUID_TELEMETRY, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  g_configChr = svc->createCharacteristic(UUID_CONFIG, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::WRITE);
  g_configChr->setCallbacks(&g_configCallbacks);
  publishConfig();
  svc->start();

  // Advertising. The main advert (max 31 bytes) is what every scanner sees, so
  // it carries the service UUID (the app filters on it) AND a name:
  //   flags 3 + 128-bit UUID 18 + short name "ESP32-C" 9 = 30 bytes.
  // The scan response, sent when a phone asks for more, has the full name.
  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  adv->setConnectableMode(BLE_GAP_CONN_MODE_UND);   // any phone may connect
  adv->setDiscoverableMode(BLE_GAP_DISC_MODE_GEN);  // visible to scans at all times
  adv->setMinInterval(ADV_INTERVAL_MIN);
  adv->setMaxInterval(ADV_INTERVAL_MAX);
  NimBLEAdvertisementData advData;
  advData.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
  advData.addServiceUUID(NimBLEUUID(UUID_SERVICE));
  advData.setName(SHORT_NAME, false);  // "shortened local name"
  NimBLEAdvertisementData scanData;
  scanData.setName(DEVICE_NAME);       // "complete local name"
  adv->enableScanResponse(true);
  const bool dataOk = adv->setAdvertisementData(advData) && adv->setScanResponseData(scanData);
  g_advOk = dataOk && adv->start();
  if (g_advOk) {
    Serial.printf("[ble] Advertising as \"%s\", address %s\n", DEVICE_NAME,
                  NimBLEDevice::getAddress().toString().c_str());
  } else {
    Serial.printf("[ble] ERROR: advertising did not start (%s). Retrying every second.\n",
                  dataOk ? "start failed" : "advert data rejected");
  }
}

// ---------------------------------------------------------------- car logic
static bool sticksCentred() {
  return abs((int)g_ctl.a) <= STICK_CENTRED && abs((int)g_ctl.b) <= STICK_CENTRED;
}

// Turns the latest app packet into wheel targets (-1..1).
static void computeTargets() {
  const float a = (float)clampInt(g_ctl.a, -1000, 1000) / 1000.0f;
  const float b = (float)clampInt(g_ctl.b, -1000, 1000) / 1000.0f;
  float l, r;
  if (g_ctl.flags & CTRL_TANK) {  // tank: one stick per wheel
    l = a;
    r = b;
  } else {                        // arcade mixing, as step 2
    const float steer = b * (float)g_cfg.turnPct / 100.0f;
    l = a + steer;                // steer right -> left wheel faster -> car turns right
    r = a - steer;
    const float biggest = fmaxf(fabsf(l), fabsf(r));
    if (biggest > 1.0f) {         // keep the turn ratio when saturated
      l /= biggest;
      r /= biggest;
    }
  }
  // Trim (balance): scale one wheel down, so it never moves the car when stopped.
  const float trim = (float)g_cfg.trimPct / 100.0f;
  if (trim > 0.0f) r *= 1.0f - trim;  // + slows the right wheel (fixes a drift to the left)
  else             l *= 1.0f + trim;  // - slows the left wheel  (fixes a drift to the right)
  const float limit = (float)g_cfg.maxSpeedPct / 100.0f;
  g_targetL = l * limit;
  g_targetR = r * limit;
}

static const char* reasonText(uint8_t r) {
  switch (r) {
    case REASON_STOP_BUTTON: return "STOP pressed in the app";
    case REASON_APP_OFF:     return "disarmed in the app";
    case REASON_NO_DATA:     return "no data from the app for 2 s";
    case REASON_WATCHDOG:    return "motor watchdog: control loop stalled";
    case REASON_LINK_LOST:   return "phone disconnected";
    case REASON_SETTINGS:    return "motor direction changed";
    default:                 return "-";
  }
}

static void disarm(uint8_t reason) {
  brakeStop();
  const bool wasArmed = g_armed;
  g_armed = false;
  g_failsafe = false;
  g_needNeutral = false;
  g_prevArmFlag = true;  // a fresh ARM press is needed
  if (wasArmed) {
    g_stopReason = reason;
    Serial.printf("[car] STOPPED and disarmed (%s).\n", reasonText(reason));
  }
}

static void arm() {
  if (g_armed) return;
  if (!sticksCentred()) {
    g_armRefusedUntilMs = millis() + 1500;
    Serial.println("[car] Not armed: centre both sticks, then ARM again.");
    return;
  }
  g_armed = true;
  g_failsafe = false;
  g_needNeutral = false;
  g_stopReason = REASON_NONE;
  g_lastDataMs = millis();
  Serial.printf("[car] ARMED from the app. Limit %u %%, trim %+d %%.\n", g_cfg.maxSpeedPct, g_cfg.trimPct);
}

// Newest packet from the app: arm / stop edges, then wheel targets.
static void consumeControl() {
  if (!g_rxFresh) return;
  ControlPacket k;
  portENTER_CRITICAL(&g_mux);
  k = g_rxPacket;
  g_rxFresh = false;
  portEXIT_CRITICAL(&g_mux);

  g_ctl = k;
  g_lastDataMs = millis();
  const bool armFlag = (k.flags & CTRL_ARM) != 0;
  if (k.flags & CTRL_STOP) {
    if (g_armed) disarm(REASON_STOP_BUTTON);
  } else if (armFlag && !g_prevArmFlag) {
    arm();  // rising edge only: a stale ARM after a safety stop does not re-arm
  } else if (!armFlag && g_armed) {
    disarm(REASON_APP_OFF);
  }
  g_prevArmFlag = armFlag;
  computeTargets();
}

static void applyIncomingConfig() {
  if (!g_cfgIncomingFresh) return;
  CarConfig c;
  bool reset;
  portENTER_CRITICAL(&g_mux);
  c = g_cfgIncoming;
  reset = g_cfgResetRequest;
  g_cfgResetRequest = false;
  g_cfgIncomingFresh = false;
  portEXIT_CRITICAL(&g_mux);

  if (reset) c = CONFIG_DEFAULTS;
  clampConfig(c);
  const uint8_t invertMask = CFG_INVERT_LEFT | CFG_INVERT_RIGHT;
  if (g_armed && ((c.flags ^ g_cfg.flags) & invertMask)) disarm(REASON_SETTINGS);
  const bool changed = memcmp(&c, &g_cfg, sizeof(c)) != 0;
  g_cfg = c;
  publishConfig();  // also replaces any out-of-range value the app wrote
  if (changed) {
    g_cfgRev++;
    g_cfgSaveAtMs = millis() + SAVE_DELAY_MS;
    if (g_cfgSaveAtMs == 0) g_cfgSaveAtMs = 1;
    computeTargets();  // speed limit and trim apply at once, also while driving
    if (reset) Serial.println("[cfg] Settings reset to defaults.");
    printConfig();
  }
}

static void saveConfigIfDue() {
  if (g_cfgSaveAtMs && (int32_t)(millis() - g_cfgSaveAtMs) >= 0) {
    g_cfgSaveAtMs = 0;
    saveConfig();
    Serial.println("[cfg] Saved to flash.");
  }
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

  if (now - g_rateSampleMs >= 1000) {  // packets per second from the app
    g_rxRate = g_rxCount - g_rateSampleCount;
    g_rateSampleCount = g_rxCount;
    g_rateSampleMs = now;
  }

  // ---- safety checks (any of them stops the car)
  if (g_cutRequest) {                    // layer 3: the BLE task saw a disconnect
    g_cutRequest = false;
    disarm(REASON_LINK_LOST);
  }
  if (g_wdTripped) {                     // layer 4: the watchdog had to cut the motors
    g_wdTripped = false;
    disarm(REASON_WATCHDOG);
  }
  if (g_armed && !g_linkUp) disarm(REASON_LINK_LOST);

  const uint32_t silentMs = now - g_lastDataMs;
  if (g_armed && silentMs > REARM_AFTER_MS) disarm(REASON_NO_DATA);  // layer 2b
  const uint32_t failsafeMs = (uint32_t)g_cfg.failsafeMs10 * 10u;
  const bool fs = g_armed && silentMs > failsafeMs;
  if (fs && !g_failsafe) {               // layer 2: short gap -> brake, hold
    g_failsafe = true;
    g_needNeutral = true;
    brakeStop();
    Serial.println("[car] FAILSAFE: no data from the app - braking. Centre the sticks to drive again.");
  } else if (!fs && g_failsafe) {
    g_failsafe = false;
    Serial.println("[car] App data back. Centre the sticks to drive again.");
  }
  if (g_armed && g_needNeutral && !g_failsafe && sticksCentred()) {
    g_needNeutral = false;
    Serial.println("[car] Sticks centred - driving enabled again.");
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
    const float step = g_cfg.rampMs10 ? (float)dt / (float)(g_cfg.rampMs10 * 10u) : 2.0f;
    g_left.current  = rampToward(g_left.current, tl, step);
    g_right.current = rampToward(g_right.current, tr, step);
    motorOutput(g_left, g_left.current);
    motorOutput(g_right, g_right.current);
  }

  // ---- Serial status: PWM duty per wheel, at most 5 lines/s, only when it changes
  const bool changed = g_left.dir != g_printedDirL || g_right.dir != g_printedDirR ||
                       abs((int)g_left.duty - (int)g_printedDutyL) > 3 ||
                       abs((int)g_right.duty - (int)g_printedDutyR) > 3;
  if (changed && now - g_lastCarPrintMs >= 200) {
    g_lastCarPrintMs = now;
    g_printedDutyL = g_left.duty;
    g_printedDutyR = g_right.duty;
    g_printedDirL = g_left.dir;
    g_printedDirR = g_right.dir;
    Serial.printf("[car] left %s pwm %3u   right %s pwm %3u   (limit %u %%, trim %+d %%)\n",
                  dirText(g_left.dir), (unsigned)g_left.duty, dirText(g_right.dir), (unsigned)g_right.duty,
                  g_cfg.maxSpeedPct, g_cfg.trimPct);
  }
}

// ------------------------------------------------------------------- battery
// Li-ion / LiPo cell voltage -> rough state of charge (resting voltage).
static uint8_t liionPercent(float cellV) {
  static const float V[] = {3.30f, 3.45f, 3.60f, 3.68f, 3.74f, 3.79f, 3.84f, 3.90f, 3.97f, 4.06f, 4.15f, 4.20f};
  static const float P[] = {0.0f,  5.0f,  10.0f, 20.0f, 30.0f, 40.0f, 50.0f, 60.0f, 70.0f, 80.0f, 90.0f, 100.0f};
  const int n = sizeof(V) / sizeof(V[0]);
  if (cellV <= V[0]) return 0;
  if (cellV >= V[n - 1]) return 100;
  int i = 1;
  while (cellV > V[i]) i++;
  const float f = (cellV - V[i - 1]) / (V[i] - V[i - 1]);
  return (uint8_t)(P[i - 1] + f * (P[i] - P[i - 1]) + 0.5f);
}

static void updateBattery() {
  const uint32_t now = millis();
  if (now - g_lastBattMs < 100) return;
  g_lastBattMs = now;
  if (PIN_BATTERY < 0) {
    g_battMv = 0;
    g_battPct = 255;
    return;
  }
  const float pinV = (float)analogReadMilliVolts(PIN_BATTERY) / 1000.0f;
  const float packV = pinV * (BATT_R_TOP + BATT_R_BOTTOM) / BATT_R_BOTTOM * BATT_CALIBRATION;
  if (packV < 2.5f * BATT_CELLS) {  // nothing sensible on the divider: not wired (or flat)
    g_battFiltV = 0.0f;
    g_battMv = 0;
    g_battPct = 255;
    return;
  }
  // Smooth over about 1 s. Expect the value to dip while the motors pull current.
  g_battFiltV = (g_battFiltV <= 0.0f) ? packV : g_battFiltV + 0.1f * (packV - g_battFiltV);
  g_battMv = (uint16_t)(g_battFiltV * 1000.0f + 0.5f);
  g_battPct = liionPercent(g_battFiltV / (float)BATT_CELLS);
}

// ------------------------------------------------------------------- sensors
static void IRAM_ATTR onEchoEdge() {
  const uint32_t t = micros();
  if (digitalRead(PIN_US_ECHO)) {
    g_echoRiseUs = t;
  } else {
    g_echoWidthUs = t - g_echoRiseUs;
    g_echoNew = true;
  }
}

static void setupSensors() {
  if (PIN_US_TRIG >= 0 && PIN_US_ECHO >= 0) {
    pinMode(PIN_US_TRIG, OUTPUT);
    digitalWrite(PIN_US_TRIG, LOW);
    pinMode(PIN_US_ECHO, INPUT);
    attachInterrupt(digitalPinToInterrupt(PIN_US_ECHO), onEchoEdge, CHANGE);
  }
}

// Fills g_sensor[0..2]. Put your own sensors here (SENSOR_NONE = not fitted).
static void readSensors() {
  const uint32_t now = millis();
  if (now - g_lastSensorMs < 60) return;  // HC-SR04 needs about 60 ms between pings
  g_lastSensorMs = now;

  // slot 1: ultrasonic distance (cm), measured with an interrupt so loop() never waits
  if (PIN_US_TRIG >= 0 && PIN_US_ECHO >= 0) {
    if (g_echoNew) {
      g_echoNew = false;
      const uint32_t cm = g_echoWidthUs / 58u;
      if (cm >= 2 && cm <= 400) {
        g_sensor[0] = (int16_t)cm;
        g_usLastOkMs = now;
      }
    }
    if (now - g_usLastOkMs > 500) g_sensor[0] = SENSOR_NONE;  // nothing in range
    digitalWrite(PIN_US_TRIG, HIGH);  // next ping
    delayMicroseconds(10);
    digitalWrite(PIN_US_TRIG, LOW);
  } else {
    g_sensor[0] = SENSOR_NONE;
  }
  // slots 2 and 3: analog inputs (mV)
  g_sensor[1] = PIN_SENSOR2 >= 0 ? (int16_t)analogReadMilliVolts(PIN_SENSOR2) : SENSOR_NONE;
  g_sensor[2] = PIN_SENSOR3 >= 0 ? (int16_t)analogReadMilliVolts(PIN_SENSOR3) : SENSOR_NONE;
}

// ----------------------------------------------------------------- telemetry
static int8_t wheelPercent(const CarMotor& m) {
  if (m.dir == 2) return WHEEL_BRAKE;
  return (int8_t)clampInt((int)lroundf(m.current * 100.0f), -100, 100);
}

// TELEMETRY characteristic, 20 bytes (fits the default BLE packet, no MTU change needed):
//   [0] 0x5A            [1] status bits (ST_*)       [2] last control sequence received
//   [3] stop reason     [4..5] battery mV (uint16)   [6] battery % (255 = unknown)
//   [7] left wheel %    [8] right wheel % (int8, -100..100, -128 = braking)
//   [9] RSSI dBm (int8, 0 = unknown)    [10] control packets/s received
//   [11] speed limit %  [12] trim % (int8)
//   [13..14] sensor 1   [15..16] sensor 2   [17..18] sensor 3 (int16, 32767 = none)
//   [19] settings revision (changes when the settings change)
static void sendTelemetry() {
  uint8_t t[20];
  uint8_t st = 0;
  if (g_armed) st |= ST_ARMED;
  if (g_failsafe) st |= ST_FAILSAFE;
  if (g_armed && g_needNeutral) st |= ST_CENTRE;
  if (g_left.dir == 2 || g_right.dir == 2) st |= ST_BRAKING;
  if ((int32_t)(g_armRefusedUntilMs - millis()) > 0) st |= ST_ARM_REFUSED;
  if (g_battPct == 255) st |= ST_NO_BATTERY;
  if (g_ctl.flags & CTRL_TANK) st |= ST_TANK;
  t[0] = TELEM_MAGIC;
  t[1] = st;
  t[2] = g_ctl.seq;
  t[3] = g_stopReason;
  put16(t + 4, g_battMv);
  t[6] = g_battPct;
  t[7] = (uint8_t)wheelPercent(g_left);
  t[8] = (uint8_t)wheelPercent(g_right);
  t[9] = (uint8_t)g_rssi;
  t[10] = (uint8_t)(g_rxRate > 255 ? 255 : g_rxRate);
  t[11] = g_cfg.maxSpeedPct;
  t[12] = (uint8_t)g_cfg.trimPct;
  put16(t + 13, (uint16_t)g_sensor[0]);
  put16(t + 15, (uint16_t)g_sensor[1]);
  put16(t + 17, (uint16_t)g_sensor[2]);
  t[19] = g_cfgRev;
  g_telemetryChr->setValue(t, sizeof(t));
  g_telemetryChr->notify();
}

// --------------------------------------------------------------- BLE events
static void handleBleEvents() {
  const uint32_t now = millis();
  if (g_evConnected) {
    g_evConnected = false;
    g_ctl = ControlPacket{0, 0, 0, 0, 0};
    g_prevArmFlag = true;  // the app must show ARM off before it can arm
    g_lastDataMs = now;
    g_rssi = 0;
    Serial.println("\n[ble] Phone connected. Hold ARM in the app to drive.");
  }
  if (g_evDisconnected) {
    g_evDisconnected = false;
    g_ctl = ControlPacket{0, 0, 0, 0, 0};
    g_rssi = 0;
    Serial.printf("[ble] Phone disconnected (reason 0x%03X). Advertising again as \"%s\".\n",
                  (unsigned)g_disconnectReason, DEVICE_NAME);
  }
  if (g_linkUp && now - g_lastRssiMs >= 500) {  // signal strength as the car hears the phone
    g_lastRssiMs = now;
    int8_t rssi = 0;
    if (ble_gap_conn_rssi(g_connHandle, &rssi) == 0 && rssi != 127) g_rssi = rssi;
  }
  // NimBLE restarts advertising after a disconnect; this is a backstop.
  if (!g_linkUp && now - g_lastAdvCheckMs >= 1000) {
    g_lastAdvCheckMs = now;
    if (!NimBLEDevice::getAdvertising()->isAdvertising()) {
      const bool ok = NimBLEDevice::getAdvertising()->start();
      if (ok != g_advOk) {
        g_advOk = ok;
        Serial.println(ok ? "[ble] Advertising started." : "[ble] ERROR: advertising will not start.");
      }
    }
  }
  if (!g_linkUp && now - g_lastWaitMsgMs >= 10000) {  // every 10 s while waiting
    g_lastWaitMsgMs = now;
    Serial.printf("[ble] Waiting for the phone - %s as \"%s\" (%s). Open the app and tap Connect.\n",
                  NimBLEDevice::getAdvertising()->isAdvertising() ? "advertising" : "NOT advertising",
                  DEVICE_NAME, NimBLEDevice::getAddress().toString().c_str());
  }
}

// ----------------------------------------------------------------------- LED
static void updateLed() {
  const uint32_t now = millis();
  bool on;
  if (g_armed && g_failsafe)  on = (now / 100) % 2;  // fast blink: failsafe
  else if (g_armed)           on = true;             // on: armed
  else if (g_linkUp)          on = false;            // off: connected, disarmed
  else                        on = (now / 500) % 2;  // slow blink: waiting for the phone
  if (on != g_ledOn || now - g_lastLedMs > 1000) {
    g_ledOn = on;
    g_lastLedMs = now;
    digitalWrite(PIN_LED, on ? HIGH : LOW);
  }
}

// ---------------------------------------------------------------- serial
static void waitKicking(uint32_t ms) {  // delay() that keeps the motor watchdog fed
  const uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    g_motorKickMs = millis();
    delay(10);
  }
}

static void motorTest() {
  disarm(REASON_APP_OFF);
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
  Serial.println("[test] Done. A wheel turns the wrong way: tick 'Invert left/right motor' in the app settings.");
  Serial.println("[test] Left and right swapped: swap the two motor pin groups.");
}

static void printStatus() {
  if (g_linkUp) {
    struct ble_gap_conn_desc d;
    if (ble_gap_conn_find(g_connHandle, &d) == 0) {
      Serial.printf("Phone connected: interval %.2f ms, link-loss timeout %u ms, MTU %u, RSSI %d dBm\n",
                    d.conn_itvl * 1.25f, (unsigned)d.supervision_timeout * 10u, (unsigned)g_mtu, g_rssi);
    } else {
      Serial.println("Phone connected.");
    }
  } else {
    Serial.printf("Waiting for the phone: %s as \"%s\", address %s\n",
                  NimBLEDevice::getAdvertising()->isAdvertising() ? "advertising" : "NOT advertising",
                  DEVICE_NAME, NimBLEDevice::getAddress().toString().c_str());
  }
  Serial.printf("Car: %s%s%s, left %s pwm %u, right %s pwm %u, last stop: %s\n", g_armed ? "ARMED" : "disarmed",
                g_failsafe ? " (FAILSAFE)" : "", (g_armed && g_needNeutral) ? " (centre sticks)" : "",
                dirText(g_left.dir), (unsigned)g_left.duty, dirText(g_right.dir), (unsigned)g_right.duty,
                reasonText(g_stopReason));
  Serial.printf("App data: %u packets/s, last %u ms ago, bad packets %u\n", (unsigned)g_rxRate,
                (unsigned)(millis() - g_lastDataMs), (unsigned)g_badPackets);
  if (g_battPct == 255) Serial.println("Battery: not wired (see the wiring notes at the top)");
  else Serial.printf("Battery: %.2f V, %u %%\n", g_battMv / 1000.0f, g_battPct);
  printConfig();
}

static void printHelp() {
  Serial.println();
  Serial.println("Commands:");
  Serial.println("  i   status");
  Serial.println("  c   car settings (change them in the app)");
  Serial.println("  t   motor test, wheel by wheel (wheels off the ground!)");
  Serial.println("  r   reset the car settings to the defaults");
  Serial.println("  h   this help");
}

static void printBanner() {
  Serial.println();
  Serial.println("==============================================================");
  Serial.println(" ESP32 Universal Remote - step 2c: phone app car (BLE, L298N)");
  Serial.println("==============================================================");
  Serial.printf(" In the phone app tap Connect and pick \"%s\".\n", DEVICE_NAME);
  Serial.println(" It is a Bluetooth LE device: connect from the app, do NOT pair it in");
  Serial.println(" the phone's Bluetooth settings (it may not be listed there at all).");
  Serial.println(" Hold ARM to drive. STOP brakes. Trim and speed are in the app.");
  printConfig();
  printHelp();
}

static void handleCommand(char* line) {
  while (*line == ' ') line++;
  if (*line == '\0') return;
  switch (tolower((unsigned char)line[0])) {
    case 'i':
      printStatus();
      break;
    case 'c':
      printConfig();
      break;
    case 't':
      motorTest();
      break;
    case 'r':
      portENTER_CRITICAL(&g_mux);
      g_cfgResetRequest = true;
      g_cfgIncomingFresh = true;
      portEXIT_CRITICAL(&g_mux);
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
  // Motors off before anything else.
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);
  motorInit(g_left);
  motorInit(g_right);
  startMotorWatchdog();

  Serial.begin(115200);
  delay(200);

  loadConfig();
  setupSensors();
  setupBle();
  printBanner();
}

void loop() {
  readSerial();
  handleBleEvents();
  applyIncomingConfig();
  consumeControl();
  updateCar();
  updateBattery();
  readSensors();

  const uint32_t now = millis();
  if (g_linkUp && now - g_lastTelemetryMs >= TELEMETRY_MS) {
    g_lastTelemetryMs = now;
    sendTelemetry();
  }
  saveConfigIfDue();
  updateLed();
  delay(1);  // let the idle task run (keeps the task watchdog happy)
}
