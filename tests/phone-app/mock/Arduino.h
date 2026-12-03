// Host stand-in for the Arduino-ESP32 API used by the car sketch (simulated time).
#pragma once
#include "esp_arduino_version.h"
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdarg>
#include <cmath>
#include <string>
#include <deque>
#include <functional>
#include <vector>

#define HIGH 1
#define LOW 0
#define INPUT 0x01
#define OUTPUT 0x03
#define CHANGE 0x03
#define IRAM_ATTR

extern uint64_t g_simUs;
void simRunTimers();  // esp_timer callbacks due by now

inline uint32_t millis() { return (uint32_t)(g_simUs / 1000); }
inline uint32_t micros() { return (uint32_t)g_simUs; }
inline void delayMicroseconds(uint32_t us) { g_simUs += us; }
inline void delay(uint32_t ms) {
  for (uint32_t i = 0; i < ms; i++) { g_simUs += 1000; simRunTimers(); }
}

extern int g_pinMode[64], g_pinLevel[64];
extern uint32_t g_ledcDuty[64];
extern uint32_t g_analogMv[64];
inline void pinMode(uint8_t p, uint8_t m) { g_pinMode[p & 63] = m; }
inline void digitalWrite(uint8_t p, uint8_t v) { g_pinLevel[p & 63] = v; }
inline int digitalRead(uint8_t p) { return g_pinLevel[p & 63]; }
inline uint32_t analogReadMilliVolts(uint8_t p) { return g_analogMv[p & 63]; }
inline int digitalPinToInterrupt(int p) { return p; }
inline void attachInterrupt(int, void (*)(), int) {}

// LEDC, core 3.x style (pin based) and core 2.x style (channel based)
extern int g_ledcChannelPin[16];
inline bool ledcAttach(uint8_t pin, uint32_t, uint8_t) { g_ledcDuty[pin & 63] = 0; return true; }
inline void ledcSetup(uint8_t, uint32_t, uint8_t) {}
inline void ledcAttachPin(uint8_t pin, uint8_t ch) { g_ledcChannelPin[ch & 15] = pin; }
#if ESP_ARDUINO_VERSION_MAJOR >= 3
inline bool ledcWrite(uint8_t pin, uint32_t duty) { g_ledcDuty[pin & 63] = duty; return true; }
#else
inline void ledcWrite(uint8_t ch, uint32_t duty) { g_ledcDuty[g_ledcChannelPin[ch & 15] & 63] = duty; }
#endif

// FreeRTOS critical sections
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(m) ((void)(m))
#define portEXIT_CRITICAL(m) ((void)(m))

struct HostSerial {
  std::deque<char> in;
  bool quiet = false;
  std::string log;
  void begin(unsigned long) {}
  int available() { return (int)in.size(); }
  int read() { if (in.empty()) return -1; char c = in.front(); in.pop_front(); return c; }
  void out(const char* s) { log += s; if (!quiet) fputs(s, stdout); }
  int printf(const char* fmt, ...) __attribute__((format(printf, 2, 3))) {
    char buf[512]; va_list a; va_start(a, fmt); int n = vsnprintf(buf, sizeof buf, fmt, a); va_end(a);
    out(buf); return n;
  }
  void println(const char* s = "") { out(s); out("\n"); }
  void print(const char* s) { out(s); }
  size_t write(uint8_t c) { char b[2] = {(char)c, 0}; out(b); return 1; }
};
extern HostSerial Serial;
