// Host stand-in for the ESP32 core's BluetoothSerial (only the calls the car uses).
#pragma once
#include "Arduino.h"
#define CONFIG_BT_ENABLED 1
#define CONFIG_BLUEDROID_ENABLED 1
class BluetoothSerial {
 public:
  std::string name;
  bool client = false;            // test: a phone is connected
  std::deque<uint8_t> rx;         // test: bytes from the phone
  std::vector<uint8_t> tx;        // test: bytes to the phone
  bool begin(const char* n, bool isMaster = false) { (void)isMaster; name = n; return true; }
  bool hasClient() const { return client; }
  int available() { return (int)rx.size(); }
  int read() { if (rx.empty()) return -1; uint8_t c = rx.front(); rx.pop_front(); return c; }
  size_t write(uint8_t c) { tx.push_back(c); return 1; }
  size_t write(const uint8_t* b, size_t n) { tx.insert(tx.end(), b, b + n); return n; }
};
