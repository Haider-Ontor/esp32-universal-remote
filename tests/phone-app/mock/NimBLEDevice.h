// Host stand-in for the NimBLE-Arduino 2.x server API used by the car sketch.
// Signatures follow NimBLE-Arduino 2.x as documented; this checks the sketch's
// own C++, not the real library.
#pragma once
#include <cstdint>
#include <string>
#include <vector>
#include <map>
#include <memory>

#define BLE_HS_ADV_F_DISC_GEN 0x02
#define BLE_HS_ADV_F_BREDR_UNSUP 0x04
#define BLE_GAP_CONN_MODE_UND 2
#define BLE_GAP_DISC_MODE_GEN 2

struct ble_gap_conn_desc {
  uint16_t conn_itvl;
  uint16_t conn_latency;
  uint16_t supervision_timeout;
};
int ble_gap_conn_rssi(uint16_t conn_handle, int8_t* out_rssi);
int ble_gap_conn_find(uint16_t handle, struct ble_gap_conn_desc* out_desc);

namespace NIMBLE_PROPERTY {
enum : uint32_t { READ = 0x0002, WRITE_NR = 0x0004, WRITE = 0x0008, NOTIFY = 0x0010 };
}

class NimBLEUUID {
 public:
  std::string s;
  NimBLEUUID(const char* u) : s(u) {}
  NimBLEUUID(const std::string& u) : s(u) {}
};

class NimBLEAttValue {
  std::vector<uint8_t> v_;
 public:
  NimBLEAttValue() {}
  NimBLEAttValue(const uint8_t* p, size_t n) : v_(p, p + n) {}
  const uint8_t* data() const { return v_.data(); }
  uint16_t size() const { return (uint16_t)v_.size(); }
  uint16_t length() const { return (uint16_t)v_.size(); }
};

class NimBLEConnInfo {
 public:
  uint16_t handle = 1;
  uint16_t getConnHandle() const { return handle; }
};

class NimBLEServer;
class NimBLECharacteristic;

class NimBLEServerCallbacks {
 public:
  virtual ~NimBLEServerCallbacks() {}
  virtual void onConnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo) { (void)pServer; (void)connInfo; }
  virtual void onDisconnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo, int reason) { (void)pServer; (void)connInfo; (void)reason; }
  virtual void onMTUChange(uint16_t MTU, NimBLEConnInfo& connInfo) { (void)MTU; (void)connInfo; }
};

class NimBLECharacteristicCallbacks {
 public:
  virtual ~NimBLECharacteristicCallbacks() {}
  virtual void onWrite(NimBLECharacteristic* pCharacteristic, NimBLEConnInfo& connInfo) { (void)pCharacteristic; (void)connInfo; }
};

class NimBLECharacteristic {
 public:
  std::string uuid;
  uint32_t props;
  std::vector<uint8_t> value;
  NimBLECharacteristicCallbacks* cb = nullptr;
  std::vector<std::vector<uint8_t>> notified;  // test log
  NimBLECharacteristic(const char* u, uint32_t p) : uuid(u), props(p) {}
  void setCallbacks(NimBLECharacteristicCallbacks* c) { cb = c; }
  void setValue(const uint8_t* data, size_t len) { value.assign(data, data + len); }
  NimBLEAttValue getValue() const { return NimBLEAttValue(value.data(), value.size()); }
  bool notify(uint16_t connHandle = 0xFFFF) { (void)connHandle; notified.push_back(value); return true; }
  // test helper: what the phone does
  void phoneWrite(const std::vector<uint8_t>& v) { value = v; NimBLEConnInfo ci; if (cb) cb->onWrite(this, ci); }
};

class NimBLEService {
 public:
  std::string uuid;
  std::vector<std::unique_ptr<NimBLECharacteristic>> chars;
  explicit NimBLEService(const char* u) : uuid(u) {}
  NimBLECharacteristic* createCharacteristic(const char* u, uint32_t properties, uint16_t maxLen = 512) {
    (void)maxLen;
    chars.emplace_back(new NimBLECharacteristic(u, properties));
    return chars.back().get();
  }
  bool start() { return true; }
};

class NimBLEServer {
 public:
  NimBLEServerCallbacks* cb = nullptr;
  std::vector<std::unique_ptr<NimBLEService>> services;
  uint16_t reqMin = 0, reqMax = 0, reqLat = 0, reqTimeout = 0;
  void setCallbacks(NimBLEServerCallbacks* c, bool deleteCallbacks = true) { (void)deleteCallbacks; cb = c; }
  NimBLEService* createService(const char* u) { services.emplace_back(new NimBLEService(u)); return services.back().get(); }
  void updateConnParams(uint16_t h, uint16_t minI, uint16_t maxI, uint16_t lat, uint16_t to) const {
    (void)h; auto* self = const_cast<NimBLEServer*>(this);
    self->reqMin = minI; self->reqMax = maxI; self->reqLat = lat; self->reqTimeout = to;
  }
  NimBLECharacteristic* find(const std::string& u) {
    for (auto& s : services) for (auto& c : s->chars) if (c->uuid == u) return c.get();
    return nullptr;
  }
};

class NimBLEAdvertisementData {
 public:
  uint8_t flags = 0;
  std::vector<std::string> uuids;
  std::string name, shortName;
  bool setFlags(uint8_t f) { flags = f; return true; }
  bool addServiceUUID(const NimBLEUUID& u) { uuids.push_back(u.s); return true; }
  bool setName(const std::string& n, bool isComplete = true) { (isComplete ? name : shortName) = n; return true; }
  size_t payloadSize() const {  // bytes this would take in an advert
    size_t n = flags ? 3 : 0;
    for (auto& u : uuids) n += 2 + (u.size() == 36 ? 16 : 2);
    if (!name.empty()) n += 2 + name.size();
    if (!shortName.empty()) n += 2 + shortName.size();
    return n;
  }
};

class NimBLEAdvertising {
 public:
  bool advertising = false, scanResp = false;
  NimBLEAdvertisementData adv, scan;
  uint8_t connMode = 0, discMode = 0;
  uint16_t minInt = 0, maxInt = 0;
  void enableScanResponse(bool e) { scanResp = e; }
  bool setConnectableMode(uint8_t m) { connMode = m; return true; }
  bool setDiscoverableMode(uint8_t m) { discMode = m; return true; }
  void setMinInterval(uint16_t i) { minInt = i; }
  void setMaxInterval(uint16_t i) { maxInt = i; }
  bool setAdvertisementData(const NimBLEAdvertisementData& d) { adv = d; return true; }
  bool setScanResponseData(const NimBLEAdvertisementData& d) { scan = d; return true; }
  bool start(uint32_t duration = 0) { (void)duration; advertising = true; return true; }
  bool stop() { advertising = false; return true; }
  bool isAdvertising() { return advertising; }
};

class NimBLEAddress {
 public:
  std::string toString() const { return "24:6f:28:aa:bb:cc"; }
};

class NimBLEDevice {
 public:
  static NimBLEAddress getAddress() { return NimBLEAddress(); }
  static std::string name;
  static int power;
  static NimBLEServer* server;
  static NimBLEAdvertising* advertising;
  static bool init(const std::string& n) { name = n; return true; }
  static bool setPower(int8_t dbm) { power = dbm; return true; }
  static NimBLEServer* createServer() { if (!server) server = new NimBLEServer(); return server; }
  static NimBLEAdvertising* getAdvertising() { if (!advertising) advertising = new NimBLEAdvertising(); return advertising; }
  static bool startAdvertising(uint32_t duration = 0) { return getAdvertising()->start(duration); }
};
