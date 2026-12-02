#pragma once
#include <map>
#include <string>
#include <vector>
#include <cstring>
#include <cstdint>
extern std::map<std::string, std::vector<uint8_t>> g_nvs;  // "ns/key" -> bytes
class Preferences {
  std::string ns_;
  bool open_ = false;
 public:
  bool begin(const char* name, bool readOnly = false) { (void)readOnly; ns_ = name; open_ = true; return true; }
  void end() { open_ = false; }
  bool isKey(const char* key) { return g_nvs.count(ns_ + "/" + key) > 0; }
  size_t getBytes(const char* key, void* buf, size_t maxLen) {
    auto it = g_nvs.find(ns_ + "/" + key);
    if (it == g_nvs.end() || it->second.size() > maxLen) return 0;
    memcpy(buf, it->second.data(), it->second.size());
    return it->second.size();
  }
  size_t putBytes(const char* key, const void* value, size_t len) {
    const uint8_t* p = (const uint8_t*)value;
    g_nvs[ns_ + "/" + key] = std::vector<uint8_t>(p, p + len);
    return len;
  }
};
