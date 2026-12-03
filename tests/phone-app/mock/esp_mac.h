#pragma once
#include <cstdint>
typedef enum { ESP_MAC_WIFI_STA, ESP_MAC_WIFI_SOFTAP, ESP_MAC_BT } esp_mac_type_t;
inline int esp_read_mac(uint8_t* m, esp_mac_type_t) { const uint8_t a[6] = {0x24, 0x6F, 0x28, 0xA1, 0xB2, 0xC3}; for (int i = 0; i < 6; i++) m[i] = a[i]; return 0; }
