/*
  BT_Announce_ID.ino  -  ESP32 Universal Remote: Bluetooth visibility test
  ------------------------------------------------------------------------
  Makes the ESP32 discoverable over Classic Bluetooth as "ESP32-XXXXXX"
  (the last 3 bytes of its Bluetooth address) and prints its Bluetooth
  name and address to the Serial Monitor every 3 s.

  Board : Tools > Board > esp32 > "ESP32 Dev Module"  (not the Bluepad32 board)
  Needs : nothing extra - BluetoothSerial is part of the ESP32 core
  Serial: 115200 baud

  On the phone: Settings > Bluetooth > Pair new device -> "ESP32-XXXXXX".
  Optional two-way test: pair it, open a Bluetooth terminal app (e.g.
  "Serial Bluetooth Terminal") and connect. Text typed on the phone appears
  in the Serial Monitor, and text typed in the Serial Monitor appears on
  the phone.
  LED on GPIO 2: blinking = discoverable, waiting; on = phone connected.
*/

#include <BluetoothSerial.h>
#include <esp_mac.h>

#if defined(CONFIG_BLUEPAD32_PLATFORM_ARDUINO) || defined(CONFIG_BLUEPAD32_PLATFORM_CUSTOM)
#error "Select Tools > Board > esp32 > ESP32 Dev Module. The Bluepad32 board owns the Bluetooth radio."
#endif
#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error "Classic Bluetooth is not available. Use an original ESP32 (DevKit V1) with Tools > Board > esp32 > ESP32 Dev Module."
#endif

static const uint8_t PIN_LED = 2;

BluetoothSerial SerialBT;
static char g_name[16];  // "ESP32-A1B2C3"
static char g_addr[18];  // "24:6F:28:A1:B2:C3"

void setup() {
  pinMode(PIN_LED, OUTPUT);
  Serial.begin(115200);
  delay(300);

  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_BT);  // the ESP32's Bluetooth address (Classic and BLE use the same one)
  snprintf(g_addr, sizeof(g_addr), "%02X:%02X:%02X:%02X:%02X:%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  snprintf(g_name, sizeof(g_name), "ESP32-%02X%02X%02X", mac[3], mac[4], mac[5]);

  SerialBT.begin(g_name);  // starts Classic Bluetooth, discoverable under this name

  Serial.println();
  Serial.println("=== ESP32 Bluetooth ID ===");
  Serial.printf("Name    : %s\n", g_name);
  Serial.printf("Address : %s\n", g_addr);
  Serial.println("Phone   : Settings > Bluetooth > Pair new device - look for the name above.");
}

void loop() {
  static uint32_t lastPrintMs = 0;
  const bool phone = SerialBT.hasClient();

  digitalWrite(PIN_LED, phone ? HIGH : ((millis() / 500) % 2 ? HIGH : LOW));

  if (millis() - lastPrintMs >= 3000) {
    lastPrintMs = millis();
    Serial.printf("[bt] %s  %s  %s\n", g_name, g_addr, phone ? "phone connected" : "discoverable, waiting for a phone");
  }

  while (SerialBT.available()) Serial.write((uint8_t)SerialBT.read());  // phone -> Serial Monitor
  while (Serial.available()) SerialBT.write((uint8_t)Serial.read());    // Serial Monitor -> phone
  delay(10);
}
