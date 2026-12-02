// Bundled into www/native-ble.js for the Android app only.
// Gives app/index.html the native Bluetooth LE plugin (Android's WebView has
// no Web Bluetooth). The page uses window.NativeBle when it exists.
import { Capacitor } from '@capacitor/core';
import { BleClient, ConnectionPriority } from '@capacitor-community/bluetooth-le';

if (Capacitor.isNativePlatform()) {
  window.NativeBle = { BleClient, ConnectionPriority, platform: Capacitor.getPlatform() };
}
