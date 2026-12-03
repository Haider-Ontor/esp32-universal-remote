// Bundled into www/native-ble.js for the Android app only.
// Gives app/index.html the native Bluetooth LE plugin (Android's WebView has
// no Web Bluetooth) and the Classic Bluetooth serial bridge used by the
// built-in terminal (MainActivity.BtSerial). The page uses window.NativeBle
// when it exists.
import { Capacitor, registerPlugin } from '@capacitor/core';
import { BleClient, ConnectionPriority } from '@capacitor-community/bluetooth-le';

const BtSerial = registerPlugin('BtSerial');
const Updater = registerPlugin('Updater');  // in-app update (MainActivity.Updater)

if (Capacitor.isNativePlatform()) {
  window.NativeBle = { BleClient, ConnectionPriority, BtSerial, Updater, platform: Capacitor.getPlatform() };
}
