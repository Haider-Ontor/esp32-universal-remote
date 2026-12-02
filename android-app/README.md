# ESP32 Car Remote - Android app (APK)

The phone app from `app/index.html`, packaged as an installable Android app with
[Capacitor](https://capacitorjs.com) 8. It's the same screen and the same controls as
the browser version. The differences:

- **Native Bluetooth LE** (`@capacitor-community/bluetooth-le` 8.4). Android's WebView
  has no Web Bluetooth, so the page uses `NativeBleLink` when `window.NativeBle` exists.
  It also asks Android for the high-priority (low-latency) connection.
- **No https hosting needed.** The app works offline.
- **Full screen, landscape, screen kept on** (`MainActivity.java`). Swipe from an edge to
  see the system bars.
- **Permissions:** Android 12+ asks only for "Nearby devices". Android 6-11 ask for
  location, which Android requires there for any BLE scan.
- Min Android 7 (API 24), target API 36.

## Get the APK
**Built for you:** GitHub Actions (`.github/workflows/android-apk.yml`) builds the APK on
every push that touches `app/` or `android-app/`.
- It puts `ESP32-Car-Remote.apk` on the release **apk-latest** (Releases page of the repo).
- On the phone, open that page, download the APK, and allow "Install unknown apps" for the
  browser when Android asks.
- Every build gets a higher version number and the same signing key, so it installs over
  the previous one and keeps your settings.

**Build it yourself:** you need Android Studio (it brings the SDK and JDK 21), then:
```
cd android-app
npm install
npm run apk            # = build www + cap sync + gradlew assembleDebug
# -> android/app/build/outputs/apk/debug/app-debug.apk
```
Or `npm run sync`, then open the `android/` folder in Android Studio and press Run with
the phone plugged in (USB debugging on).

## How the pieces fit
| Path | What it is |
|---|---|
| `../app/index.html` | The UI. The **one** source for both the browser and the APK. Edit this. |
| `build-www.mjs` | Copies the UI to `www/` and adds `native-ble.js` |
| `src/native-ble.js` | Bundled by esbuild: exposes the BLE plugin as `window.NativeBle` |
| `capacitor.config.json` | App id `com.haiderontor.carremote`, name, web folder |
| `android/` | Native project made by `npx cap add android`, plus: manifest (BLE permissions, landscape), `MainActivity.java` (full screen, screen on), icons, dark splash, fixed signing key |
| `android/keystore/carremote-debug.keystore` | **Debug** signing key (password `android`). It keeps APKs from any machine compatible with each other. Fine for your own phones; for the Play Store make a private release key instead. |
| `tools/make_icons.py` | Redraws the launcher icons and splash images |

After changing `app/index.html`, run `npm run sync` (or just push: CI does it).
