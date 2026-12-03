package com.haiderontor.carremote;

import android.annotation.SuppressLint;
import android.bluetooth.BluetoothAdapter;
import android.bluetooth.BluetoothDevice;
import android.bluetooth.BluetoothManager;
import android.bluetooth.BluetoothSocket;
import android.content.Context;
import android.content.Intent;
import android.content.pm.PackageInfo;
import android.net.Uri;
import android.os.Build;
import android.provider.Settings;
import android.os.Bundle;
import android.util.Base64;
import android.view.WindowManager;
import androidx.core.content.FileProvider;
import androidx.core.content.pm.PackageInfoCompat;
import androidx.core.view.WindowCompat;
import androidx.core.view.WindowInsetsCompat;
import androidx.core.view.WindowInsetsControllerCompat;
import com.getcapacitor.BridgeActivity;
import com.getcapacitor.JSArray;
import com.getcapacitor.JSObject;
import com.getcapacitor.Plugin;
import com.getcapacitor.PluginCall;
import com.getcapacitor.PluginMethod;
import com.getcapacitor.annotation.CapacitorPlugin;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.util.UUID;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * The remote runs full screen and keeps the screen on while it is open: if the
 * screen turned off, the app would stop sending and the car's failsafe would
 * brake it. Swipe from an edge to see the status/navigation bars briefly.
 */
public class MainActivity extends BridgeActivity {

    @Override
    public void onCreate(Bundle savedInstanceState) {
        registerPlugin(BtSerial.class);  // before super.onCreate
        registerPlugin(Updater.class);
        super.onCreate(savedInstanceState);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        hideSystemBars();
    }

    @Override
    public void onWindowFocusChanged(boolean hasFocus) {
        super.onWindowFocusChanged(hasFocus);
        if (hasFocus) hideSystemBars();
    }

    private void hideSystemBars() {
        WindowInsetsControllerCompat bars = WindowCompat.getInsetsController(getWindow(), getWindow().getDecorView());
        bars.hide(WindowInsetsCompat.Type.systemBars());
        bars.setSystemBarsBehavior(WindowInsetsControllerCompat.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE);
    }

    /**
     * Classic Bluetooth serial (SPP) for the app's built-in terminal.
     * JS: list() -> {devices:[{name,address}]}, connect({address}), write({data: base64}),
     * disconnect(); events "data" {data: base64} and "disconnected".
     * Permissions: BLUETOOTH_CONNECT on Android 12+ (asked by the BLE plugin's initialize()).
     */
    @CapacitorPlugin(name = "BtSerial")
    public static class BtSerial extends Plugin {
        private static final UUID SPP = UUID.fromString("00001101-0000-1000-8000-00805F9B34FB");
        private final ExecutorService io = Executors.newSingleThreadExecutor();
        private volatile BluetoothSocket socket;
        private volatile OutputStream out;

        private BluetoothAdapter adapter() {
            BluetoothManager m = (BluetoothManager) getContext().getSystemService(Context.BLUETOOTH_SERVICE);
            return m == null ? null : m.getAdapter();
        }

        @SuppressLint("MissingPermission")
        @PluginMethod
        public void list(PluginCall call) {
            BluetoothAdapter a = adapter();
            if (a == null) { call.reject("This phone has no Bluetooth"); return; }
            if (!a.isEnabled()) { call.reject("Bluetooth is off - switch it on"); return; }
            JSArray devices = new JSArray();
            try {
                for (BluetoothDevice d : a.getBondedDevices()) {
                    JSObject o = new JSObject();
                    o.put("name", d.getName());
                    o.put("address", d.getAddress());
                    devices.put(o);
                }
            } catch (SecurityException e) {
                call.reject("Allow \"Nearby devices\" for this app in Android settings");
                return;
            }
            JSObject r = new JSObject();
            r.put("devices", devices);
            call.resolve(r);
        }

        @SuppressLint("MissingPermission")
        @PluginMethod
        public void connect(final PluginCall call) {
            final String address = call.getString("address");
            if (address == null) { call.reject("No device address"); return; }
            io.execute(() -> {
                closeQuietly();
                BluetoothSocket s = null;
                try {
                    BluetoothAdapter a = adapter();
                    if (a == null || !a.isEnabled()) { call.reject("Bluetooth is off"); return; }
                    try { a.cancelDiscovery(); } catch (SecurityException ignored) { }
                    BluetoothDevice d = a.getRemoteDevice(address);
                    try {
                        s = d.createRfcommSocketToServiceRecord(SPP);
                        s.connect();
                    } catch (IOException first) {  // some devices only accept the insecure socket
                        if (s != null) try { s.close(); } catch (IOException ignored) { }
                        s = d.createInsecureRfcommSocketToServiceRecord(SPP);
                        s.connect();
                    }
                    socket = s;
                    out = s.getOutputStream();
                    startReader(s);
                    call.resolve();
                } catch (Exception e) {
                    if (s != null) try { s.close(); } catch (IOException ignored) { }
                    socket = null;
                    out = null;
                    call.reject("Could not connect: " + e.getMessage());
                }
            });
        }

        private void startReader(final BluetoothSocket s) {
            Thread reader = new Thread(() -> {
                byte[] buf = new byte[1024];
                try {
                    InputStream in = s.getInputStream();
                    while (true) {
                        int n = in.read(buf);
                        if (n < 0) break;
                        JSObject ev = new JSObject();
                        ev.put("data", Base64.encodeToString(buf, 0, n, Base64.NO_WRAP));
                        notifyListeners("data", ev);
                    }
                } catch (IOException ignored) {
                    // socket closed
                }
                if (s == socket) {  // the other side went away (not our disconnect())
                    closeQuietly();
                    notifyListeners("disconnected", new JSObject());
                }
            }, "bt-serial-reader");
            reader.setDaemon(true);
            reader.start();
        }

        @PluginMethod
        public void write(final PluginCall call) {
            final String data = call.getString("data", "");
            io.execute(() -> {
                OutputStream o = out;
                if (o == null) { call.reject("Not connected"); return; }
                try {
                    o.write(Base64.decode(data, Base64.DEFAULT));
                    o.flush();
                    call.resolve();
                } catch (IOException e) {
                    call.reject("Send failed: " + e.getMessage());
                }
            });
        }

        @PluginMethod
        public void disconnect(PluginCall call) {
            closeQuietly();
            call.resolve();
        }

        private void closeQuietly() {
            BluetoothSocket s = socket;
            socket = null;
            out = null;
            if (s != null) try { s.close(); } catch (IOException ignored) { }
        }

        @Override
        protected void handleOnDestroy() {
            closeQuietly();
            io.shutdownNow();
        }
    }

    /**
     * In-app update: JS finds a newer APK on the GitHub "apk-latest" release and
     * calls install({url}). The APK is downloaded to the cache and handed to
     * Android's installer. The same signing key and a higher versionCode let it
     * install over this version. JS: info() -> {versionCode, versionName};
     * install({url}); event "progress" {percent, bytes}.
     */
    @CapacitorPlugin(name = "Updater")
    public static class Updater extends Plugin {
        private final ExecutorService io = Executors.newSingleThreadExecutor();

        @PluginMethod
        public void info(PluginCall call) {
            try {
                Context ctx = getContext();
                PackageInfo p = ctx.getPackageManager().getPackageInfo(ctx.getPackageName(), 0);
                JSObject r = new JSObject();
                r.put("versionCode", PackageInfoCompat.getLongVersionCode(p));
                r.put("versionName", p.versionName);
                call.resolve(r);
            } catch (Exception e) {
                call.reject(e.getMessage());
            }
        }

        @PluginMethod
        public void install(final PluginCall call) {
            final String url = call.getString("url");
            if (url == null) { call.reject("No download address"); return; }
            final Context ctx = getContext();
            if (Build.VERSION.SDK_INT >= 26 && !ctx.getPackageManager().canRequestPackageInstalls()) {
                // First time only: Android asks the user to allow installs from this app.
                Intent allow = new Intent(Settings.ACTION_MANAGE_UNKNOWN_APP_SOURCES, Uri.parse("package:" + ctx.getPackageName()));
                allow.addFlags(Intent.FLAG_ACTIVITY_NEW_TASK);
                ctx.startActivity(allow);
                call.reject("ALLOW_INSTALLS");
                return;
            }
            io.execute(() -> {
                File dir = new File(ctx.getCacheDir(), "updates");
                dir.mkdirs();
                File apk = new File(dir, "update.apk");
                HttpURLConnection c = null;
                try {
                    c = (HttpURLConnection) new URL(url).openConnection();  // GitHub redirects to its file server
                    c.setInstanceFollowRedirects(true);
                    c.setConnectTimeout(15000);
                    c.setReadTimeout(30000);
                    if (c.getResponseCode() != 200) throw new IOException("server answered " + c.getResponseCode());
                    long total = c.getContentLengthLong(), done = 0, lastPct = -2;
                    try (InputStream in = c.getInputStream(); OutputStream out = new FileOutputStream(apk)) {
                        byte[] buf = new byte[64 * 1024];
                        int n;
                        while ((n = in.read(buf)) > 0) {
                            out.write(buf, 0, n);
                            done += n;
                            long pct = total > 0 ? done * 100 / total : -1;
                            if (pct != lastPct) {
                                lastPct = pct;
                                JSObject ev = new JSObject();
                                ev.put("percent", pct);
                                ev.put("bytes", done);
                                notifyListeners("progress", ev);
                            }
                        }
                    }
                    Uri uri = FileProvider.getUriForFile(ctx, ctx.getPackageName() + ".fileprovider", apk);
                    Intent i = new Intent(Intent.ACTION_VIEW);
                    i.setDataAndType(uri, "application/vnd.android.package-archive");
                    i.addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION | Intent.FLAG_ACTIVITY_NEW_TASK);
                    ctx.startActivity(i);
                    call.resolve();
                } catch (Exception e) {
                    call.reject("Download failed: " + e.getMessage());
                } finally {
                    if (c != null) c.disconnect();
                }
            });
        }

        @Override
        protected void handleOnDestroy() {
            io.shutdownNow();
        }
    }
}
