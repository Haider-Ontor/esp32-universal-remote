"""Tests the APK's web bundle (android-app/www) with a fake native BLE plugin that
has the @capacitor-community/bluetooth-le BleClient API, backed by the app's DemoCar,
and enforces Android's one-GATT-operation-at-a-time rule."""
import asyncio, sys, os
from playwright.async_api import async_playwright

URL = "http://localhost:8765/android-app/www/index.html"
OUT = os.path.join(os.path.dirname(__file__), "shots")
fails, passes = [], 0
def check(c, m):
    global passes
    if c: passes += 1
    else: fails.append(m); print("  FAIL:", m)

FAKE_PLUGIN = r"""
(() => {
  const log = window.__nb = { ops: 0, overlaps: 0, writes: 0, cfgWrites: 0, inFlight: false, connects: 0, disconnects: 0 };
  let car = null, onDisc = null, notifyCb = null, connected = false;
  const op = (fn, ms) => {
    if (log.inFlight) { log.overlaps++; return Promise.reject(new Error('GATT busy')); }
    log.inFlight = true; log.ops++;
    return new Promise(r => setTimeout(r, ms)).then(fn).finally(() => { log.inFlight = false; });
  };
  const BleClient = {
    async initialize(o) { log.initOpts = o; },
    async isEnabled() { return true; },
    async requestEnable() {},
    async requestDevice(o) { log.reqOpts = o; return { deviceId: 'AA:BB:CC:DD:EE:FF', name: 'ESP32-Car' }; },
    async connect(id, cb, o) {
      log.connects++; log.connectOpts = o;
      if (window.__refuse) throw new Error('Connection failed');
      onDisc = cb; car = car || new DemoCar(dv => notifyCb && notifyCb(dv));
      await new Promise(r => setTimeout(r, 30)); connected = true; car.start();
    },
    async requestConnectionPriority(id, p) { log.prio = p; },
    async startNotifications(id, s, c, cb) { log.svc = s; log.notifyChar = c; notifyCb = cb; },
    writeWithoutResponse(id, s, c, dv) { return op(() => { log.writes++; log.ctrlChar = c; car.onControl(dv); }, 2); },
    read(id, s, c) { log.cfgChar = c; return op(() => new DataView(PROTO.encodeConfig(car.cfg)), 15); },
    write(id, s, c, dv) { return op(() => { log.cfgWrites++; car.onConfig(dv); }, 15); },
    async disconnect(id) { log.disconnects++; if (!connected) return; connected = false; car.stop(); const cb = onDisc; setTimeout(() => cb && cb(id), 5); },
  };
  window.__dropLink = () => { connected = false; car.stop(); onDisc && onDisc('AA:BB:CC:DD:EE:FF'); };
  // Classic Bluetooth serial bridge (MainActivity.BtSerial) and updater (MainActivity.Updater)
  const listeners = {}; const bt = window.__bt = { writes: [], connected: false };
  const b64 = bytes => btoa(String.fromCharCode(...bytes));
  const BtSerial = {
    async list() { return { devices: [{ name: 'ESP32-A1B2C3', address: '24:6F:28:A1:B2:C3' }, { name: 'Headphones', address: '00:11:22:33:44:55' }, { name: 'ESP32-Car', address: 'CA:FE:00:00:00:01' }] }; },
    async connect({ address }) { if (address !== '24:6F:28:A1:B2:C3') throw new Error('Could not connect: read failed'); bt.connected = true; },
    async write({ data }) { if (!bt.connected) throw new Error('Not connected'); bt.writes.push(atob(data)); },
    async disconnect() { bt.connected = false; },
    async addListener(ev, cb) { listeners[ev] = cb; return { remove() {} }; },
  };
  window.__btRx = bytes => listeners.data({ data: b64(bytes) });
  // a paired car running firmware/BT_App_Car: frames in, telemetry frames out (split in two chunks)
  const CAR = 'CA:FE:00:00:00:01';
  const fr = (type, p) => { const f = [type, p.length, ...p]; f.push(f.reduce((x, b) => x ^ b, 0)); return f; };
  bt.car = null;
  const carEmit = bytes => { if (listeners.data) { listeners.data({ data: b64(bytes.slice(0, 7)) }); listeners.data({ data: b64(bytes.slice(7)) }); } };
  BtSerial.connect = async ({ address }) => {
    if (window.__refuse) throw new Error('Could not connect: read failed');
    if (address === CAR) {
      bt.car = bt.car || new DemoCar(dv => carEmit(fr(0x5A, Array.from(new Uint8Array(dv.buffer)).slice(1))));
      bt.car.start(); bt.connected = 'car'; return;
    }
    if (address !== '24:6F:28:A1:B2:C3') throw new Error('Could not connect: read failed');
    bt.connected = true;
  };
  const plainWrite = BtSerial.write;
  BtSerial.write = async ({ data }) => {
    if (bt.connected !== 'car') return plainWrite({ data });
    const f = Uint8Array.from(atob(data), c => c.charCodeAt(0));
    bt.carFrames = (bt.carFrames || 0) + 1;
    const x = f.slice(0, -1).reduce((a, b) => a ^ b, 0);
    if (x !== f[f.length - 1] || f[1] !== f.length - 3) { bt.carBad = (bt.carBad || 0) + 1; return; }
    const p = f.slice(2, -1);
    if (f[0] === 0xA5) bt.car.onControl(new DataView(Uint8Array.from([0xA5, ...p]).buffer));
    else if (f[0] === 0xC5) bt.car.onConfig(new DataView(p[0] === 0xFE ? Uint8Array.from([0xFE]).buffer : p.buffer));
    else if (f[0] === 0xC6) carEmit(fr(0xC7, Array.from(new Uint8Array(PROTO.encodeConfig(bt.car.cfg)))));
  };
  BtSerial.disconnect = async () => { if (bt.car) bt.car.stop(); bt.connected = false; };
  window.__carDrop = () => { bt.car.stop(); bt.connected = false; listeners.disconnected({}); };
  window.__btDrop = () => { bt.connected = false; listeners.disconnected({}); };
  const upd = window.__upd = { installs: [], allowed: false };
  let progressCb = null;
  const Updater = {
    async info() { return { versionCode: 3, versionName: '1.0.3' }; },
    async install({ url }) {
      if (!upd.allowed) { upd.allowed = true; throw new Error('ALLOW_INSTALLS'); }
      for (const p of [10, 55, 100]) { progressCb && progressCb({ percent: p, bytes: p * 50000 }); await new Promise(r => setTimeout(r, 20)); }
      upd.installs.push(url);
    },
    async addListener(ev, cb) { progressCb = cb; return { remove() { progressCb = null; } }; },
  };
  window.NativeBle = { BleClient, ConnectionPriority: { CONNECTION_PRIORITY_HIGH: 1 }, BtSerial, Updater, platform: 'android' };
})();
"""

APK_URL = "https://github.com/Haider-Ontor/esp32-universal-remote/releases/download/apk-latest/ESP32-Car-Remote.apk"
RELEASE = {"body": "ESP32 Car Remote, build 5\n          versionCode: 5", "assets": [{"name": "ESP32-Car-Remote.apk", "size": 4917703, "browser_download_url": APK_URL}]}
RX_SPLIT = """() => { const e = new TextEncoder();
  __btRx(e.encode('[bt] ESP32-A1B2C3  disc')); __btRx(e.encode('overable\\r\\nTemp 21.5 '));
  const deg = e.encode('\\u00b0C\\r\\n'); __btRx(deg.slice(0, 1)); __btRx(deg.slice(1)); }"""

async def text(p, s): return (await p.locator(s).inner_text()).strip()
async def hold_arm(page, ms=650):
    b = await page.locator('#armBtn').bounding_box()
    await page.mouse.move(b['x'] + b['width'] / 2, b['y'] + b['height'] / 2)
    await page.mouse.down(); await page.wait_for_timeout(ms); await page.mouse.up()
async def push(page, sel, pid, dy):
    await page.evaluate("""([sel, pid, dy]) => { const z = document.querySelector(sel), r = z.getBoundingClientRect();
      const cx = r.left + r.width / 2, cy = r.top + r.height / 2;
      const ev = (t, y) => z.dispatchEvent(new PointerEvent(t, { pointerId: pid, clientX: cx, clientY: cy + y, bubbles: true, pointerType: 'touch' }));
      ev('pointerdown', 30); ev('pointermove', 30 + dy); }""", [sel, pid, dy])
async def lift(page, sel, pid):
    await page.evaluate("([s, p]) => document.querySelector(s).dispatchEvent(new PointerEvent('pointerup', { pointerId: p, bubbles: true, pointerType: 'touch' }))", [sel, pid])

async def main():
    async with async_playwright() as p:
        b = await p.chromium.launch(executable_path="/usr/bin/google-chrome", args=["--no-sandbox"])
        ctx = await b.new_context(viewport={"width": 915, "height": 412}, device_scale_factor=2, is_mobile=True, has_touch=True)
        await ctx.add_init_script(FAKE_PLUGIN)
        import json
        await ctx.route('https://api.github.com/**', lambda r: r.fulfill(status=200, content_type='application/json', headers={'Access-Control-Allow-Origin': '*'}, body=json.dumps(RELEASE)))
        page = await ctx.new_page()
        errors = []
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
        await page.goto(URL); await page.wait_for_timeout(300)

        check(await page.evaluate("document.body.classList.contains('native')"), 'native mode detected')
        check(not await page.locator('#fsBtn').is_visible(), 'full-screen button hidden (native full screen)')
        check(await page.evaluate("typeof NativeBleLink") == 'function', 'NativeBleLink present')
        check('https' not in await text(page, '#msg'), 'no "needs https" warning in the app: ' + await text(page, '#msg'))

        await page.click('#connBig'); await page.wait_for_timeout(200)
        await page.click('#pickBle'); await page.wait_for_timeout(700)
        nb = await page.evaluate("window.__nb")
        check(nb['initOpts'] == {'androidNeverForLocation': True}, 'initialize(androidNeverForLocation)')
        check(nb['reqOpts']['services'] == ['7e1a0001-3c5d-4b8e-9f21-6a4c2d8e1b70'], 'device chooser filters on the car service')
        check(nb['prio'] == 1, 'asked for high-priority connection')
        check(nb['notifyChar'].startswith('7e1a0003') and nb['cfgChar'].startswith('7e1a0004'), 'telemetry + config characteristics')
        check(await text(page, '#connText') == 'ESP32-Car' and await text(page, '#state') == 'DISARMED', 'connected over native BLE')

        await hold_arm(page); await page.wait_for_timeout(300)
        check(await text(page, '#state') == 'ARMED', 'armed')
        await push(page, '#zoneL', 11, -160)
        for _ in range(5):
            await page.click('[data-adj="trim"][data-d="1"]'); await page.wait_for_timeout(90)
        await page.wait_for_timeout(1200)
        nb = await page.evaluate("window.__nb")
        print("   ops", nb['ops'], "control writes", nb['writes'], "config writes", nb['cfgWrites'], "overlaps", nb['overlaps'])
        check(nb['ctrlChar'].startswith('7e1a0002'), 'control characteristic')
        check(nb['overlaps'] == 0, 'no overlapping BLE operations')
        check(await page.evaluate("App.link.car ? 0 : 1") == 1, 'real native link (not demo)')
        check(await text(page, '#trimVal') == 'R +5%', 'trim +5 shown: ' + await text(page, '#trimVal'))
        check(await text(page, '#wheelLv') == '+60%', 'driving: ' + await text(page, '#wheelLv'))
        check(int((await text(page, '#link')).split('/')[0]) >= 40, 'link rate ' + await text(page, '#link'))
        await page.screenshot(path=f"{OUT}/10_apk_driving.png")

        # link drop -> reconnects by itself, comes back disarmed
        await page.evaluate("window.__refuse = true; window.__dropLink()")
        await page.wait_for_timeout(300)
        check('Reconnecting' in await text(page, '#connText'), 'reconnecting')
        await page.evaluate("window.__refuse = false"); await page.wait_for_timeout(2500)
        check(await text(page, '#connText') == 'ESP32-Car' and await text(page, '#state') == 'DISARMED', 'reconnected, disarmed')
        await lift(page, '#zoneL', 11)

        # user disconnect: one link-down, idle, no reconnect
        connects = await page.evaluate("window.__nb.connects")
        await page.click('#setBtn')
        check(not await page.locator('#aWake').is_visible(), 'keep-screen-on setting hidden in the app')
        await page.click('#sheetDisconnect'); await page.wait_for_timeout(1500)
        check(await text(page, '#connText') == 'Connect', 'idle after disconnect')
        check(await page.evaluate("window.__nb.connects") == connects, 'no reconnect after the user disconnects')
        await page.click('#closeSheet'); await page.wait_for_timeout(100)
        # ---- built-in Bluetooth terminal (Classic SPP)
        print("== terminal")
        await page.click('#termBtn'); await page.wait_for_timeout(300)
        opts = await page.evaluate("[...document.querySelectorAll('#termDev option')].map(o => o.textContent)")
        check(bool(opts) and opts[0].startswith('ESP32-A1B2C3'), 'paired devices listed: %s' % opts)
        await page.click('#termConn'); await page.wait_for_timeout(200)
        check(await text(page, '#termConn') == 'Disconnect' and await page.evaluate("window.__bt.connected"), 'terminal connected')
        await page.evaluate(RX_SPLIT)
        await page.wait_for_timeout(100)
        lines = await page.evaluate("[...document.querySelectorAll('#termOut .rx')].map(d => d.innerText)")
        check(lines == ['[bt] ESP32-A1B2C3  discoverable', 'Temp 21.5 °C'], 'received lines joined/split right: %s' % lines)
        await page.fill('#termText', 'hello'); await page.press('#termText', 'Enter'); await page.wait_for_timeout(100)
        check(await page.evaluate("window.__bt.writes.at(-1)") == 'hello\r\n', 'sent with CR+LF')
        check(await page.evaluate("[...document.querySelectorAll('#termOut .tx')].at(-1).innerText") == 'hello', 'local echo')
        await page.select_option('#termEol', 'lf'); await page.click('#termMacros button[data-m="1"]'); await page.wait_for_timeout(100)
        check(await page.evaluate("window.__bt.writes.at(-1)") == 'i\n', 'macro M2 sends "i" + LF')
        await page.click('#termHex'); await page.evaluate("__btRx([0x48, 0x69, 0x0d, 0x0a])"); await page.wait_for_timeout(100)
        check(await page.evaluate("[...document.querySelectorAll('#termOut .rx')].at(-1).innerText") == '48 69 0D 0A', 'hex view')
        await page.click('#termHex'); await page.click('#termTs')
        await page.evaluate("__btRx(new TextEncoder().encode('tick\\n'))"); await page.wait_for_timeout(100)
        ts = await page.evaluate("[...document.querySelectorAll('#termOut .rx')].at(-1).querySelector('.ts')?.innerText || ''")
        check(len(ts) == 12 and ts[2] == ':', 'timestamps: ' + ts)
        await page.click('#termEdit')
        await page.fill('#termMacros input[data-m="3"]', 'reset')
        await page.click('#termEdit')
        check(await text(page, '#termMacros button[data-m="3"]') == 'reset', 'macro edited')
        check(await page.evaluate("JSON.parse(localStorage.getItem('esp32car.app.v1')).term.macros[3]") == 'reset', 'macro saved on the phone')
        await page.screenshot(path=f"{OUT}/11_terminal.png")
        await page.evaluate("__btDrop()"); await page.wait_for_timeout(100)
        check(await text(page, '#termConn') == 'Connect' and 'Connection lost' in await text(page, '#termOut'), 'dropped link shown')
        await page.select_option('#termDev', '00:11:22:33:44:55'); await page.click('#termConn'); await page.wait_for_timeout(200)
        check('Could not connect' in await text(page, '#termOut') and await text(page, '#termConn') == 'Connect', 'connect failure reported')
        await page.click('#termClose')

        # ---- in-app update (GitHub release faked: build 5, this app is build 3)
        print("== update")
        check(await page.evaluate("document.querySelector('#setBtn').classList.contains('badge')"), 'update badge on Settings')
        await page.click('#setBtn'); await page.wait_for_timeout(200)
        check(await text(page, '#updVer') == '1.0.3 (build 3)', 'version shown: ' + await text(page, '#updVer'))
        check(await text(page, '#updInstall') == 'Update to build 5 (4.9 MB)', 'update button: ' + await text(page, '#updInstall'))
        await page.click('#updInstall'); await page.wait_for_timeout(200)
        check('Install unknown apps' in await text(page, '#updStatus'), 'first time: asks to allow installs')
        await page.click('#updInstall'); await page.wait_for_timeout(300)
        check(await page.evaluate("window.__upd.installs[0]") == APK_URL, 'downloads the release APK')
        check('tap Update' in await text(page, '#updStatus'), 'installer step explained: ' + await text(page, '#updStatus'))
        await page.screenshot(path=f"{OUT}/12_update.png")
        await page.click('#closeSheet')
        # ---- the car over Classic Bluetooth (firmware/BT_App_Car)
        print("== classic car")
        await page.click('#connBig'); await page.wait_for_timeout(300)
        names = await page.evaluate("[...document.querySelectorAll('#pickList button span')].map(s => s.textContent)")
        check(names and names[0] == 'ESP32-Car', 'chooser lists the car first: %s' % names)
        await page.screenshot(path=f"{OUT}/13_chooser.png")
        await page.click('#pickList button.car'); await page.wait_for_timeout(800)
        check(await text(page, '#connText') == 'ESP32-Car' and await text(page, '#state') == 'DISARMED', 'car connected over Classic: ' + await text(page, '#state'))
        check(await text(page, '#speedVal') == '60%', 'settings read over Classic: ' + await text(page, '#speedVal'))
        await hold_arm(page); await page.wait_for_timeout(300)
        check(await text(page, '#state') == 'ARMED', 'armed over Classic')
        await push(page, '#zoneL', 11, -160); await page.wait_for_timeout(900)
        check(await text(page, '#wheelLv') == '+60%', 'joystick drives the car: ' + await text(page, '#wheelLv'))
        check(await text(page, '#link') in ('49/50 Hz', '50/50 Hz', '51/50 Hz'), 'link rate ' + await text(page, '#link'))
        await page.click('[data-adj="trim"][data-d="1"]'); await page.wait_for_timeout(600)
        check(await page.evaluate("window.__bt.car.cfg.trim") == 1 and await text(page, '#trimVal') == 'R +1%', 'trim reaches the car')
        check(not await page.evaluate("window.__bt.carBad || 0"), 'every frame from the app has a good checksum')
        await page.screenshot(path=f"{OUT}/14_classic_driving.png")
        await page.click('#termBtn'); await page.click('#termConn'); await page.wait_for_timeout(200)
        check('car is using Bluetooth' in await text(page, '#termOut'), 'terminal refuses while the car is connected')
        await page.click('#termClose')
        await page.evaluate("window.__refuse = true; window.__carDrop()"); await page.wait_for_timeout(300)
        check('Reconnecting' in await text(page, '#connText'), 'car link lost -> reconnecting')
        await page.evaluate("window.__refuse = false"); await page.wait_for_timeout(2500)
        check(await text(page, '#connText') == 'ESP32-Car' and await text(page, '#state') == 'DISARMED', 'reconnected, disarmed')
        await lift(page, '#zoneL', 11)
        await page.click('#setBtn'); await page.click('#sheetDisconnect'); await page.wait_for_timeout(300); await page.click('#closeSheet')
        check(await text(page, '#connText') == 'Connect', 'car disconnected')
        check(not errors, 'no JS errors: ' + '; '.join(errors))
        await b.close()
    print(f"\n{passes} passed, {len(fails)} failed")
    sys.exit(1 if fails else 0)

asyncio.run(main())
