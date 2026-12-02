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
  window.NativeBle = { BleClient, ConnectionPriority: { CONNECTION_PRIORITY_HIGH: 1 }, platform: 'android' };
})();
"""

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
        page = await ctx.new_page()
        errors = []
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
        await page.goto(URL); await page.wait_for_timeout(300)

        check(await page.evaluate("document.body.classList.contains('native')"), 'native mode detected')
        check(not await page.locator('#fsBtn').is_visible(), 'full-screen button hidden (native full screen)')
        check(await page.evaluate("typeof NativeBleLink") == 'function', 'NativeBleLink present')
        check(await text(page, '#msg') == 'Tap Connect and choose ESP32-Car.', 'no "needs https" warning in the app: ' + await text(page, '#msg'))

        await page.click('#connBig'); await page.wait_for_timeout(700)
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
        check(not errors, 'no JS errors: ' + '; '.join(errors))
        await b.close()
    print(f"\n{passes} passed, {len(fails)} failed")
    sys.exit(1 if fails else 0)

asyncio.run(main())
