"""Drives app/index.html in headless Chrome at phone size.
Part 1: demo car. Part 2: a fake Web Bluetooth device (same API as Chrome's,
including Android's one-GATT-operation-at-a-time rule) to exercise BleLink."""
import asyncio, sys, os
from playwright.async_api import async_playwright

URL = "http://localhost:8765/app/index.html"
OUT = os.path.join(os.path.dirname(__file__), "shots")
os.makedirs(OUT, exist_ok=True)
fails = []
passes = 0

def check(cond, msg):
    global passes
    if cond: passes += 1
    else: fails.append(msg); print("  FAIL:", msg)

FAKE_BT = r"""
(() => {
  // Minimal Web Bluetooth stand-in backed by the app's own DemoCar.
  const log = window.__bt = { ops: 0, overlaps: 0, writes: 0, cfgWrites: 0, inFlight: false, connects: 0 };
  function gattOp(fn, ms) {               // Android: one GATT operation at a time
    if (log.inFlight) { log.overlaps++; return Promise.reject(new DOMException('GATT operation already in progress.', 'NetworkError')); }
    log.inFlight = true; log.ops++;
    return new Promise(r => setTimeout(r, ms)).then(fn).finally(() => { log.inFlight = false; });
  }
  class Chr extends EventTarget {
    constructor(uuid, dev) { super(); this.uuid = uuid; this.dev = dev; }
    writeValueWithoutResponse(buf) { return gattOp(() => { log.writes++; this.dev.car.onControl(new DataView(buf)); }, 2); }
    writeValueWithResponse(buf) { return gattOp(() => { log.cfgWrites++; this.dev.car.onConfig(new DataView(buf)); }, 15); }
    readValue() { return gattOp(() => new DataView(PROTO.encodeConfig(this.dev.car.cfg)), 15); }
    async startNotifications() { this.dev.notify = dv => { this.value = dv; this.dispatchEvent(new Event('characteristicvaluechanged')); }; return this; }
  }
  class Dev extends EventTarget {
    constructor() {
      super(); this.name = 'ESP32-Car'; this.id = 'fake';
      this.car = new DemoCar(dv => this.notify && this.notify(dv));
      const dev = this;
      this.gatt = {
        connected: false,
        async connect() { log.connects++; if (window.__btRefuse) throw new DOMException('Connection failed', 'NetworkError');
          await new Promise(r => setTimeout(r, 30)); this.connected = true; dev.car.start(); return this; },
        disconnect() { if (!this.connected) return; this.connected = false; dev.car.stop(); dev.dispatchEvent(new Event('gattserverdisconnected')); },
        async getPrimaryService(u) { if (u !== PROTO.SVC) throw new Error('no service');
          return { getCharacteristic: async id => (dev.chr[id] = dev.chr[id] || new Chr(id, dev)) }; },
      };
      this.chr = {};
    }
    drop() { this.gatt.connected = false; this.car.stop(); this.dispatchEvent(new Event('gattserverdisconnected')); }
  }
  window.__dev = null;
  Object.defineProperty(navigator, 'bluetooth', { value: {
    getAvailability: async () => true,
    requestDevice: async opts => { window.__reqOpts = opts; return (window.__dev = window.__dev || new Dev()); },
  }});
})();
"""

async def touch(page, sel, pid, x0, y0, path, hold_ms=0):
    """Synthetic multi-touch drag on a stick zone: pointerdown at (x0,y0) relative to the zone centre."""
    await page.evaluate("""([sel, pid, x0, y0, path]) => {
      const z = document.querySelector(sel), r = z.getBoundingClientRect();
      const cx = r.left + r.width / 2, cy = r.top + r.height / 2;
      const ev = (type, x, y) => z.dispatchEvent(new PointerEvent(type, { pointerId: pid, clientX: cx + x, clientY: cy + y, bubbles: true, pointerType: 'touch', isPrimary: pid === 11 }));
      ev('pointerdown', x0, y0);
      for (const [x, y] of path) ev('pointermove', x0 + x, y0 + y);
    }""", [sel, pid, x0, y0, path])

async def lift(page, sel, pid):
    await page.evaluate("""([sel, pid]) => document.querySelector(sel).dispatchEvent(new PointerEvent('pointerup', { pointerId: pid, bubbles: true, pointerType: 'touch' }))""", [sel, pid])

async def hold_arm(page, ms=650):
    box = await page.locator('#armBtn').bounding_box()
    await page.mouse.move(box['x'] + box['width'] / 2, box['y'] + box['height'] / 2)
    await page.mouse.down(); await page.wait_for_timeout(ms); await page.mouse.up()

async def text(page, sel): return (await page.locator(sel).inner_text()).strip()

async def main():
    async with async_playwright() as p:
        browser = await p.chromium.launch(executable_path="/usr/bin/google-chrome", args=["--no-sandbox"])
        phone = dict(viewport={"width": 915, "height": 412}, device_scale_factor=2, is_mobile=True, has_touch=True)

        # ------------------------------------------------------------ part 1: demo
        print("== demo car")
        ctx = await browser.new_context(**phone)
        page = await ctx.new_page()
        errors = []
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
        await page.goto(URL)
        await page.wait_for_timeout(300)
        await page.screenshot(path=f"{OUT}/1_offline.png")
        check(await text(page, '#state') == 'OFFLINE', 'offline at start')

        await page.click('#demoBtn')
        await page.wait_for_timeout(600)
        check(await text(page, '#state') == 'DISARMED', 'demo connected, disarmed')
        check(await text(page, '#speedVal') == '60%', 'speed shown from car')

        # stale stick: arm refused while throttle pushed
        await touch(page, '#zoneL', 11, 0, 40, [(0, -60), (0, -120)])
        await page.wait_for_timeout(100)
        await hold_arm(page)
        await page.wait_for_timeout(900)
        check(await text(page, '#state') == 'DISARMED', 'not armed with throttle pushed')
        check('centre' in (await text(page, '#msg')).lower(), 'message asks to centre sticks: ' + await text(page, '#msg'))
        await lift(page, '#zoneL', 11)
        await page.wait_for_timeout(100)

        await hold_arm(page)
        await page.wait_for_timeout(300)
        check(await text(page, '#state') == 'ARMED', 'armed after hold')
        # two thumbs: left stick up 70 %, right stick right 50 %
        await touch(page, '#zoneL', 11, 0, 30, [(0, -40), (0, -200)])  # past the edge -> full throttle
        await touch(page, '#zoneR', 12, -20, 0, [(30, 0), (45, 0)])
        await page.wait_for_timeout(900)
        await page.screenshot(path=f"{OUT}/2_driving.png")
        thr = await text(page, '#valL'); steer = await text(page, '#valR')
        wl = await text(page, '#wheelLv'); wr = await text(page, '#wheelRv')
        print("   sticks:", thr, "|", steer, "  wheels:", wl, wr)
        check(thr == 'FWD 100%', 'full throttle readout ' + thr)
        check(steer.startswith('R '), 'steer right readout ' + steer)
        check(wl == '+60%' and wr.startswith('+') and int(wr[1:-1]) < 60, f'wheels show right turn {wl} {wr}')
        lat = await text(page, '#ping'); link = await text(page, '#link'); batt = await text(page, '#battText')
        print("   latency", lat, " link", link, " battery", batt)
        check(lat.endswith('ms'), 'latency shown')
        check(link.startswith(('48/', '49/', '50/', '51/')), 'link rate ~50 Hz: ' + link)
        check('%' in batt and 'V' in batt, 'battery shown')

        # trim from the main screen
        await page.click('[data-adj="trim"][data-d="1"]'); await page.wait_for_timeout(120)
        await page.click('[data-adj="trim"][data-d="1"]'); await page.wait_for_timeout(500)
        check(await text(page, '#trimVal') == 'R +2%', 'trim +2 ' + await text(page, '#trimVal'))
        check(await page.evaluate("App.link.car.cfg.trim") == 2, 'demo car got trim 2')
        await page.click('[data-adj="speed"][data-d="10"]'); await page.wait_for_timeout(500)
        check(await page.evaluate("App.link.car.cfg.maxSpeed") == 70, 'speed +10 -> 70')

        # release sticks -> wheels go to 0
        await lift(page, '#zoneL', 11); await lift(page, '#zoneR', 12)
        await page.wait_for_timeout(600)
        check(await text(page, '#wheelLv') == '0', 'released sticks stop the car')

        # link stall: drop all packets -> failsafe in the car, shown in the app
        await touch(page, '#zoneL', 11, 0, 30, [(0, -150)])
        await page.wait_for_timeout(500)
        await page.evaluate("App.link.sendControl = () => true; 0")  # packets silently lost
        await page.wait_for_timeout(450)
        check(await text(page, '#state') == 'FAILSAFE', 'failsafe shown: ' + await text(page, '#state'))
        await page.screenshot(path=f"{OUT}/3_failsafe.png")
        await page.evaluate("delete App.link.sendControl; 0")  # back to the real method
        await page.wait_for_timeout(400)
        check(await text(page, '#state') == 'CENTRE STICKS', 'centre sticks after failsafe: ' + await text(page, '#state'))
        await lift(page, '#zoneL', 11); await page.wait_for_timeout(300)
        check(await text(page, '#state') == 'ARMED', 'armed again after centring')

        # radius steering: full throttle + full right stick, tightest radius 0.10 m
        await page.locator('#radius').fill('10'); await page.wait_for_timeout(100)
        check(await text(page, '#radiusVal') == '0.10 m', 'radius slider shows 0.10 m')
        await touch(page, '#zoneL', 11, 0, 30, [(0, -200)])
        await touch(page, '#zoneR', 12, -20, 0, [(200, 0)])
        await page.wait_for_timeout(900)
        wl = await text(page, '#wheelLv'); wr = await text(page, '#wheelRv')
        print("   radius 0.10 m, full throttle + full right:", wl, wr, "|", await text(page, '#valR'))
        # speed limit is 70 % and trim +2 % from the steps above: outer 70, inner 70 x 0.143 x 0.98 = 10
        check(wl == '+70%' and wr == '+10%', f'tight arc, inner wheel slow but still forward: {wl} {wr}')
        check(await text(page, '#valR') == 'R 0.10 m', 'steer readout shows the radius')
        await page.locator('#radius').fill('100'); await page.wait_for_timeout(700)
        wr = await text(page, '#wheelRv')
        check(wr == '+59%', 'radius 1.00 m: gentle arc (70 x 0.86 x 0.98) ' + wr)
        await lift(page, '#zoneL', 11); await page.wait_for_timeout(600)
        check(await text(page, '#wheelLv') == '0' and await text(page, '#wheelRv') == '0', 'no throttle -> no turning, even with full steer')
        await lift(page, '#zoneR', 12)
        b = await page.locator('#rotR').bounding_box()
        await page.mouse.move(b['x'] + 20, b['y'] + 20); await page.mouse.down(); await page.wait_for_timeout(700)
        wl = await text(page, '#wheelLv'); wr = await text(page, '#wheelRv')
        print("   rotate right held:", wl, wr)
        check(wl == '+32%' and wr == '-31%', f'rotate right spins on the spot (45 % of 70 %): {wl} {wr}')
        await page.screenshot(path=f"{OUT}/15_rotate.png")
        await page.mouse.up(); await page.wait_for_timeout(600)
        check(await text(page, '#wheelLv') == '0', 'rotation stops on release')
        await page.locator('#radius').fill('50')

        # STOP
        await page.click('#stopBtn'); await page.wait_for_timeout(400)
        check(await text(page, '#state') == 'DISARMED', 'STOP disarms')
        check('STOP' in await text(page, '#msg'), 'STOP message: ' + await text(page, '#msg'))

        # settings sheet
        await page.click('#setBtn'); await page.wait_for_timeout(300)
        await page.screenshot(path=f"{OUT}/4_settings.png")
        await page.locator('#cMinDuty').fill('120'); await page.wait_for_timeout(400)
        check(await page.evaluate("App.link.car.cfg.minDuty") == 120, 'PWM slider -> car')
        await page.click('#modeSeg button[data-mode="tank"]'); await page.wait_for_timeout(100)
        await page.click('#closeSheet'); await page.wait_for_timeout(300)
        check(await text(page, '#labelL') == 'LEFT WHEEL', 'tank labels: ' + await text(page, '#labelL'))
        await page.screenshot(path=f"{OUT}/5_tank.png")
        await page.evaluate("S.mode='single'; applyMode()"); await page.wait_for_timeout(200)
        await page.screenshot(path=f"{OUT}/6_single.png")
        await page.evaluate("S.mode='dual'; saveApp(); applyMode()")
        await page.click('#setBtn'); await page.click('#cReset'); await page.click('#cReset'); await page.wait_for_timeout(500)
        check(await page.evaluate("App.link.car.cfg.minDuty") == 90 and await page.evaluate("App.carCfg.minDuty") == 90, 'reset car settings')
        await page.click('#closeSheet')

        await page.set_viewport_size({"width": 412, "height": 915})
        await page.wait_for_timeout(300)
        await page.screenshot(path=f"{OUT}/7_portrait.png")
        check(not errors, 'no JS errors in demo: ' + "; ".join(errors))
        await ctx.close()

        # ------------------------------------------------- part 2: fake Web Bluetooth
        print("== Web Bluetooth path (fake device, Android one-op rule)")
        ctx = await browser.new_context(**phone)
        await ctx.add_init_script(FAKE_BT)
        page = await ctx.new_page()
        errors = []
        page.on("pageerror", lambda e: errors.append(str(e)))
        await page.goto(URL); await page.wait_for_timeout(200)
        await page.click('#connBig'); await page.wait_for_timeout(700)
        opts = await page.evaluate("window.__reqOpts")
        check(opts['filters'][0]['services'][0] == '7e1a0001-3c5d-4b8e-9f21-6a4c2d8e1b70', 'chooser filters on the car service')
        check(await text(page, '#connText') == 'ESP32-Car', 'pill shows device name')
        check(await text(page, '#state') == 'DISARMED', 'BLE connected')
        await hold_arm(page); await page.wait_for_timeout(300)
        check(await text(page, '#state') == 'ARMED', 'armed over BLE')
        await touch(page, '#zoneL', 11, 0, 30, [(0, -150)])
        # hammer settings while driving: every write must wait its turn (no overlaps)
        for _ in range(6):
            await page.click('[data-adj="trim"][data-d="-1"]'); await page.wait_for_timeout(90)
        await page.wait_for_timeout(1200)
        bt = await page.evaluate("window.__bt")
        print("   gatt ops", bt['ops'], "control writes", bt['writes'], "config writes", bt['cfgWrites'], "overlaps", bt['overlaps'])
        check(bt['overlaps'] == 0, 'no overlapping GATT operations')
        check(await page.evaluate("window.__dev.car.cfg.trim") == -6, 'trim -6 reached the car')
        rx = await page.evaluate("window.__dev.car.rxRate")
        check(rx >= 40, f'control rate kept up during config writes ({rx}/s)')
        check(await text(page, '#wheelLv') != '0', 'still driving')

        # link drop -> car stops, app reconnects by itself, comes back disarmed
        await page.evaluate("window.__btRefuse = true; window.__dev.drop()")
        await page.wait_for_timeout(300)
        check('Reconnecting' in await text(page, '#connText'), 'reconnecting: ' + await text(page, '#connText'))
        await page.screenshot(path=f"{OUT}/8_reconnecting.png")
        await page.evaluate("window.__btRefuse = false")
        await page.wait_for_timeout(2500)
        check(await text(page, '#connText') == 'ESP32-Car', 'reconnected: ' + await text(page, '#connText'))
        check(await text(page, '#state') == 'DISARMED', 'disarmed after reconnect: ' + await text(page, '#state'))
        await lift(page, '#zoneL', 11)
        await page.click('#setBtn'); await page.click('#sheetDisconnect'); await page.wait_for_timeout(300)
        check(await text(page, '#connText') == 'Connect', 'user disconnect -> idle, no reconnect')
        await page.wait_for_timeout(1500)
        check(await page.evaluate("window.__bt.connects") == 3, 'no reconnect after user disconnect (connects=%s)' % await page.evaluate("window.__bt.connects"))
        check(not errors, 'no JS errors in BLE path: ' + "; ".join(errors))
        await browser.close()

    print(f"\n{passes} passed, {len(fails)} failed")
    sys.exit(1 if fails else 0)

asyncio.run(main())
