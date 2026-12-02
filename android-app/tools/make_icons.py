"""Renders the launcher icons and splash images for the Android app.
Run from android-app/:  python3 tools/make_icons.py   (needs playwright + Pillow)"""
import asyncio, glob, io, os
from PIL import Image
from playwright.async_api import async_playwright

BG = "#0b0f14"
RES = os.path.join(os.path.dirname(__file__), "..", "android", "app", "src", "main", "res")

# Joystick: blue ring, knob pushed up-right, green "armed" LED. 108-unit canvas,
# artwork kept inside the adaptive-icon safe zone (central 66 units).
MARK = """
<defs>
  <radialGradient id="k" cx="38%" cy="32%" r="70%"><stop offset="0" stop-color="#9adcff"/><stop offset="1" stop-color="#1e88e5"/></radialGradient>
  <radialGradient id="g" cx="50%" cy="50%" r="50%"><stop offset="0" stop-color="#3fb6ff" stop-opacity=".35"/><stop offset="1" stop-color="#3fb6ff" stop-opacity="0"/></radialGradient>
</defs>
<circle cx="54" cy="56" r="27" fill="url(#g)"/>
<circle cx="54" cy="56" r="24" fill="none" stroke="#3fb6ff" stroke-width="4" stroke-opacity=".9"/>
<rect x="49" y="40" width="10" height="32" rx="5" fill="#3fb6ff" fill-opacity=".18"/>
<circle cx="60" cy="49" r="13" fill="url(#k)"/>
<circle cx="74" cy="36" r="4" fill="#22c55e"/>
"""

def svg(size, background=None, shape="none", scale=1.0):
    bg = ""
    if background and shape == "square":
        bg = f'<rect width="108" height="108" rx="22" fill="{background}"/>'
    elif background and shape == "circle":
        bg = f'<circle cx="54" cy="54" r="54" fill="{background}"/>'
    elif background:
        bg = f'<rect width="108" height="108" fill="{background}"/>'
    t = 54 * (1 - scale)
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{size}" height="{size}" viewBox="0 0 108 108">{bg}'
            f'<g transform="translate({t} {t}) scale({scale})">{MARK}</g></svg>')

async def render(page, markup, size):
    await page.set_viewport_size({"width": size, "height": size})
    await page.set_content(f'<html><body style="margin:0;background:transparent">{markup}</body></html>')
    png = await page.screenshot(omit_background=True, clip={"x": 0, "y": 0, "width": size, "height": size})
    return Image.open(io.BytesIO(png)).convert("RGBA")

async def main():
    async with async_playwright() as p:
        b = await p.chromium.launch(executable_path="/usr/bin/google-chrome", args=["--no-sandbox"])
        page = await b.new_page()
        for d, fg, legacy in [("mdpi", 108, 48), ("hdpi", 162, 72), ("xhdpi", 216, 96), ("xxhdpi", 324, 144), ("xxxhdpi", 432, 192)]:
            folder = os.path.join(RES, f"mipmap-{d}")
            (await render(page, svg(fg), fg)).save(os.path.join(folder, "ic_launcher_foreground.png"))
            # legacy icons (Android 7 and older): the mark scaled up to fill more of the tile
            (await render(page, svg(legacy, BG, "square", 1.3), legacy)).save(os.path.join(folder, "ic_launcher.png"))
            (await render(page, svg(legacy, BG, "circle", 1.3), legacy)).save(os.path.join(folder, "ic_launcher_round.png"))
        big = await render(page, svg(512, None, "none", 1.5), 512)
        for f in glob.glob(os.path.join(RES, "drawable*", "splash.png")):
            w, h = Image.open(f).size
            img = Image.new("RGBA", (w, h), BG)
            s = int(min(w, h) * 0.45)
            mark = big.resize((s, s), Image.LANCZOS)
            img.alpha_composite(mark, ((w - s) // 2, (h - s) // 2))
            img.convert("RGB").save(f)
        await b.close()
    print("icons and splash images written")

asyncio.run(main())
