// Builds www/ for the Android app from the one shared UI file, ../app/index.html:
//   www/index.html     = app/index.html + <script src="native-ble.js">
//   www/native-ble.js  = src/native-ble.js bundled with the Capacitor BLE plugin
import { build } from 'esbuild';
import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';

const here = dirname(fileURLToPath(import.meta.url));
const www = join(here, 'www');
mkdirSync(www, { recursive: true });

let html = readFileSync(join(here, '..', 'app', 'index.html'), 'utf8');
const marker = '<script id="proto">';
if (!html.includes(marker)) throw new Error('app/index.html: <script id="proto"> not found');
html = html.replace(marker, '<script src="native-ble.js"></script>\n' + marker);
writeFileSync(join(www, 'index.html'), html);

await build({
  entryPoints: [join(here, 'src', 'native-ble.js')],
  outfile: join(www, 'native-ble.js'),
  bundle: true,
  format: 'iife',
  target: 'chrome89',
  minify: true,
  legalComments: 'none',
});
console.log('www/ built: index.html + native-ble.js');
