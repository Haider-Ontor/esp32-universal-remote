// Loads the PROTO object out of app/index.html so tests use the app's real code.
const fs = require('fs');
const path = require('path');
const vm = require('vm');

function loadProto() {
  const html = fs.readFileSync(path.join(__dirname, '..', '..', 'app', 'index.html'), 'utf8');
  const m = html.match(/<script id="proto">([\s\S]*?)<\/script>/);
  if (!m) throw new Error('proto script not found');
  const ctx = {};
  vm.createContext(ctx);
  vm.runInContext(m[1] + '\nthis.PROTO = PROTO;', ctx);
  return ctx.PROTO;
}
module.exports = { loadProto };
