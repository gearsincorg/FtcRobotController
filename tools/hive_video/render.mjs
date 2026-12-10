// Renders The Hive's two-robot animation (tools/planner/hive.html) to MP4 videos, one auto run per "sequence", played
// one after the other with a title card and a clock.  The drawing is The Hive's own: this script opens hive.html in
// headless Chrome, steps its clock frame by frame and copies its map canvas into a 1920 x 1080 frame.
//
//   node tools/hive_video/render.mjs                 (from the repo root; about 3 minutes; Sequences A, B and C)
//   node tools/hive_video/render.mjs --set preload   (Corner preload and Front preload)
//   node tools/hive_video/render.mjs --fps 30 --out doc/AutoSequences
//   node tools/hive_video/render.mjs --preview SOME_DIR   (three stills per sequence, no video)
//
// Needs: Node 18+ (built-in WebSocket / fetch), Google Chrome or Microsoft Edge installed, and Python 3 with
// opencv-python and numpy (tools/hive_video/encode.py writes the MP4s through Windows' own H.264 encoder).
// Writes <out>_720.mp4 (1280 x 720).  Add --1080 to also write <out>_1080.mp4 (1920 x 1080).
//
// The sequences are in SETS below: the plans (tools/plans/<name>.json) and each one's start delay.  Every shoot
// is Good (The Hive's default), and the hive settings are The Hive's defaults (hive_sim.js DEFAULTS).
import { spawn, spawnSync } from 'node:child_process';
import http from 'node:http';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

// The videos this script can make (--set NAME, default abc): the file it writes and its sequences, played in order.
const SETS = {
  abc: { out: 'doc/AutoSequences', sequences: [
    { title: 'Sequence A', robots: [{ plan: 'A-Garden', delayS: 0 }, { plan: 'A-Loading', delayS: 0 }] },
    { title: 'Sequence B', robots: [{ plan: 'B-Garden-Garden', delayS: 0 }, { plan: 'B-Garden-Center', delayS: 20 }] },
    { title: 'Sequence C', robots: [{ plan: 'C-Garden', delayS: 0 }, { plan: 'C-Loading', delayS: 0 }] },
  ] },
  preload: { out: 'doc/PreloadSequences', sequences: [
    { title: 'Corner preload', robots: [{ plan: 'Park-Left', delayS: 0 }, { plan: 'Garden-Corner-Preload', delayS: 0 }] },
    { title: 'Front preload', robots: [{ plan: 'Park-across-left', delayS: 0 }, { plan: 'Garden-Alliance-Preload', delayS: 0 }] },
  ] },
};
const TITLE_S = 2.5, END_HOLD_S = 2.0;   // title card at t = 0, then the run, then a pause on the last frame

const args = process.argv.slice(2), arg = (k, d) => { const i = args.indexOf(k); return i >= 0 ? args[i + 1] : d; };
const FPS = +arg('--fps', 30);
const HERE = path.dirname(fileURLToPath(import.meta.url)), ROOT = path.resolve(HERE, '..', '..');
const SET = SETS[arg('--set', 'abc')];
if (!SET) { console.error('--set must be one of: ' + Object.keys(SETS).join(', ')); process.exit(1); }
const SEQUENCES = SET.sequences;
const OUT = path.resolve(ROOT, arg('--out', SET.out));
const PREVIEW = arg('--preview', null) && path.resolve(arg('--preview'));   // --preview DIR: stills only

// ---------- a static file server at the repo root (The Hive lists tools/plans/ from a directory page) ----------
const TYPES = { '.html': 'text/html', '.js': 'text/javascript', '.json': 'application/json', '.css': 'text/css', '.png': 'image/png' };
const server = http.createServer((req, res) => {
  const p = path.join(ROOT, decodeURIComponent(new URL(req.url, 'http://x').pathname));
  if (!p.startsWith(ROOT)) { res.writeHead(403); res.end(); return; }
  fs.stat(p, (err, st) => {
    if (err) { res.writeHead(404); res.end(); return; }
    if (st.isDirectory()) {
      const list = fs.readdirSync(p).map(f => `<a href="${encodeURIComponent(f)}">${f}</a>`).join('\n');
      res.writeHead(200, { 'Content-Type': 'text/html' }); res.end(list); return;
    }
    res.writeHead(200, { 'Content-Type': TYPES[path.extname(p)] || 'application/octet-stream' });
    fs.createReadStream(p).pipe(res);
  });
});
await new Promise(r => server.listen(0, '127.0.0.1', r));
const PORT = server.address().port;

// ---------- headless Chrome over the DevTools protocol ----------
const CHROMES = [
  process.env.CHROME,
  'C:/Program Files/Google/Chrome/Application/chrome.exe',
  'C:/Program Files (x86)/Google/Chrome/Application/chrome.exe',
  'C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe',
  'C:/Program Files/Microsoft/Edge/Application/msedge.exe',
  '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome',
  '/usr/bin/google-chrome', '/usr/bin/chromium', '/usr/bin/chromium-browser',
].filter(Boolean);
const chromePath = CHROMES.find(p => fs.existsSync(p));
if (!chromePath) { console.error('No Chrome or Edge found (set CHROME=path)'); process.exit(1); }
const profile = fs.mkdtempSync(path.join(os.tmpdir(), 'hivevideo-'));
const chrome = spawn(chromePath, ['--headless=new', '--remote-debugging-port=0', `--user-data-dir=${profile}`, '--no-first-run',
  '--no-default-browser-check', '--hide-scrollbars', '--force-device-scale-factor=1', '--window-size=1920,1200', 'about:blank'], { stdio: 'ignore' });
let wsPort = 0;
for (let i = 0; i < 100 && !wsPort; i++) {
  await new Promise(r => setTimeout(r, 100));
  try { wsPort = +fs.readFileSync(path.join(profile, 'DevToolsActivePort'), 'utf8').split('\n')[0]; } catch (e) {}
}
if (!wsPort) { console.error('Chrome did not start'); chrome.kill(); process.exit(1); }
const target = (await (await fetch(`http://127.0.0.1:${wsPort}/json/list`)).json()).find(t => t.type === 'page');
const ws = new WebSocket(target.webSocketDebuggerUrl);
await new Promise((r, j) => { ws.onopen = r; ws.onerror = j; });
let nextId = 1; const pending = new Map();
ws.onmessage = m => { const d = JSON.parse(m.data); if (d.id && pending.has(d.id)) { const { r, j } = pending.get(d.id); pending.delete(d.id); d.error ? j(new Error(d.error.message)) : r(d.result); } };
const send = (method, params = {}) => new Promise((r, j) => { const id = nextId++; pending.set(id, { r, j }); ws.send(JSON.stringify({ id, method, params })); });
const evaluate = async (expr) => {
  const out = await send('Runtime.evaluate', { expression: expr, awaitPromise: true, returnByValue: true });
  if (out.exceptionDetails) throw new Error(out.exceptionDetails.exception?.description || out.exceptionDetails.text);
  return out.result.value;
};
const cleanup = () => { try { ws.close(); } catch (e) {} chrome.kill(); server.close(); try { fs.rmSync(profile, { recursive: true, force: true }); } catch (e) {} };

try {
  await send('Page.enable');
  await send('Emulation.setEmulatedMedia', { features: [{ name: 'prefers-color-scheme', value: 'light' }] });
  await send('Emulation.setDeviceMetricsOverride', { width: 1920, height: 1200, deviceScaleFactor: 1, mobile: false });
  // The Hive keeps its settings in localStorage: start on sequence 1, red wall at the bottom (a landscape map), all Good.
  const first = { rot: true, robots: SEQUENCES[0].robots.map(r => ({ ...r })), shots: {} };
  await send('Page.addScriptToEvaluateOnNewDocument', { source: `try { if (!sessionStorage.getItem('vid')) { sessionStorage.setItem('vid', '1'); localStorage.setItem('hiveState', ${JSON.stringify(JSON.stringify(first))}); } } catch (e) {}` });
  await send('Page.navigate', { url: `http://127.0.0.1:${PORT}/tools/planner/hive.html` });
  const waitFor = async (expr, what) => {
    for (let i = 0; i < 200; i++) { try { if (await evaluate(expr)) return; } catch (e) {} await new Promise(r => setTimeout(r, 100)); }
    throw new Error('timed out waiting for ' + what);
  };
  await waitFor(`typeof res !== 'undefined' && res && loaded[0] && loaded[1]`, 'The Hive to load the plans');
  await evaluate(fs.readFileSync(path.join(HERE, 'frame.js'), 'utf8'));

  const frameDir = fs.mkdtempSync(path.join(os.tmpdir(), 'hiveframes-'));
  let n = 0;
  const grab = async (expr) => {
    const url = await evaluate(expr);
    fs.writeFileSync(path.join(frameDir, String(n++).padStart(6, '0') + '.jpg'), Buffer.from(url.slice(url.indexOf(',') + 1), 'base64'));
  };
  for (const seq of SEQUENCES) {
    const info = await evaluate(`__vid.load(${JSON.stringify(seq)})`);
    for (const r of info.robots) if (!r.loaded) throw new Error(`plan ${r.plan} did not load (is it in tools/plans?)`);
    console.log(`${seq.title}: ${info.robots.map(r => r.plan + (r.delayS ? ` (delay ${r.delayS} s)` : '')).join(' + ')}, ${info.end.toFixed(1)} s` +
      (info.warnings.length ? `\n  warnings: ${info.warnings.join(' | ')}` : ''));
    if (PREVIEW) {   // a few stills per sequence, no video
      fs.mkdirSync(PREVIEW, { recursive: true });
      for (const [tag, t, card] of [['title', 0, 1], ['mid', info.end / 2, 0], ['end', info.end, 0]]) {
        const url = await evaluate(`__vid.frame(${t}, ${card})`);
        fs.writeFileSync(path.join(PREVIEW, `${seq.title.replace(/\W+/g, '_')}_${tag}.jpg`), Buffer.from(url.slice(url.indexOf(',') + 1), 'base64'));
      }
      continue;
    }
    const total = Math.round((TITLE_S + info.end + END_HOLD_S) * FPS);
    for (let k = 0; k < total; k++) {
      const s = k / FPS, t = Math.max(0, Math.min(info.end, s - TITLE_S));
      const card = s < TITLE_S ? Math.min(1, (TITLE_S - s) / 0.4) : 0;   // fades out over its last 0.4 s
      await grab(`__vid.frame(${t}, ${card})`);
    }
  }
  if (PREVIEW) { console.log('stills in ' + PREVIEW); fs.rmSync(frameDir, { recursive: true, force: true }); }
  else {
  console.log(`${n} frames; encoding...`);
  const py = process.platform === 'win32' ? 'python' : 'python3';
  const enc = spawnSync(py, [path.join(HERE, 'encode.py'), frameDir, OUT, String(FPS), ...(args.includes('--1080') ? ['--1080'] : [])], { stdio: 'inherit' });
  fs.rmSync(frameDir, { recursive: true, force: true });
  if (enc.status !== 0) throw new Error('encode.py failed');
  }
} finally { cleanup(); }
