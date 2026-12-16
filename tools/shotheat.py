"""Heat map of where the drivers shoot from in teleop, from the shooter logs.

    python tools/shotheat.py            read every teleop log and write BiobuzzLogs/web/shot_heatmap.html (commit it
                                        in BiobuzzLogs); prints the busiest spots
    python tools/shotheat.py --opmode GFORCE_Auto   the same for another opmode's logs (page shot_heatmap_<opmode>.html)

Source: each log's CSV in BiobuzzLogs/logs/ if it is there, else the rows embedded in its page in BiobuzzLogs/web/
(the CSVs are git-ignored, so a PC that didn't pull them still has the pages).  Only FULL_LOG runs have the pose
(x, y, vx, vy); TINY_LOG runs only have the distance, so they count in the distance chart but not on the map.

A volley is one pull of shoot: a stretch with shoot_held set in which the gate opened.  Its place is the pose when the
gate first opened; its balls are the ball-count drops while shoot was held (and up to TAIL_S after release, because
the count is debounced).  Each ball also gets the pose of the loop its drop was seen in.
"""
import argparse
import json
import math
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from shotlog import LOGS, WEB, is_shooter_log, read_rows  # noqa: E402

TAIL_S = 0.4          # s after shoot is released that a ball-count drop still counts for the volley
STILL_IN_S = 10       # in/s: slower than this is a standing shot (field.js SHOT.STILL_IN_S)
HIVE_MID_Y = 72       # field.js: below it the robot is at the garden end
GOALS = [(59.375, 55.5), (59.375, 88.5)]   # ShooterSubsystem RED_GOAL_AUDIENCE / FAR (garden, loading)
DRILL_MIN_VOLLEYS, DRILL_FRAC, DRILL_IN = 5, 0.6, 8
EMBED = re.compile(r"const R = (\[.*?\]);\n", re.S)


def sessions(opmode):
    """(stamp, rows, source) for every log of the opmode, CSV preferred over the page."""
    found = {}
    for page in sorted(WEB.glob(f"{opmode}_*.html")):
        found[page.stem] = page
    for csv_path in sorted(LOGS.glob(f"{opmode}_*.csv")):
        found[csv_path.stem] = csv_path
    for stem in sorted(found):
        src = found[stem]
        if src.suffix == ".csv":
            if not is_shooter_log(src):
                continue
            rows = read_rows(src)
        else:
            m = EMBED.search(src.read_text(encoding="utf-8"))
            if not m:
                continue
            rows = json.loads(m.group(1))
        if rows:
            yield stem.rsplit("_", 1)[1], rows, src.suffix[1:]


def volleys(rows):
    """The volleys in one log (see the module comment)."""
    has_pose = "x" in rows[0]
    out, cur, prev, released = [], None, None, None

    def num(r, k):
        v = r.get(k)
        return float(v) if isinstance(v, (int, float)) or (isinstance(v, str) and v) else 0.0

    def close():
        cur["ms"] = round((cur.pop("end") - cur["t"]) * 1000)
        if not has_pose:
            cur.pop("ballXY")
        out.append(cur)

    for r in rows:
        t, held = num(r, "t_s"), num(r, "shoot_held") > 0.5
        # the volley ends TAIL_S after release, or sooner when shoot is pulled again (a new volley)
        if cur is not None and released is not None and (held or t - released > TAIL_S):
            close()
            cur, released = None, None
        if held and cur is None and num(r, "gate_open") > 0.5:
            cur = {"t": round(t, 2), "dist": round(num(r, "dist_in"), 1), "balls": 0, "ballXY": [], "end": t}
            if has_pose:
                x, y = num(r, "x"), num(r, "y")
                cur.update(x=round(x, 1), y=round(y, 1), h=round(num(r, "heading_deg")),
                           v=round(math.hypot(num(r, "vx"), num(r, "vy")), 1))
                gx, gy = GOALS[1 if y >= HIVE_MID_Y else 0]
                cur["side"] = "loading" if y >= HIVE_MID_Y else "garden"
                # angle off the goal's front: the goals face their own end (garden -y, loading +y)
                cur["ang"] = round(math.degrees(math.atan2(x - gx, abs(y - gy))) if y != gy else 90.0)
            released = None
        if cur is not None:
            if prev is not None and num(r, "balls") < num(prev, "balls"):
                n = int(round(num(prev, "balls") - num(r, "balls")))
                cur["balls"] += n
                cur["end"] = t
                if has_pose:
                    cur["ballXY"] += [[round(num(r, "x"), 1), round(num(r, "y"), 1)]] * n
            if not held and released is None:
                released = t
        prev = r
    if cur is not None:
        close()
    return [v for v in out if v["balls"] > 0]


def is_drill(vs):
    """True for a test run, not driving: DRILL_MIN_VOLLEYS+ volleys, DRILL_FRAC of them standing within DRILL_IN of
    the run's median spot (e.g. the 2026-12-07 transfer power runs, every volley from about (56, 9))."""
    if len(vs) < DRILL_MIN_VOLLEYS:
        return False
    mx = sorted(v["x"] for v in vs)[len(vs) // 2]
    my = sorted(v["y"] for v in vs)[len(vs) // 2]
    near = sum(1 for v in vs if v["v"] < STILL_IN_S and math.hypot(v["x"] - mx, v["y"] - my) < DRILL_IN)
    return near >= DRILL_FRAC * len(vs)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--opmode", default="GFORCE_Teleop")
    a = ap.parse_args()
    data, total_v, pose_v = [], 0, 0
    for stamp, rows, src in sessions(a.opmode):
        vs = volleys(rows)
        if not vs:
            continue
        has_pose = "x" in vs[0]
        total_v += len(vs)
        pose_v += len(vs) if has_pose else 0
        data.append({"s": stamp, "src": src, "pose": has_pose, "dur": round(float(rows[-1]["t_s"])), "v": vs,
                     "drill": has_pose and is_drill(vs)})
    if not data:
        sys.exit(f"no {a.opmode} logs with shots in {LOGS} or {WEB}")
    name = "shot_heatmap.html" if a.opmode == "GFORCE_Teleop" else f"shot_heatmap_{a.opmode}.html"
    out = WEB / name
    page = PAGE.replace("__DATA__", json.dumps(data, separators=(",", ":"))).replace("__OPMODE__", a.opmode)
    out.write_text(page, encoding="utf-8")
    balls = sum(v["balls"] for d in data for v in d["v"])
    print(f"{len(data)} log(s) with shots, {total_v} volleys ({balls} balls); {pose_v} volleys have the pose")
    drills = [d["s"] for d in data if d["drill"]]
    if drills:
        print(f"Drill runs (off by default on the page, left out below): {', '.join(drills)}")
    # busiest 6 in cells, by balls
    cells = {}
    for d in data:
        if d["drill"]:
            continue
        for v in d["v"]:
            for x, y in v.get("ballXY", []):
                k = (int(x // 6) * 6, int(y // 6) * 6)
                cells[k] = cells.get(k, 0) + 1
    if cells:
        print("Busiest 6 in cells (balls): " + ", ".join(f"x {x}-{x + 6} y {y}-{y + 6}: {n}"
                                                       for (x, y), n in sorted(cells.items(), key=lambda c: -c[1])[:8]))
    print(f"Page: {out}")


PAGE = r"""<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Shot heat map (__OPMODE__)</title>
<style>
  :root { --bg:#ffffff; --fg:#1f2328; --muted:#6b7280; --line:#e5e7eb; --grid:#eef0f3; --field:#fafafa;
          --art:#9ca3af; --hive:#6b7280; --goal:#d03b3b; --dot:#1f2328; --chip:#f3f4f6; --chipOn:#1b64be;
          --bar:#2370cd; --link:#2563eb; }
  @media (prefers-color-scheme: dark) {
    :root { --bg:#191919; --fg:#e5e7eb; --muted:#9ca3af; --line:#30343b; --grid:#24272c; --field:#1f2125;
            --art:#6b7280; --hive:#9ca3af; --goal:#f06363; --dot:#f3f4f6; --chip:#24272c; --chipOn:#519ced;
            --bar:#519ced; --link:#60a5fa; }
  }
  body { margin:0; padding:16px; background:var(--bg); color:var(--fg); font:14px system-ui,sans-serif; }
  h1 { font-size:18px; margin:0 0 4px; }  .sub { color:var(--muted); margin:0 0 12px; max-width:1100px; }
  h2 { font-size:15px; margin:18px 0 6px; }
  a { color:var(--link); }
  .filters { display:flex; flex-wrap:wrap; gap:14px; align-items:center; margin-bottom:10px; }
  .filters label { color:var(--muted); margin-right:4px; }
  .chips { display:flex; flex-wrap:wrap; gap:4px; }
  .chip { border:1px solid var(--line); background:var(--chip); color:var(--fg); border-radius:12px;
          padding:2px 9px; cursor:pointer; font:13px system-ui; }
  .chip.on { background:var(--chipOn); border-color:var(--chipOn); color:#fff; }
  select { font:13px system-ui; background:var(--chip); color:var(--fg); border:1px solid var(--line); border-radius:6px; padding:2px 4px; }
  .row { display:flex; flex-wrap:wrap; gap:24px; align-items:flex-start; }
  #map { position:relative; }
  canvas { display:block; }
  #tip { position:absolute; pointer-events:none; background:var(--bg); color:var(--fg); border:1px solid var(--line);
         border-radius:6px; padding:6px 8px; font:12px system-ui; white-space:nowrap; display:none;
         box-shadow:0 2px 8px rgba(0,0,0,.15); }
  .legend { display:flex; align-items:center; gap:8px; color:var(--muted); font-size:12px; margin-top:6px; }
  .ramp { width:160px; height:10px; border-radius:2px; }
  table { border-collapse:collapse; }
  th, td { text-align:left; padding:4px 10px; border-bottom:1px solid var(--line); white-space:nowrap; font-variant-numeric:tabular-nums; }
  th { color:var(--muted); font-weight:600; }  td.num, th.num { text-align:right; }
  details { margin-top:14px; }  summary { cursor:pointer; color:var(--muted); }
  .note { color:var(--muted); font-size:12px; max-width:560px; }
</style></head><body>
<h1>Where we shoot from (__OPMODE__)</h1>
<p class="sub">Every volley in the shooter logs: one pull of shoot in which the gate opened, placed where the robot was
when the gate first opened; each ball at the loop its drop was seen in. Only FULL_LOG runs have the pose, so the map uses
those; the distance chart uses every log. Pedro coordinates, whole field, red wall at the bottom, loading end on the left (Stinger's "red wall at bottom" view). Runs that look like tests
(most volleys standing at one spot) are marked drill and start off.
Made by tools/shotheat.py; <a href="index.html">all logs</a>.</p>

<div class="filters">
  <div><label>Runs</label><span class="chips" id="days"></span></div>
  <div><label>Speed</label><select id="speed"><option value="all">all</option><option value="still">standing (&lt; 10 in/s)</option><option value="moving">moving</option></select></div>
  <div><label>Count</label><select id="weight"><option value="balls">balls</option><option value="volleys">volleys</option></select></div>
  <div><label>Cell</label><select id="cell"><option selected>3</option><option>6</option><option>12</option></select> in</div>
  <div><label>Smooth</label><select id="smooth"><option value="0">off</option><option value="1" selected>on</option></select></div>
  <div><label>Dots</label><select id="dots"><option value="0">off</option><option value="1">volleys</option></select></div>
</div>
<p class="sub" id="summary"></p>

<div class="row">
  <div>
    <div id="map"><canvas id="cv"></canvas><div id="tip"></div></div>
    <div class="legend"><span>fewer</span><canvas class="ramp" id="ramp" width="160" height="10"></canvas><span id="rampMax">more</span>
      <span style="margin-left:14px">red dots: our goals &nbsp; grey strip: red hive legs &nbsp; dashed box: hive frame</span></div>
  </div>
  <div>
    <h2>Busiest spots</h2>
    <table id="top"><thead><tr><th>Cell (x, y)</th><th class="num">Balls</th><th class="num">Volleys</th><th class="num">Dist</th><th class="num">Standing</th><th class="num">Logs</th></tr></thead><tbody></tbody></table>
    <h2>Distance from the goal</h2>
    <canvas id="hist"></canvas>
    <p class="note">Balls per 6 in of distance, all logs with shots on the chosen days (including TINY_LOG runs, which have no pose).
    Speed filter applies only to runs with the pose.</p>
  </div>
</div>

<details><summary>Every volley (table)</summary>
<table id="all"><thead><tr><th>Log</th><th class="num">t (s)</th><th class="num">x</th><th class="num">y</th><th>Side</th><th class="num">Dist</th><th class="num">Angle</th><th class="num">Speed</th><th class="num">Balls</th><th class="num">ms</th></tr></thead><tbody></tbody></table>
</details>

<script>
const DATA = __DATA__;
const FIELD = 144, FIELD_W = 144;   // the whole field: drivers go onto the blue half too
const ART = { loadingZone:{x1:0,y1:96,x2:11,y2:120}, garden:{x1:0,y1:0,x2:23,y2:2},
  flowers:[{x:3,y:48},{x:48,y:141}], hiveX:47.27, hiveY1:52.5, hiveY2:91.5 };
const GOALS = [{x:59.375,y:55.5},{x:59.375,y:88.5}];
// sequential blue ramp, light -> dark (dataviz reference palette)
const RAMP = ['#cce3fd','#9dc8f7','#6aabf1','#338ced','#2370cd','#1b64be','#1757ac','#0f4a96','#0e3d7e'];
const css = n => getComputedStyle(document.documentElement).getPropertyValue(n).trim();

// one chip per run with the pose (drill runs start off); one chip for all the runs without it
const logOn = new Set(DATA.filter(d => d.pose && !d.drill).map(d => d.s));
let tinyOn = true;
const dayBox = document.getElementById('days');
const chip = (text, on, title, click) => {
  const b = document.createElement('button');
  b.className = 'chip' + (on ? ' on' : ''); b.textContent = text; b.title = title;
  b.onclick = () => { click(); b.classList.toggle('on'); draw(); }; dayBox.appendChild(b); return b;
};
for (const d of DATA.filter(d => d.pose)) {
  const s = d.s, n = d.v.length;
  chip(`${s.slice(4, 6)}-${s.slice(6, 8)} ${s.slice(9, 11)}:${s.slice(11, 13)}${d.drill ? ' drill' : ''} (${n})`, logOn.has(s),
       (d.drill ? 'Looks like a test run (most volleys standing at one spot), so it starts off. ' : '') + `${n} volleys, ${d.dur} s`,
       () => { logOn.has(s) ? logOn.delete(s) : logOn.add(s); });
}
const nTiny = DATA.filter(d => !d.pose).length;
if (nTiny) chip(`${nTiny} runs without the pose`, true, 'TINY_LOG runs (before 2026-11-30 and some after): distance chart only',
                () => { tinyOn = !tinyOn; });
['speed','weight','cell','smooth','dots'].forEach(id => document.getElementById(id).onchange = draw);

const S = 5, PAD = 10;            // canvas px per inch; Stinger's "red wall at bottom" view: x runs up, y runs left
const cv = document.getElementById('cv'), ctx = cv.getContext('2d');
const W = FIELD * S + 2 * PAD, H = FIELD_W * S + 2 * PAD;
const dpr = window.devicePixelRatio || 1;
cv.width = W * dpr; cv.height = H * dpr; cv.style.width = W + 'px'; cv.style.height = H + 'px';
ctx.scale(dpr, dpr);
const px = (x, y) => [PAD + (FIELD - y) * S, PAD + (FIELD_W - x) * S];
// a field rectangle x1..x2, y1..y2 as a screen rectangle (its top-left corner is at x2, y2)
const rect = (x1, y1, x2, y2) => { const [a, b] = px(x2, y2); return [a, b, (y2 - y1) * S, (x2 - x1) * S]; };

function sel() {
  const sp = document.getElementById('speed').value;
  const vs = [];
  for (const d of DATA) {
    if (d.pose ? !logOn.has(d.s) : !tinyOn) continue;
    for (const v of d.v) {
      if (d.pose && sp === 'still' && v.v >= 10) continue;
      if (d.pose && sp === 'moving' && v.v < 10) continue;
      vs.push(Object.assign({log: d.s, pose: d.pose}, v));
    }
  }
  return vs;
}

let cells = new Map(), shade = new Map(), cellIn = 3, cellMax = 1;
function draw() {
  const vs = sel(), withPose = vs.filter(v => v.pose);
  const weight = document.getElementById('weight').value;
  cellIn = +document.getElementById('cell').value;
  const smooth = document.getElementById('smooth').value === '1';
  const balls = vs.reduce((a, v) => a + v.balls, 0), pb = withPose.reduce((a, v) => a + v.balls, 0);
  document.getElementById('summary').textContent =
    `${vs.length} volleys, ${balls} balls on the chosen days; ${withPose.length} volleys (${pb} balls) have the pose and are on the map.` +
    ` Logs: ${new Set(vs.map(v => v.log)).size}.`;
  // bin
  cells = new Map();
  const nx = Math.ceil(FIELD_W / cellIn), ny = Math.ceil(FIELD / cellIn);
  const key = (i, j) => i + ',' + j;
  const add = (x, y, w, v, isBall) => {
    const i = Math.min(nx - 1, Math.max(0, Math.floor(x / cellIn))), j = Math.min(ny - 1, Math.max(0, Math.floor(y / cellIn)));
    const k = key(i, j); let c = cells.get(k);
    if (!c) { c = {i, j, balls: 0, volleys: 0, dist: 0, still: 0, logs: new Set(), w: 0}; cells.set(k, c); }
    if (isBall) c.balls += w; else { c.volleys++; c.dist += v.dist; c.still += v.v < 10 ? 1 : 0; c.logs.add(v.log); }
  };
  for (const v of withPose) {
    add(v.x, v.y, 1, v, false);
    for (const [x, y] of v.ballXY) add(x, y, 1, v, true);
  }
  // shaded value per cell, optionally spread over its neighbours (1 2 1 kernel); off = only cells shot from are shaded
  const val = shade = new Map();
  for (const c of cells.values()) {
    const w = weight === 'balls' ? c.balls : c.volleys;
    if (!w) continue;
    const k3 = smooth ? [[-1, 1], [0, 2], [1, 1]] : [[0, 1]];
    for (const [di, a] of k3) for (const [dj, b] of k3) {
      const i = c.i + di, j = c.j + dj;
      if (i < 0 || j < 0 || i >= nx || j >= ny) continue;
      const k = key(i, j); val.set(k, (val.get(k) || 0) + w * a * b / (smooth ? 16 : 1));
    }
  }
  cellMax = Math.max(1e-9, ...val.values());
  // field
  ctx.clearRect(0, 0, W, H);
  ctx.fillStyle = css('--field'); ctx.fillRect(PAD, PAD, FIELD * S, FIELD_W * S);
  ctx.strokeStyle = css('--grid'); ctx.lineWidth = 1;
  for (let t = 24; t < FIELD; t += 24) { const [a] = px(0, t); ctx.beginPath(); ctx.moveTo(a, PAD); ctx.lineTo(a, PAD + FIELD_W * S); ctx.stroke(); }
  for (let t = 24; t < FIELD_W; t += 24) { const [, b] = px(t, 0); ctx.beginPath(); ctx.moveTo(PAD, b); ctx.lineTo(PAD + FIELD * S, b); ctx.stroke(); }
  // heat
  for (const [k, w] of val) {
    const [i, j] = k.split(',').map(Number);
    const f = Math.sqrt(w / cellMax);   // square root so the quieter spots still show
    ctx.globalAlpha = 0.25 + 0.75 * f;
    ctx.fillStyle = RAMP[Math.min(RAMP.length - 1, Math.floor(f * RAMP.length))];
    ctx.fillRect(...rect(i * cellIn, j * cellIn, (i + 1) * cellIn, (j + 1) * cellIn));
  }
  ctx.globalAlpha = 1;
  // art
  ctx.strokeStyle = css('--art'); ctx.lineWidth = 1.5;
  const box = (r) => ctx.strokeRect(...rect(r.x1, r.y1, r.x2, r.y2));
  box(ART.loadingZone); box(ART.garden);
  ctx.fillStyle = css('--hive');
  ctx.fillRect(...rect(ART.hiveX, ART.hiveY1, ART.hiveX + 2.4, ART.hiveY2));
  ctx.setLineDash([4, 4]); ctx.strokeStyle = css('--art');
  ctx.strokeRect(...rect(ART.hiveX, ART.hiveY1, 96.73, ART.hiveY2));
  ctx.setLineDash([]);
  for (const f of ART.flowers) { const [a, b] = px(f.x, f.y); ctx.beginPath(); ctx.arc(a, b, 2.2 * S, 0, 7); ctx.stroke(); }
  for (const g of GOALS) { const [a, b] = px(g.x, g.y); ctx.fillStyle = css('--goal'); ctx.beginPath(); ctx.arc(a, b, 6, 0, 7); ctx.fill(); }
  ctx.strokeStyle = css('--line'); ctx.lineWidth = 1; ctx.strokeRect(PAD, PAD, FIELD * S, FIELD_W * S);
  ctx.fillStyle = css('--muted'); ctx.font = '12px system-ui';
  ctx.fillText('LOADING end', PAD + 6, PAD + 16); ctx.textAlign = 'right'; ctx.fillText('GARDEN end', PAD + FIELD * S - 6, PAD + 16);
  ctx.fillText('red wall (x = 0)', PAD + FIELD * S - 6, PAD + FIELD_W * S - 6);
  ctx.fillText('blue wall', PAD + FIELD * S - 6, PAD + 30); ctx.textAlign = 'left';
  { const [, b] = px(72, 0); ctx.setLineDash([2, 6]); ctx.strokeStyle = css('--art'); ctx.beginPath();
    ctx.moveTo(PAD, b); ctx.lineTo(PAD + FIELD * S, b); ctx.stroke(); ctx.setLineDash([]);
    ctx.fillText('centre line: red half below, blue half above', PAD + 6, b - 5); }
  if (document.getElementById('dots').value === '1') {
    for (const v of withPose) {
      const [a, b] = px(v.x, v.y);
      ctx.beginPath(); ctx.arc(a, b, 2.5, 0, 7);
      ctx.fillStyle = css('--dot'); ctx.strokeStyle = css('--field'); ctx.lineWidth = 1; ctx.fill(); ctx.stroke();
    }
  }
  // legend
  const rc = document.getElementById('ramp').getContext('2d');
  RAMP.forEach((c, i) => { rc.fillStyle = c; rc.fillRect(i * 160 / RAMP.length, 0, 160 / RAMP.length + 1, 10); });
  document.getElementById('rampMax').textContent = `${Math.round(cellMax * 10) / 10} ${weight}${smooth ? ' (smoothed)' : ''} per ${cellIn} in cell`;
  topTable(); hist(vs); allTable(vs);
}

function topTable() {
  const tb = document.querySelector('#top tbody'); tb.innerHTML = '';
  const list = [...cells.values()].filter(c => c.balls || c.volleys).sort((a, b) => b.balls - a.balls || b.volleys - a.volleys).slice(0, 12);
  for (const c of list) {
    const tr = document.createElement('tr');
    tr.innerHTML = `<td>${c.i * cellIn}-${(c.i + 1) * cellIn}, ${c.j * cellIn}-${(c.j + 1) * cellIn}</td><td class="num">${c.balls}</td>` +
      `<td class="num">${c.volleys}</td><td class="num">${c.volleys ? Math.round(c.dist / c.volleys) : '-'}</td>` +
      `<td class="num">${c.volleys ? Math.round(100 * c.still / c.volleys) + '%' : '-'}</td><td class="num">${c.logs.size}</td>`;
    tb.appendChild(tr);
  }
}

function hist(vs) {
  const hc = document.getElementById('hist'), HW = 460, HH = 220, m = {l: 40, r: 10, t: 10, b: 32};
  hc.width = HW * dpr; hc.height = HH * dpr; hc.style.width = HW + 'px'; hc.style.height = HH + 'px';
  const c = hc.getContext('2d'); c.scale(dpr, dpr);
  const bins = new Array(18).fill(0);   // 0..108 in, 6 in each
  for (const v of vs) bins[Math.min(17, Math.max(0, Math.floor(v.dist / 6)))] += v.balls;
  const mx = Math.max(1, ...bins), pw = HW - m.l - m.r, ph = HH - m.t - m.b, bw = pw / bins.length;
  c.fillStyle = css('--muted'); c.strokeStyle = css('--grid'); c.font = '11px system-ui';
  const step = Math.pow(10, Math.floor(Math.log10(mx))) * (mx / Math.pow(10, Math.floor(Math.log10(mx))) > 4 ? 2 : 1) / (mx < 10 ? 1 : 1);
  for (let y = 0; y <= mx; y += Math.max(1, step)) {
    const yy = m.t + ph - y / mx * ph; c.beginPath(); c.moveTo(m.l, yy); c.lineTo(HW - m.r, yy); c.stroke();
    c.textAlign = 'right'; c.fillText(y, m.l - 6, yy + 4);
  }
  c.fillStyle = css('--bar');
  bins.forEach((n, i) => {
    if (!n) return; const h = n / mx * ph, x = m.l + i * bw + 1;
    c.beginPath(); c.roundRect ? c.roundRect(x, m.t + ph - h, bw - 2, h, [3, 3, 0, 0]) : c.rect(x, m.t + ph - h, bw - 2, h); c.fill();
  });
  c.fillStyle = css('--muted'); c.textAlign = 'center';
  for (let i = 0; i <= bins.length; i += 2) c.fillText(i * 6, m.l + i * bw, HH - m.b + 14);
  c.fillText('distance to goal (in)', m.l + pw / 2, HH - 4);
  hc.onmousemove = e => {
    const r = hc.getBoundingClientRect(), i = Math.floor((e.clientX - r.left - m.l) / bw);
    hc.title = i >= 0 && i < bins.length ? `${i * 6}-${i * 6 + 6} in: ${bins[i]} balls` : '';
  };
}

function allTable(vs) {
  const tb = document.querySelector('#all tbody');
  tb.innerHTML = vs.map(v => `<tr><td>${v.log}</td><td class="num">${v.t}</td><td class="num">${v.pose ? v.x : '-'}</td>` +
    `<td class="num">${v.pose ? v.y : '-'}</td><td>${v.side || '-'}</td><td class="num">${v.dist}</td>` +
    `<td class="num">${v.pose ? v.ang : '-'}</td><td class="num">${v.pose ? v.v : '-'}</td><td class="num">${v.balls}</td><td class="num">${v.ms}</td></tr>`).join('');
}

const tip = document.getElementById('tip');
cv.onmousemove = e => {
  const r = cv.getBoundingClientRect(), sx = e.clientX - r.left, sy = e.clientY - r.top;
  const y = FIELD - (sx - PAD) / S, x = FIELD_W - (sy - PAD) / S;
  if (x < 0 || x > FIELD_W || y < 0 || y > FIELD) { tip.style.display = 'none'; return; }
  const k = Math.floor(x / cellIn) + ',' + Math.floor(y / cellIn), c = cells.get(k), sh = shade.get(k) || 0;
  const smooth = document.getElementById('smooth').value === '1', weight = document.getElementById('weight').value;
  const own = c && (c.balls || c.volleys);
  let t = `x ${x.toFixed(0)}, y ${y.toFixed(0)}` + (own ? `<br>${c.balls} balls, ${c.volleys} volleys in this ${cellIn} in cell` +
    (c.volleys ? `<br>mean dist ${Math.round(c.dist / c.volleys)} in, ${Math.round(100 * c.still / c.volleys)}% standing<br>${c.logs.size} log(s)` : '')
    : `<br>no shots in this ${cellIn} in cell`);
  if (smooth && sh) t += `<br>shading ${sh.toFixed(1)} ${weight} (smoothed${own ? '' : ': spread from the cells around it'})`;
  tip.innerHTML = t;
  tip.style.display = 'block'; tip.style.left = (sx + 14) + 'px'; tip.style.top = (sy + 10) + 'px';
};
cv.onmouseleave = () => tip.style.display = 'none';
matchMedia('(prefers-color-scheme: dark)').addEventListener('change', draw);
draw();
</script></body></html>
"""

if __name__ == "__main__":
    main()
