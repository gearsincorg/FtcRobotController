// Field geometry, path shapes, drive-time estimate and field drawing shared by Stinger (index.html) and The Hive
// (hive.html), so the two can't drift apart.  RED half only, Pedro inches (origin bottom-left, y up, red wall on the left).
// Runs in a page (window.FIELDKIT) and in Node (module.exports; tools/planner/hive_sim_test.js).
(function (root) {
"use strict";
// Only the RED half of the field is shown and allowed: x 0..72 (the centre line), y 0..144.
// Block times measured on the robot (tools/planner/measured.js, written by `python tools/shotlog.py --times --write`
// from the auto event logs, 2026-12-14): a measured value (3 samples or more) replaces the built-in one below.
const MEASURED = (() => {
  if (typeof module !== 'undefined' && module.exports) { try { return require('./measured.js'); } catch (e) { return null; } }
  return root.MEASURED_TIMES || null;
})() || {};
const FIELD = 144, FIELD_W = 72, MARGIN_W = 24, BUDGET_S = 30, MAX_PATH_SPEED = 65;
// A volley: 1.5 s built in, or the median shoot block measured after spin-up (aim + feed + clearing).
const SHOOT_S = MEASURED.shootS > 0 ? MEASURED.shootS : 1.5;
// The flywheel spins up from START (tracking starts on the first loop, 2026-12-14) and reaches speed about 2.0 s later
// (8 autos of 2026-12-07: 1.8-2.1 s), so no shot feeds before then: driving in that time is free.
// A check hive waits up to this long for a hive it can't see (robot: VisionSubsystem.HIVE_SEE_WAIT_MS; check.py has a
// copy).  Worst case only: normally the hive is seen and it decides at once, which is also how The Hive runs it.
const HIVE_SEE_WAIT_S = 0.3;
// A far check (the side opposite the last volley) that sees no movement keeps looking until HIVE_MOVE_BY_S after that
// volley ended (robot: VisionSubsystem.HIVE_MOVE_BY_MS).  The Hive runs it so; Stinger and check.py add the most that
// is (the robot gets to the check 3.5 s or more after the volley) to the worst case, instead of HIVE_SEE_WAIT_S.
const HIVE_MOVE_BY_S = 5.5;
const HIVE_FAR_WAIT_S = 2.0;
// After a far check that saw the hive midway (coming up), the next shoot waits up to this long for it to be up (robot:
// VisionSubsystem.HIVE_RISE_WAIT_MS; check.py has a copy).  Worst case of the up branch only.
const HIVE_RISE_WAIT_S = 2.5;
const SPINUP_S = MEASURED.spinupS > 0 ? MEASURED.spinupS : 2.0;
// A collect waits for a full intake, at most timeoutMs: built in, its whole timeout; measured, the typical time a
// collect that filled took, weighted by how often collects fill (the rest run to the timeout).
function collectTime(b) {
  const t = (b.timeoutMs || 0) / 1000;
  if (!(MEASURED.collectFullS > 0)) return t;
  const r = MEASURED.collectFullRate >= 0 ? MEASURED.collectFullRate : 1;
  return Math.min(t, r * MEASURED.collectFullS + (1 - r) * t);
}
// Drive-time model: speed up at DRIVE_ACCEL to the move's top speed, brake at DRIVE_DECEL, plus SETTLE_S to finish.
// Fitted 2026-12-08 to 39 plan gotos in the 2026-12-07 FULL_LOG autos (17:00-17:45, with pulsed braking): average
// error 0.2 s a move, no bias (the old length / 45 in/s was 0.57 s short, 0.15 s for a 7 in move that took 0.9).
// Refit when the robot's braking, ramp or speed caps change.  moves.js sets timeouts from it; check.py has a copy.
const DRIVE_ACCEL = 40, DRIVE_DECEL = 90, SETTLE_S = 0.1;
const GOALS = [{ x: 59.375, y: 55.5 }, { x: 59.375, y: 88.5 }];   // RED_GOAL_AUDIENCE / FAR in ShooterSubsystem
const HIVE_MID_Y = 72;   // the crossbar: a robot below it is at the garden end (and shoots into the garden-end goal)

// Red-side field elements, from the BIOBUZZ game manual section 9 (TU06): field 144 x 144, tiles 24 in, positions
// read from Figures 9-2 and 9-3 and measured to about +-1 in (the manual's own tolerance).  Drawing only: the robot
// doesn't use these.
const ART = {
  loadingZone: { x1: 0, y1: 96, x2: 11, y2: 120 },                 // 23 x 11 in, set by tile seams
  garden:      { x1: 0, y1: 0,  x2: 23, y2: 2 },                   // red tape in the bottom-left corner
  flowers:     [{ x: 3, y: 48, wall: 'left' }, { x: 48, y: 141, wall: 'top' }],   // 4.3 in housing on the wall
  // Hive frame: 49.46 wide (x 47.3..96.7, centred on the field) x 38.95 deep (y 52.5..91.5).  The red-side
  // triangle's legs stand on a strip along x = 47.3; the crossbar runs from its apex to the centre line.
  hiveX: 47.27, hiveY1: 52.5, hiveY2: 91.5, hiveCentreY: HIVE_MID_Y,
};
// Field elements a path must not run into (checked like keep-out zones, with the robot's footprint).  The hive
// legs: the whole leg strip is treated as solid.  That is cautious: the sloped legs only block low
// down, so a robot may fit through the middle of the gap, but the planner doesn't assume it.
const OBSTACLES = [{ label: 'hive legs', fixed: true, x1: ART.hiveX, y1: ART.hiveY1, x2: ART.hiveX + 2.4, y2: ART.hiveY2 }];

const num = (v, d) => (typeof v === 'number' && isFinite(v) ? v : d);

// The path a goto drives from p0: straight, or a Bezier curve through its via points (max 2), as 31 points.
function pathPts(p0, b) {
  const via = (b.via || []).slice(0, 2);
  const P = [p0, ...via, { x: b.x, y: b.y }];
  const pts = [], N = 30;
  for (let i = 0; i <= N; i++) {
    const t = i / N, u = 1 - t;
    if (P.length === 2) pts.push({ x: u*P[0].x + t*P[1].x, y: u*P[0].y + t*P[1].y });
    else if (P.length === 3) pts.push({ x: u*u*P[0].x + 2*u*t*P[1].x + t*t*P[2].x, y: u*u*P[0].y + 2*u*t*P[1].y + t*t*P[2].y });
    else pts.push({ x: u*u*u*P[0].x + 3*u*u*t*P[1].x + 3*u*t*t*P[2].x + t*t*t*P[3].x, y: u*u*u*P[0].y + 3*u*u*t*P[1].y + 3*u*t*t*P[2].y + t*t*t*P[3].y });
  }
  return pts;
}
const plen = pts => pts.reduce((s, p, i) => i ? s + Math.hypot(p.x - pts[i-1].x, p.y - pts[i-1].y) : 0, 0);

// The drive-time estimate (seconds) for len inches from rest to rest at no more than v in/s.
function driveTime(len, v) {
  if (len < 0.5) return 0;
  const up = v * v / (2 * DRIVE_ACCEL), down = v * v / (2 * DRIVE_DECEL);
  if (up + down <= len) return v / DRIVE_ACCEL + v / DRIVE_DECEL + (len - up - down) / v + SETTLE_S;
  const peak = Math.sqrt(2 * len * DRIVE_ACCEL * DRIVE_DECEL / (DRIVE_ACCEL + DRIVE_DECEL));   // too short to reach v
  return peak / DRIVE_ACCEL + peak / DRIVE_DECEL + SETTLE_S;
}
const topSpeed = b => Math.min(b.maxSpeed > 0 ? b.maxSpeed : MAX_PATH_SPEED, MAX_PATH_SPEED);
// A goto of path length len: never longer than its timeout.
function gotoTime(b, len) {
  const time = driveTime(len, topSpeed(b));
  return b.timeoutMs > 0 ? Math.min(time, b.timeoutMs / 1000) : time;
}
// The gotos of a "path" block are ONE move (the robot only stops at the end), limited by the sum of their timeouts.
// legs and their lengths in; each leg's share of the time out.
function pathTimes(legs, lens) {
  const total = lens.reduce((a, b) => a + b, 0);
  if (total < 0.5) return lens.map(() => 0);
  const v = total / lens.reduce((s, l, i) => s + l / topSpeed(legs[i]), 0);
  const limit = legs.reduce((s, b) => s + (b.timeoutMs > 0 ? b.timeoutMs / 1000 : 0), 0);
  const time = limit > 0 ? Math.min(driveTime(total, v), limit) : driveTime(total, v);
  return lens.map(l => time * l / total);
}
// Where a robot is f (0..1) of the way along pts (by distance), turning linearly from h0 to h1 the short way.
function poseAlong(pts, f, h0, h1) {
  const dh = ((h1 - h0) % 360 + 540) % 360 - 180;
  const len = plen(pts); let want = Math.max(0, Math.min(1, f)) * len, i = 1;
  while (i < pts.length - 1 && want > Math.hypot(pts[i].x - pts[i-1].x, pts[i].y - pts[i-1].y)) { want -= Math.hypot(pts[i].x - pts[i-1].x, pts[i].y - pts[i-1].y); i++; }
  const a = pts[i-1], b = pts[i], d = Math.hypot(b.x - a.x, b.y - a.y) || 1, u = Math.min(1, want / d);
  return { x: a.x + (b.x - a.x) * u, y: a.y + (b.y - a.y) * u, h: h0 + dh * Math.max(0, Math.min(1, f)) };
}

// Robot footprint r = { L: length along the heading, W: width, C: clearance all round, O: how far the frame's middle
// is AHEAD of the pose point (the spin center, which odometry tracks) }.
const DEFAULT_ROBOT = { L: 15, W: 12, C: 1, O: 1.5 };
// Does the robot, with its spin center at (x, y) and facing hRad, overlap the axis-aligned rectangle k?  (separating axes)
function robotHits(x, y, hRad, k, r) {
  if (![x, y, hRad].every(isFinite)) return false;   // a bad number must never read as a hit (every test below would fall through to true); the missing-heading warning reports it
  const a = r.L / 2 + r.C, b = r.W / 2 + r.C, c = Math.cos(hRad), s = Math.sin(hRad);
  x += r.O * c; y += r.O * s;   // move to the middle of the frame
  const x1 = Math.min(k.x1, k.x2), x2 = Math.max(k.x1, k.x2), y1 = Math.min(k.y1, k.y2), y2 = Math.max(k.y1, k.y2);
  const hx = (x2 - x1) / 2, hy = (y2 - y1) / 2, dx = x - (x1 + x2) / 2, dy = y - (y1 + y2) / 2;
  if (Math.abs(dx) >= hx + a * Math.abs(c) + b * Math.abs(s)) return false;       // world x axis
  if (Math.abs(dy) >= hy + a * Math.abs(s) + b * Math.abs(c)) return false;       // world y axis
  if (Math.abs(dx * c + dy * s) >= a + hx * Math.abs(c) + hy * Math.abs(s)) return false;     // robot's forward axis
  if (Math.abs(-dx * s + dy * c) >= b + hx * Math.abs(s) + hy * Math.abs(c)) return false;    // robot's side axis
  return true;
}
// Do two robots' frames (no clearance) overlap?  p = { x, y, h (degrees) } is each spin center.  Separating axes on
// the two rotated rectangles.
function robotsOverlap(p, q, r) {
  const box = o => { const h = o.h * Math.PI / 180, c = Math.cos(h), s = Math.sin(h); return { x: o.x + r.O * c, y: o.y + r.O * s, c, s }; };
  const A = box(p), B = box(q), a = r.L / 2, b = r.W / 2, dx = B.x - A.x, dy = B.y - A.y;
  const reach = (R, ux, uy) => a * Math.abs(R.c * ux + R.s * uy) + b * Math.abs(-R.s * ux + R.c * uy);   // half-extent of R along unit axis u
  for (const [ux, uy] of [[A.c, A.s], [-A.s, A.c], [B.c, B.s], [-B.s, B.c]])
    if (Math.abs(dx * ux + dy * uy) >= reach(A, ux, uy) + reach(B, ux, uy)) return false;
  return true;
}

// ---------- where shooting works (step 1 of the optimiser, 2026-12-14; not yet checked on the field) ----------
// Scored practice shots (gamepad 2 L1 miss / R1 hit, util/ShotScorer on the robot; `python tools/shotscore.py` writes
// tools/planner/shotmap.js).  { updated, shots: [{x, y, g: 'garden'|'loading', hit: 1|0, v: in/s, d: in}] }
const SHOT_MAP = (() => {
  if (typeof module !== 'undefined' && module.exports) { try { return require('./shotmap.js'); } catch (e) { return null; } }
  return root.SHOT_MAP || null;
})() || { shots: [] };
// Until there are enough scored shots near a spot, a spot is "in range" by this rule of thumb: 24-84 in from the goal
// at the robot's end (about the measured shot table, 20.6-84.2 in) and at most 60 deg off the goal's front.  The goals
// face their own end of the field (garden goal -y, loading goal +y): from Left flower (80 deg) and Alliance P/L
// (107 deg, behind the goal) the angle is too steep (Mr Phil, 2026-12-14); every spot shot from now is within 53 deg.
const SHOT = { MIN_IN: 24, MAX_IN: 84, MAX_ANGLE_DEG: 60,
  NEAR_IN: 9,          // scored shots within this distance of a spot count for it
  MIN_SHOTS: 3,        // at least this many, else the rule of thumb decides
  MIN_RATE: 0.6,       // a spot with scored shots is good when at least this share went in
  STILL_IN_S: 10,      // shots taken slower than this count as standing (moving shots are shown, not used for spots)
  PRIOR_RATE: 0.85 };  // the hit rate assumed for an in-range spot with no data
// The goal a robot at (x, y) shoots into, the side, and the unit vector the goal faces
function shotGoal(x, y) {
  const loading = y >= HIVE_MID_Y;
  return { side: loading ? 'loading' : 'garden', g: GOALS[loading ? 1 : 0], fy: loading ? 1 : -1 };
}
// How good a standing shot from (x, y) is: { ok, rate, n (scored shots used), dist, angle, inRange, side }
function shotQuality(x, y, map) {
  const { side, g, fy } = shotGoal(x, y);
  const dx = x - g.x, dy = y - g.y, dist = Math.hypot(dx, dy) || 1e-9;
  const angle = Math.acos(Math.max(-1, Math.min(1, dy * fy / dist))) * 180 / Math.PI;
  const inRange = dist >= SHOT.MIN_IN && dist <= SHOT.MAX_IN && angle <= SHOT.MAX_ANGLE_DEG;
  let n = 0, hits = 0;
  for (const s of (map || SHOT_MAP).shots || []) {
    if (s.g !== side || (s.v || 0) > SHOT.STILL_IN_S || Math.hypot(s.x - x, s.y - y) > SHOT.NEAR_IN) continue;
    n++; hits += s.hit ? 1 : 0;
  }
  const rate = n >= SHOT.MIN_SHOTS ? hits / n : inRange ? SHOT.PRIOR_RATE : 0;
  return { ok: n >= SHOT.MIN_SHOTS ? rate >= SHOT.MIN_RATE : inRange, rate, n, dist, angle, inRange, side };
}

// ---------- drives planned around obstacles (step 2, 2026-12-14; not yet run on the robot) ----------
// For a goto with no standard route: straight if the robot's footprint stays clear of the hive legs and the walls,
// else the shortest curve through ONE via point (a grid every 4 in), else through two (every 8 in).  The robot is taken
// as the circle it sweeps when it turns about its spin center (frame corners + clearance), so a planned drive is clear
// whatever the heading does on the way.  Walls: the frame's half width, with no clearance (the robot drives along a
// wall nose first), and not within the turning circle of either end (starts, parks and harvest spots sit against a
// wall or in a corner).
const WALLS = [{ x1: -40, y1: -40, x2: 0, y2: FIELD + 40 }, { x1: FIELD_W, y1: -40, x2: FIELD_W + 40, y2: FIELD + 40 },
               { x1: -40, y1: -40, x2: FIELD_W + 40, y2: 0 }, { x1: -40, y1: FIELD, x2: FIELD_W + 40, y2: FIELD + 40 }];
// Planned drives also stay out from under the hive (its footprint, x 47.3 to the centre line): it tips, and the
// standard routes never go there.  Stricter than the Check card, which only treats the leg strip as solid.
const NO_DRIVE = OBSTACLES.concat([{ label: 'under the hive', x1: ART.hiveX, y1: ART.hiveY1, x2: FIELD_W, y2: ART.hiveY2 }]);
const planCache = new Map();
const sweep = r => Math.hypot(r.O + r.L / 2, r.W / 2);   // spin center to the furthest frame corner
const nearRect = (x, y, k) => Math.hypot(Math.max(k.x1 - x, 0, x - k.x2), Math.max(k.y1 - y, 0, y - k.y2));
function driveClear(p0, b, hDeg, r) {
  r = r || DEFAULT_ROBOT;
  const pts = pathPts(p0, b), R = sweep(r);
  let walked = 0;
  const total = plen(pts);
  for (let i = 1; i < pts.length - 1; i++) {
    walked += Math.hypot(pts[i].x - pts[i-1].x, pts[i].y - pts[i-1].y);
    const p = pts[i];
    if (NO_DRIVE.some(k => nearRect(p.x, p.y, k) < R + r.C)) return false;
    if (walked > R && total - walked > R && WALLS.some(k => nearRect(p.x, p.y, k) < r.W / 2)) return false;
  }
  return true;
}
// Can the robot stand at (x, y) facing hDeg to shoot: clear of the hive (and under it) and of the loading zone (where
// the robots park, rule K2) with its clearance, frame inside the walls?
function spotClear(x, y, hDeg, r) {
  r = r || DEFAULT_ROBOT;
  const h = hDeg * Math.PI / 180, bare = Object.assign({}, r, { C: 0 });
  return !NO_DRIVE.concat([ART.loadingZone]).some(k => robotHits(x, y, h, k, r)) && !WALLS.some(k => robotHits(x, y, h, k, bare));
}
// { straight: true } | { via: [[x, y]...], len } | { none: true }
function planDrive(p0, p1, hDeg, r) {
  const key = [p0.x, p0.y, p1.x, p1.y, hDeg].map(v => Math.round(v * 2) / 2).join(',');
  if (planCache.has(key)) return planCache.get(key);
  const end = { x: p1.x, y: p1.y };
  let res = null;
  if (driveClear(p0, end, hDeg, r)) res = { straight: true, len: Math.hypot(p1.x - p0.x, p1.y - p0.y) };
  const tryVia = via => { const b = { x: p1.x, y: p1.y, via: via.map(([x, y]) => ({ x, y })) };
    const len = plen(pathPts(p0, b));
    if ((!res || len < res.len) && driveClear(p0, b, hDeg, r)) res = { via, len }; };
  if (!res) for (let x = 4; x <= FIELD_W - 4; x += 4) for (let y = 4; y <= FIELD - 4; y += 4) tryVia([[x, y]]);
  if (!res) {
    const g = []; for (let x = 4; x <= FIELD_W - 4; x += 8) for (let y = 4; y <= FIELD - 4; y += 8) g.push([x, y]);
    for (const a of g) for (const c of g) tryVia([a, c]);
  }
  res = res || { none: true };
  if (planCache.size > 5000) planCache.clear();
  planCache.set(key, res);
  return res;
}

// One goto from p0 that ends at p1 coming in square (heading inDeg along the last stretch), for a flower approach with
// no stop and no point in between (2026-12-14, Mr Phil: straight to Top flower).  The last via point sits on the line
// straight behind p1, so the curve's end is square; the first (if any) is on an 8 in grid.  Shortest clear one wins.
// { via: [[x, y]...], len } | { none: true }
function planSquareDrive(p0, p1, inDeg, hDeg, r) {
  const key = ['sq', p0.x, p0.y, p1.x, p1.y, inDeg, hDeg].map(v => Math.round(v * 2) / 2).join(',');
  if (planCache.has(key)) return planCache.get(key);
  const a = inDeg * Math.PI / 180, ux = Math.cos(a), uy = Math.sin(a);
  let res = null;
  const tryVia = via => { const b = { x: p1.x, y: p1.y, via: via.map(([x, y]) => ({ x, y })) };
    const len = plen(pathPts(p0, b));
    if ((!res || len < res.len) && driveClear(p0, b, hDeg, r)) res = { via, len }; };
  const backs = [14, 18, 24].map(d => [+(p1.x - ux * d).toFixed(1), +(p1.y - uy * d).toFixed(1)]);
  for (const c of backs) tryVia([c]);
  const g = []; for (let x = 4; x <= FIELD_W - 4; x += 8) for (let y = 4; y <= FIELD - 4; y += 8) g.push([x, y]);
  for (const c of backs) for (const q of g) tryVia([q, c]);
  res = res || { none: true };
  if (planCache.size > 5000) planCache.clear();
  planCache.set(key, res);
  return res;
}

// ---------- drawing (the page passes its canvas context and inch -> canvas px helpers) ----------
// g = { cx, px, py, DH (height of the drawing space, px), red, mute (colors) }
function drawArtifacts(g) {
  const { cx, px, py } = g;
  const rect = (x1, y1, x2, y2) => cx.rect(px(x1), py(y2), px(x2) - px(x1), py(y1) - py(y2));
  const red = g.red, mute = g.mute;
  cx.save(); cx.font = '11px system-ui';
  // centre line: the blue half is not shown
  cx.strokeStyle = mute; cx.setLineDash([6, 4]); cx.lineWidth = 1.5;
  cx.beginPath(); cx.moveTo(px(FIELD_W) - 1, 0); cx.lineTo(px(FIELD_W) - 1, g.DH); cx.stroke();
  cx.setLineDash([]); cx.fillStyle = mute; cx.fillText('centre line', px(FIELD_W) - 66, 14);
  // garden + loading zone (red tape)
  cx.fillStyle = 'rgba(220,38,38,.35)'; cx.strokeStyle = red; cx.lineWidth = 2;
  for (const z of [ART.garden, ART.loadingZone]) { cx.beginPath(); rect(z.x1, z.y1, z.x2, z.y2); cx.fill(); cx.stroke(); }
  cx.fillStyle = red;
  cx.fillText('garden', px(ART.garden.x2) + 4, py(0) - 4);
  cx.fillText('loading zone', px(ART.loadingZone.x2) + 4, py(108) + 4);
  // flowers
  for (const f of ART.flowers) {
    cx.fillStyle = '#e8b923'; cx.strokeStyle = '#8a6d00'; cx.lineWidth = 1.5;
    cx.beginPath(); rect(f.x - 2.15, f.y - 2.15, f.x + 2.15, f.y + 2.15); cx.fill(); cx.stroke();
    cx.fillStyle = '#fff'; cx.beginPath(); cx.arc(px(f.x), py(f.y), px(1.4), 0, 7); cx.fill(); cx.stroke();
    cx.fillStyle = mute;
    cx.fillText('flower', px(f.x) + 14, py(f.y) + 4);
  }
  // hive frame: footprint (dashed), crossbar overhead (dashed), leg strip and feet
  cx.strokeStyle = mute; cx.lineWidth = 1; cx.setLineDash([3, 3]);
  cx.beginPath(); rect(ART.hiveX, ART.hiveY1, FIELD_W, ART.hiveY2); cx.stroke();
  cx.setLineDash([]); cx.lineWidth = 2;
  cx.beginPath(); cx.moveTo(px(ART.hiveX + 1.2), py(ART.hiveCentreY)); cx.lineTo(px(FIELD_W), py(ART.hiveCentreY)); cx.stroke();
  cx.fillStyle = '#6b7280'; cx.beginPath(); rect(ART.hiveX, ART.hiveY1, ART.hiveX + 2.4, ART.hiveY2); cx.fill();
  cx.fillStyle = '#374151';
  for (const y of [ART.hiveY1, ART.hiveY2]) { cx.beginPath(); rect(ART.hiveX - 0.5, y - 1.8, ART.hiveX + 3, y + 1.8); cx.fill(); }
  cx.fillStyle = mute; cx.fillText('hive legs', px(ART.hiveX) - 52, py(ART.hiveCentreY) - 6);
  cx.fillText('crossbar', px(60) - 14, py(ART.hiveCentreY) - 5);
  cx.restore();
}
// The robot's frame outline at spin center (x, y) facing hDeg, with a nose line and a line 3 in behind the front.
function drawRobot(g, r, x, y, hDeg, col, w) {
  const { cx, px, py } = g;
  const h = hDeg * Math.PI / 180, c = Math.cos(h), s = Math.sin(h);
  const pt = (f, sd) => [px(x + f * c - sd * s), py(y + f * s + sd * c)];
  cx.strokeStyle = col; cx.lineWidth = w; cx.globalAlpha = 0.55;
  cx.beginPath();
  const f1 = r.O + r.L / 2, f0 = r.O - r.L / 2;   // front and back edges, measured from the spin center
  [[f1, r.W / 2], [f1, -r.W / 2], [f0, -r.W / 2], [f0, r.W / 2]].forEach(([f, sd], i) => { const p = pt(f, sd); i ? cx.lineTo(p[0], p[1]) : cx.moveTo(p[0], p[1]); });
  cx.closePath(); cx.stroke(); cx.globalAlpha = 1;
  const nose = pt(f1, 0), mid = pt(0, 0);   // line from the spin center (the pose) to the front edge
  cx.beginPath(); cx.moveTo(mid[0], mid[1]); cx.lineTo(nose[0], nose[1]); cx.stroke();
  // line across the robot 3 in behind the front edge
  const l1 = pt(f1 - 3, r.W / 2), l2 = pt(f1 - 3, -r.W / 2);
  cx.globalAlpha = 0.55; cx.beginPath(); cx.moveTo(l1[0], l1[1]); cx.lineTo(l2[0], l2[1]); cx.stroke(); cx.globalAlpha = 1;
}

const FK = { MEASURED, collectTime, SHOT_MAP, SHOT, shotGoal, shotQuality, driveClear, planDrive, planSquareDrive, spotClear, FIELD, FIELD_W, MARGIN_W, BUDGET_S, MAX_PATH_SPEED, SHOOT_S, SPINUP_S, HIVE_SEE_WAIT_S, HIVE_MOVE_BY_S, HIVE_FAR_WAIT_S, HIVE_RISE_WAIT_S, GOALS, HIVE_MID_Y, ART, OBSTACLES,
  DEFAULT_ROBOT, num, pathPts, plen, gotoTime, pathTimes, poseAlong, robotHits, robotsOverlap, drawArtifacts, drawRobot };
if (typeof module !== 'undefined' && module.exports) module.exports = FK; else root.FIELDKIT = FK;
})(typeof window !== 'undefined' ? window : this);
