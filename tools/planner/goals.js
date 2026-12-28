// Goals for Stinger (goal planner, phase 1, 2026-12-14; design: claude.ai artifact QeZA3bkxHisvk9SSMfgBqF).
//
// A plan's `goals` say WHAT should happen: where to start, the Harvest order, the Tip order (with retries) and the
// park.  expand() turns them into playbook moves (moves.js), and moves.js turns those into the blocks the robot runs,
// so the robot, plan_push.py, check.py and The Hive see an ordinary plan.  The moves are generated and hidden (the
// Playbook tab shows them read-only); "Convert to moves" in Stinger drops the goals and makes it an ordinary playbook plan.
//
// Phase 1 is hard-wired: it only uses today's moves and standard routes (routes.js) and the fixed shot spots.  The
// rules it follows are written out in tools/planner/RULES.md (SH1, HC1, RT1, OR1, H2, ...).  Not yet (later phases):
// computed shot spots in the shot band (SH2), routes around obstacles, dropping "if time allows" harvests to fit 30 s.
//
// How the two orders are interleaved (design doc 4.8), on every way the hive checks can go:
//   * the target is the first tip in the Tip order not done yet on this branch; a tip the partner does means waiting
//     (wait for up, with its timeout) at the side after it.  If the wait times out: park, or (onTimeout = 'tip') tip
//     the partner's side ourselves, after a hive check there in case the partner tipped it late; our shot there is not
//     checked or retried: on to the next tip (rule PT1)
//   * the preload is shot at the target side first; then each harvest (the next unused one in the Harvest order) is
//     followed by a volley at the target side (never at a side that is not up, SH1)
//   * once a tip has had its planned volleys (garden side 1, the preload; loading side 2), a tip with "check & retry"
//     picks up the next harvest FIRST and checks the hive nearby on the way (rule HC1; a check straight after a shot is
//     too early).  Tipped: carry those balls on to the next tip.  Still up: shoot them as the one retry (RT1) and
//     assume it worked: no second check.  So 2 volleys on a first tip and 3 on a later one.  Without a harvest left,
//     or without "check & retry", the tip is assumed
//   * a check at the other end reads the other side of the see-saw, so its branches are swapped (move.far)
//   * a Top flower harvest for the loading side shoots at Top flower Shot (the cycle does it); for the garden side the
//     cycle only collects, and the balls are carried to a garden shot spot (rule TP1)
//   * the Harvest order says WHICH harvests are used; driving time says in what SEQUENCE (rule HS1, goals.reorder, on
//     unless false): the harvests the tip being fed is sure to collect (its remaining volleys, plus the pickup before
//     the check) are taken from the top of the order and collected in the sequence with the least driving
//   * a retry always takes the next unused harvest in the Harvest order.  (A per-tip "retry pollen" source was removed
//     2026-12-14; it may be put back later.)
//   * every branch ends with the park
//
// Runs in the planner (window.GOALPLAN; field.js already has a GOALS, the goal positions) and in Node (module.exports; tools/planner/goals_test.js).
(function (root) {
"use strict";

const PB = (typeof module !== 'undefined' && module.exports) ? require('./moves.js') : root.PLAYBOOK;
const FK = (typeof module !== 'undefined' && module.exports) ? require('./field.js') : root.FIELDKIT;
// Worked-out shot spots (rule SH2, goals.spots = 'computed', 2026-12-14; run on the robot):
// every place in range on the side's half (field.js shotQuality: the scored shot map, else 24-84 in and within 60 deg of
// the goal's front) is a candidate, on a SPOT_GRID_IN grid, plus the fixed spots and where the robot already is; the one
// with the least driving from here and on to the next place wins (a missed shot costs MISS_S, from the spot's hit rate;
// a fixed spot, which has tuned standard routes, gets NAMED_BONUS_S).  Drives with no standard route are planned
// around the hive (field.js planDrive).
const SPOT_GRID_IN = 6, MISS_S = 3, NAMED_BONUS_S = 0.3, OFF_HARVEST_IN = 12;
const HARVEST_PLACES = ['gardenCorner', 'leftFlower', 'topFlower', 'cornerPL', 'preload', 'loadingPL'];
const ONE_TIP_WAIT_MS = 2000;   // CF1: a one-tip plan checks where it shot, after this wait (the hive settles; the old Garden-1Tip-PR)
const CHECK_WAIT_MS = 750;   // HC1: a check right after our own volley waits for the last ball in flight
const REORDER_MIN_S = 0.5;   // HS1: the listed order is kept unless another sequence saves more driving than this
const UNROUTED_S = 5;        // HS1: cost added to a drive with no standard route (straight: it may not be drivable)

// ---------------------------------------------------------------- the goal catalogue (for the Goals tab)
const STARTS = ['garden', 'garden2', 'loading', 'corner', 'allianceWall'];
const SOURCES = ['gardenCorner', 'leftFlower', 'topFlower', 'preload', 'cornerPL', 'loadingPL'];
const SOURCE_LABEL = { gardenCorner: 'Garden corner', leftFlower: 'Left flower', topFlower: 'Top flower',
  preload: 'Alliance P/L', cornerPL: 'Corner P/L', loadingPL: 'Loading P/L' };
const SIDE_LABEL = { garden: 'Garden side', loading: 'Loading side' };
const START_LABEL = { garden: 'G1 (garden)', garden2: 'G2 (garden 2)', loading: 'L1 (loading)', corner: 'PL (corner)',
  allianceWall: 'PR (alliance wall)' };
const PARK_LABEL = { left: 'Park left', right: 'Park right', none: 'no park' };
const VOLLEYS = { garden: 1, loading: 2 };   // volleys of ours that tip a side (the garden side starts part full)

// Shot spots by side (today's fixed spots; SH2 / computed spots come in a later phase).  Garden: Tilt check first
// (in the shot band), loading: Top flower Shot first (on the way to and from most harvests).
const SPOTS = { garden: ['tiltCheck', 'gardenClose', 'gardenShot', 'gardenShot2', 'gardenShot3'],
                loading: ['topFlowerShot', 'loadingShot1', 'flowerLane'] };
// The place each harvest leaves the robot (moves.js locations)
const HARVEST_END = { gardenCorner: 'gardenCorner', leftFlower: 'leftFlower', preload: 'preload', cornerPL: 'cornerPL', loadingPL: 'loadingPL',
  topFlower: 'topFlowerShot' };
const START_LOC = { garden: 'gardenStart', garden2: 'gardenStart2', loading: 'loadingStart', corner: 'corner',
  allianceWall: 'allianceWall' };

// H3: on a loading-end start the partner starts at the garden end and shoots its preload first, so it leaves no preload
// pollen at the wall: neither P/L harvest can be used
const LOADING_STARTS = ['loading', 'corner'];
const PL_SOURCES = ['preload', 'cornerPL', 'loadingPL'];
// Shoot where you collect (rules SW1, TP2; 2026-12-14, tried on the field): harvests that end within shooting
// range of the goal at their end can shoot there (the turret aims, so the heading doesn't matter); the side they shoot.
// Not Left flower or Alliance P/L: the angle to the goal is too steep there (Mr Phil, 2026-12-14)
// (topFlower was in it until 2026-12-15: shooting while collecting there is gone, the first shot at the flower comes first)
// loadingPL (2026-12-28, Mr Phil): Loading P/L can shoot the loading side hive from PLL too
const SHOOT_HERE = { cornerPL: 'loading', loadingPL: 'loading' };
const allowed = (at, source) => !(LOADING_STARTS.includes(at) && PL_SOURCES.includes(source));

const shotDefault = () => ({ delayMs: 0, condition: 'now', waitMs: 0 });

// "Do Everything" (design doc 3.6): every goal, in a sensible order, for this start.  A loading-end start waits for the
// partner's garden tip.
function doEverything(at) {
  at = STARTS.includes(at) ? at : 'garden';
  const loadingEnd = LOADING_STARTS.includes(at);
  const h = (source, optional) => ({ source, on: true, optional: !!optional, shot: shotDefault() });
  return {
    version: 1,
    start: { at, preload: true, delayMs: 0, shot: shotDefault() },
    tips: loadingEnd
      ? [{ side: 'garden', on: true, by: 'partner', waitMs: 5000 },
         { side: 'loading', on: true, by: 'us', volleys: VOLLEYS.loading, check: true }]
      : [{ side: 'garden', on: true, by: 'us', volleys: VOLLEYS.garden, check: true },
         { side: 'loading', on: true, by: 'us', volleys: VOLLEYS.loading, check: true }],
    harvest: loadingEnd
      ? [h('topFlower'), h('leftFlower'), h('gardenCorner', true)]
      : [h('gardenCorner'), h('topFlower'), h('leftFlower'), h('preload', true)],
    park: { at: loadingEnd ? 'left' : 'right' },
  };
}

// One line per goal, for the Goals tab and messages
function describeTip(t) {
  if (t.by === 'partner') return `${SIDE_LABEL[t.side]}: partner tips it (wait up to ${((t.waitMs || 0) / 1000) || '∞'} s`
    + (t.waitAt === 'here' ? (t.waitMs > 0 && t.onTimeout === 'park' ? ', waiting at this side for it to go down; else park)' : ', waiting at this side for it to go down; else we shoot it)') : t.waitMs > 0 && t.onTimeout === 'tip' ? ', then we tip it)' : ')');
  return `${SIDE_LABEL[t.side]}: ${t.volleys ?? VOLLEYS[t.side]} volley${(t.volleys ?? VOLLEYS[t.side]) === 1 ? '' : 's'}`
    + (t.check === false || t.retries === 0 ? ', assumed' : ', check & retry');
}
function describeShot(s) {
  if (!s) return '';
  const parts = [];
  if (s.delayMs > 0) parts.push(`delay ${s.delayMs / 1000} s`);
  if (s.condition === 'waitUp') parts.push('wait for up' + (s.waitMs > 0 ? ` (skip after ${s.waitMs / 1000} s)` : ''));
  return parts.join(', ');
}

// ---------------------------------------------------------------- expand: goals -> moves
// Returns { moves, notes: [{text}], warnings: [{text}] }.  Move ids are g1, g2 ... in order, so the same goals give
// the same ids (tuned values carry over: carryTune()).
function expand(goals, points) {
  const g = goals || doEverything('garden');
  const warnings = [], notes = [], warned = new Set();
  const warn = (key, text) => { if (!warned.has(key)) { warned.add(key); warnings.push({ text }); } };
  const note = (key, text) => { if (!warned.has('n:' + key)) { warned.add('n:' + key); notes.push({ text }); } };
  const ROUTES = PB.routes().routes || {};
  let nextId = 1;
  const mv = o => Object.assign({ id: 'g' + (nextId++) }, o);
  const tips = (g.tips || []).filter(t => t.on !== false);
  const from = (g.start && g.start.at) || 'garden';
  const harvests = (g.harvest || []).filter(h => h.on !== false && SOURCES.includes(h.source) && allowed(from, h.source));
  for (const h of g.harvest || []) if (h.on !== false && !allowed(from, h.source))
    warn('h3' + h.source, `rule H3: ${SOURCE_LABEL[h.source]} is not used on a loading-end start (the partner shoots its preload at the garden side first)`);
  const parkAt = (g.park && g.park.at) || 'none';
  const parkMoves = () => parkAt === 'none' ? [] : [mv({ move: 'park', at: parkAt })];

  if (!tips.some(t => t.by !== 'partner')) warn('notips', 'no tip of ours is in the Tip order, so nothing is shot');
  for (const h of harvests) if (h.optional) { warn('optional', 'harvests marked “if time allows” are not dropped to fit 30 s yet (a later phase); check the time on the Check card'); break; }
  if (tips.length && tips[tips.length - 1].by === 'partner' && tips[tips.length - 1].waitAt !== 'here') warn('partnerLast', 'the last tip is the partner’s: nothing of ours follows it, so it is ignored');

  // the shot spot for a side, from where the robot is: here if it is one of the side's spots, else the first spot with
  // a standard route from here, else the first spot (moves.js then warns: driven straight).  With goals.spots =
  // 'computed' (SH2): the cheapest spot in range (bestSpot).  st: the branch's state (for the next place), if known
  function spotFor(side, at, st) {
    const list = SPOTS[side];
    // leaving Corner harvest for the garden side hive (2026-12-15, Mr Phil): ALWAYS Garden shot 3, whatever else is
    // cheaper (he moves that point as the shot data comes in)
    if (side === 'garden' && at === 'cornerPL') return 'gardenShot3';
    // rule GS1 (2026-12-15, Mr Phil): from G1 with Garden corner the next harvest, the shot is at Garden close (on the
    // way to the corner, and the flywheel spins up during the drive), not Tilt check
    if (side === 'garden' && at === 'gardenStart' && st) {
      const nh = harvests.find(h => !st.used.includes(h.source));
      if (nh && nh.source === 'gardenCorner') return 'gardenClose';
    }
    if (g.spots === 'computed') { const b = bestSpot(side, at, st); if (b) return b; }
    if (list.includes(at)) return at;
    return list.find(s => ROUTES[s] && ROUTES[s][at]) || list[0];
  }
  const byId = {}; for (const p of points || []) byId[p.id] = p;
  const posOf = loc => PB.xyOf(loc) || byId[PB.LOC[loc] || loc] || null;
  const sideOf = p => p.y >= FK.HIVE_MID_Y ? 'loading' : 'garden';
  const sideAt = at => { const p = posOf(at); return p ? sideOf(p) : null; };   // the end of the field a place is at
  const driveS = (a, b) => {   // the estimate for a drive from a to b (planned around the hive when no straight way)
    if (Math.hypot(a.x - b.x, a.y - b.y) < 0.5) return 0;
    const pl = FK.planDrive(a, b, 90);
    return pl.none ? Math.hypot(a.x - b.x, a.y - b.y) / 30 + UNROUTED_S : FK.gotoTime({}, pl.len);
  };
  const spotCache = new Map();
  function bestSpot(side, at, st) {
    const here = posOf(at);
    if (!here) return null;
    // where the robot goes after the shot: the next unused harvest's place, else the park
    const nh = st ? harvests.find(h => !st.used.includes(h.source)) : null;
    const next = nh ? posOf(nh.source === 'topFlower' ? 'topFlowerShot' : HARVEST_END[nh.source])
      : parkAt !== 'none' ? posOf(parkAt === 'left' ? 'parkLeft' : 'parkRight') : null;
    // rule SU1 (2026-12-14, Mr Phil): the run's first shot can't start before the flywheel is up to speed (SPINUP_S from
    // START, also during the start delay), so a drive there is free up to that time: shooting at the start waits
    // the whole spin-up, driving to e.g. Garden close first hides it
    const spin = st && !st.fired ? Math.max(0, FK.SPINUP_S - ((g.start && g.start.delayMs) || 0) / 1000) : 0;
    const key = [side, at, next ? next.x + ',' + next.y : '', spin].join('|');
    if (spotCache.has(key)) return spotCache.get(key);
    const cands = [];
    const add = (loc, p, bonus) => { const q = FK.shotQuality(p.x, p.y); if (q.ok && q.side === side) cands.push({ loc, p, q, bonus }); };
    const onHarvest = (x, y) => HARVEST_PLACES.some(l => { const p = posOf(l); return p && Math.hypot(p.x - x, p.y - y) < OFF_HARVEST_IN; });
    if (sideOf(here) === side && !onHarvest(here.x, here.y)) add(at, here, 0);   // shoot where it is (not in a harvest place: SU1)
    for (const s of SPOTS[side]) { const p = posOf(s); if (p && s !== at) add(s, p, NAMED_BONUS_S); }
    const [y0, y1] = side === 'garden' ? [SPOT_GRID_IN, FK.HIVE_MID_Y - SPOT_GRID_IN] : [FK.HIVE_MID_Y + SPOT_GRID_IN, FK.FIELD - SPOT_GRID_IN];
    // not on a harvest place (within OFF_HARVEST_IN of Garden corner, a flower or a P/L wall spot): shooting there is
    // the harvest's own "shoot here", and in Garden corner it is the long corner shot (2026-12-14, Mr Phil)
    for (let x = SPOT_GRID_IN; x <= FK.FIELD_W - SPOT_GRID_IN; x += SPOT_GRID_IN)
      for (let y = y0; y <= y1; y += SPOT_GRID_IN) if (FK.spotClear(x, y, 90) && !onHarvest(x, y)) add(PB.xyLoc(x, y), { x, y }, 0);
    let best = null, bestCost = 0;
    for (const c of cands) {
      const d = driveS(here, c.p), cost = Math.max(d, spin) + (next ? driveS(c.p, next) : 0) + (1 - c.q.rate) * MISS_S - c.bonus;
      if (!best || cost < bestCost) { best = c; bestCost = cost; }
    }
    const loc = best ? best.loc : null;
    spotCache.set(key, loc);
    return loc;
  }
  const startAt = (g.start && g.start.at) || 'garden';
  // the next harvest: the next unused one in the Harvest order, or (HS1) the first of the cheapest sequence of the ones
  // tip t is sure to collect.  t: the tip being fed; volleys: how many it has had
  function pickHarvest(st, t, volleys) {
    const unused = harvests.filter(h => !st.used.includes(h.source));
    if (g.reorder === false || !t || unused.length < 2) return unused[0] || null;
    const shots = Math.max(1, (t.volleys ?? VOLLEYS[t.side]) - (volleys || 0));
    const check = t.by !== 'partner' && t.check !== false && t.retries !== 0 ? 1 : 0;
    const group = unused.slice(0, shots + check);
    let best = null, bestCost = 0;
    const listed = driveCost(st, group, t.side, shots);
    for (const seq of sequences(group)) {
      const cost = driveCost(st, seq, t.side, shots);
      if (!best || cost < bestCost) { best = seq; bestCost = cost; }
    }
    return (listed - bestCost > REORDER_MIN_S ? best : group)[0];
  }
  const sequences = l => l.length < 2 ? [l] : l.flatMap((h, i) => sequences(l.filter((_, j) => j !== i)).map(rest => [h, ...rest]));
  // where a check is made from, after a pickup: at the garden end by Tilt check, at the loading end from Top flower Shot
  const checkEnd = st => SPOTS.loading.includes(st.at) || st.at === 'cornerPL' || st.at === 'loadingPL' || st.at === 'topFlower' || (PB.xyOf(st.at) && PB.xyOf(st.at).y >= FK.HIVE_MID_Y) ? 'loading' : 'garden';
  // after a Left flower harvest the check is made right there (rule HC2, 2026-12-14, Mr Phil: a clear view, and the
  // harvest gives the hive time to settle); then the robot drives to the shot spot
  // a check after a Loading P/L harvest is made right there at PLL too (2026-12-28, Mr Phil), not at Top flower Shot
  const checkSpot = st => st.here && st.here.at === st.at ? 'here' : st.at === 'leftFlower' || st.at === 'loadingPL' ? 'here' : checkEnd(st) === 'garden' ? 'tiltCheck' : st.at === 'topFlowerShot' || st.at === 'topFlower' ? 'here' : 'topFlowerShot';
  // seconds of driving to collect seq in this order: the first `shots` harvests are shot at side, a further one is
  // taken to the check spot.  Built as real moves and timed by their gotos (timeout = estimate + margin)
  function driveCost(st, seq, side, shots) {
    const save = nextId, moves = [], s = cloneSt(st);
    const head = [{ id: 'c0', move: 'start', at: STARTS.includes(startAt) ? startAt : 'garden' }];
    if (s.at !== START_LOC[startAt]) head.push({ id: 'c1', move: 'goto', to: PB.LOC[s.at] });
    if (s.flowerDown) head.push({ id: 'c2', move: 'flower', position: 'down' });
    seq.forEach((h, i) => {
      const last = i >= shots;
      const shot = harvestMoves(s, h, moves, last || side !== 'loading');
      // the last pickup is taken to the check.  A check made at Left flower (HC2) is followed by a drive to the shot
      // spot (the retry), which the usual check spots don't need, so that drive is counted too (2026-12-14)
      if (last) { const at = checkSpot(s); if (at !== 'here') { moves.push(mv({ move: 'goto', to: PB.LOC[at] })); s.at = at; }
        else if (s.at === 'leftFlower') shotMoves(s, side, shotDefault(), moves); }
      else if (!shot) shotMoves(s, side, shotDefault(), moves);
    });
    nextId = save;
    const built = PB.build({ moves: head.concat(moves), goals: g }, points), mine = new Set(moves.map(m => m.id));
    const margin = 1.5, sum = bs => bs.reduce((t, b) => t
      + (b.type === 'goto' && mine.has(b.move) ? b.timeoutMs / 1000 - margin
        : b.type === 'path' && mine.has(b.move) ? b.blocks.reduce((a, leg) => a + leg.timeoutMs / 1000, 0) - margin
        : sum(b.blocks || [])), 0);
    const straight = built.warnings.filter(w => mine.has(w.id) && /no clear way round/.test(w.text)).length;
    return sum(built.blocks) + straight * UNROUTED_S;
  }
  // the moves of one harvest.  hold: keep the balls (Top flower's cycle otherwise shoots at Top flower Shot itself;
  // returns true when it did)
  function harvestMoves(st, h, out, hold) {
    if (h.source !== 'topFlower') flushShot(st, out);
    st.used.push(h.source);
    if (h.source === 'topFlower') {
      // already at Top flower Shot / Loading shot 1: lower the flower there; from anywhere else the cycle drives
      // straight to the flower, with no stop at Top flower Shot (2026-12-14, Mr Phil), unless a volley is still to be
      // shot: then it stops there, shoots, and runs in with the intake running (2026-12-26, Mr Phil, rule TP2)
      const shotFirst = !!st.flowerShot; st.flowerShot = false;
      const there = !shotFirst && (st.at === 'topFlowerShot' || st.at === 'loadingShot1');
      if (there && !st.flowerDown) out.push(mv({ move: 'flower', position: 'down' }));
      out.push(mv(Object.assign({ move: 'topFlowerCycle', firstShot: shotFirst ? 'outside' : 'no' }, there ? {} : { approach: 'direct' },
        hold ? { shoot: 'no' } : {})));
      // the double shoot ends at the flower (its second volley is fired where it collected, 2026-12-24,
      // Mr Phil); any other cycle drives out to Top flower Shot
      st.at = shotFirst && !hold ? 'topFlower' : 'topFlowerShot'; st.flowerDown = false; st.here = null;
      return !hold;
    }
    out.push(mv(Object.assign({ move: 'harvest', source: h.source }, h.source === 'leftFlower' ? { approach: 'direct' } : {})));   // LF1
    st.at = HARVEST_END[h.source]; st.flowerDown = h.source === 'leftFlower';
    st.here = h.shootHere && SHOOT_HERE[h.source] ? { at: st.at, side: SHOOT_HERE[h.source] } : null;
    return false;
  }
  // a volley that shotMoves() left for the Top flower cycle, when something else comes first: shoot it at Top flower Shot
  function flushShot(st, out) {
    if (!st.flowerShot) return;
    st.flowerShot = false;
    out.push(mv({ move: 'shootAt', at: 'topFlowerShot' }));
  }
  // a volley at side with shot options s; returns the list the run carries on in (a timed-out wait parks in its own branch)
  // downAfter: the next harvest is Top flower, so a shot at Top flower Shot lowers the flower on the way (as the hand
  // plans do), ready for the cycle
  // onTimeout(list): fills the timed-out branch of a wait with a timeout (default: park)
  function shotMoves(st, side, s, out, downAfter, onTimeout) {
    s = s || shotDefault();
    const here = st.here && st.here.at === st.at && st.here.side === side;   // shoot where it collected
    const spot = here ? st.at : spotFor(side, st.at, st);
    st.here = null; st.fired = true;
    if (s.delayMs > 0) out.push(mv({ move: 'wait', ms: s.delayMs }));
    toGarden(st, side, spot, out);
    if (s.condition === 'waitUp') {
      const m = mv({ move: 'waitUpAt', at: spot, waitMs: s.waitMs > 0 ? s.waitMs : 0, shot: [], timedOut: [] });
      out.push(m);
      st.at = spot; st.flowerDown = false;
      if (m.waitMs > 0) { if (onTimeout) onTimeout(m.timedOut); else m.timedOut.push(...parkMoves()); return m.shot; }
      return out;
    }
    const down = downAfter && spot === 'topFlowerShot' && spot !== st.at;
    if (down) {
      // the Top flower cycle comes next: leave the volley to it (its first shot, at Top flower Shot, 2026-12-26, Mr Phil);
      // harvestMoves() takes it up (flushShot() if something else comes first)
      st.at = spot; st.flowerDown = false; st.flowerShot = true;
      return out;
    }
    out.push(spot === st.at ? mv({ move: 'shoot' }) : mv(Object.assign({ move: 'shootAt', at: spot }, down ? { flowerDown: 'onTheWay' } : {})));
    st.at = spot; st.flowerDown = down;
    return out;
  }
  // from a loading shot spot with no route to the garden spot, a straight drive hits the hive legs: take the standard
  // crossing (by Garden lane) first
  function toGarden(st, side, spot, out) {
    const atLoading = SPOTS.loading.includes(st.at) || (PB.xyOf(st.at) && PB.xyOf(st.at).y >= FK.HIVE_MID_Y);
    if (side !== 'garden' || !atLoading || (ROUTES[spot] || {})[st.at]) return;
    out.push(mv({ move: 'cross', to: 'garden' }));
    st.at = 'gardenLane';
  }
  const cloneSt = st => Object.assign({}, st, { used: st.used.slice() });
  // the tip at index i as this branch sees it: ownTip = a partner's tip that timed out, now ours to make
  const tipAt = (st, i) => i === st.ownTip
    ? { side: tips[i].side, by: 'us', volleys: VOLLEYS[tips[i].side], check: false } : tips[i];
  const later = [];   // branches made after the main run, so its move ids (and tuned values) don't depend on them
  // the partner's side is up (or taken as up): shoot at the side after it (tip ni), then go on.  true = branched
  function afterPartner(st, ni, s, out, onTimeout) {
    const next = tips[ni];
    out = shotMoves(st, next.side, s, out, false, onTimeout);
    st.pollen = false; st.shot = null;
    st.tip = ni; st.volleys = 1;
    return { done: finishVolley(st, out), out };
  }
  // PT1: the wait for the partner's tip timed out: drive to their side; if it is still up, tip it ourselves
  function tipIt(st, ni, list) {
    const side = tips[st.tip].side, spot = side === 'garden' ? 'tiltCheck' : spotFor(side, st.at, st);
    toGarden(cloneSt(st), side, spot, list);
    const m = mv({ move: 'tipCheck', at: spot, waitMs: CHECK_WAIT_MS, up: [], tipped: [] });
    list.push(m);
    const late = cloneSt(st); late.at = spot; late.flowerDown = false;   // down: the partner was only late
    const back = afterPartner(late, ni, shotDefault(), m.tipped);
    if (!back.done) run(late, back.out);
    const own = cloneSt(st); own.at = spot; own.flowerDown = false;      // still up: ours to tip, holding the pollen
    own.ownTip = own.tip; own.shot = null;
    run(own, m.up);
  }

  // one branch of the run, from state st, into list out
  function run(st, out) {
    for (let guard = 0; guard < 40; guard++) {
      if (!tips[st.tip]) break;
      const t = tipAt(st, st.tip);
      if (t.by === 'partner' && t.waitAt === 'here') {
        // rule PT2 (2026-12-15, Mr Phil; the tip's "wait at: this side"): the partner tips the side at OUR end.  From here that tip is seen as the hive
        // going DOWN, so wait at this side's shot spot for down (waitDownAt).  Tipped in time: carry on to the next tip
        // with our pollen.  Not in time: shoot it ourselves there (no check or retry), then on to the next tip
        if (!st.pollen) {
          const h = pickHarvest(st, { side: t.side, volleys: 1, check: false }, 0);
          if (!h) { warn('noHarvest' + st.tip, 'no pollen to shoot if the partner doesn’t tip our side in time'); break; }
          warn('pt2' + st.tip, `rule PT2: the robot harvests ${SOURCE_LABEL[h.source]} before it waits for the partner’s ${SIDE_LABEL[t.side].toLowerCase()} tip, so it can shoot it if they don’t`);
          harvestMoves(st, h, out, true);
          st.shot = h.shot; st.pollen = true;
        }
        flushShot(st, out);
        // already at that side's end (e.g. a G1 start, 2026-12-16, Mr Phil): wait right here, so a tip in time costs no
        // drive; otherwise drive to the side's shot spot first
        const here = sideAt(st.at) === t.side, spot = here ? 'here' : spotFor(t.side, st.at, st);
        if (!here) toGarden(st, t.side, spot, out);
        const park = t.onTimeout === 'park' && t.waitMs > 0;   // not down in time: park (keeping the pollen), else we tip it
        const m = mv({ move: 'waitDownAt', at: spot, waitMs: t.waitMs > 0 ? t.waitMs : 0, onTimeout: park ? 'park' : 'branch', tipped: [], timedOut: [] });
        out.push(m);
        note('pt2' + st.tip, `${SIDE_LABEL[t.side]}: the partner tips it at our end, so the robot waits ${here ? 'where it is' : 'at ' + (PB.LOC_LABEL[spot] || spot)} for it to go down; not in time, ${park ? 'it parks' : 'it shoots it (the shot spot as usual)'} (rule PT2)`);
        if (!here) { st.at = spot; st.flowerDown = false; st.here = null; }
        const own = cloneSt(st);
        advance(st);
        run(st, m.tipped);   // the partner tipped it: our pollen goes to the next tip
        if (park) { if (parkAt !== 'none') m.timedOut.push(...parkMoves()); else nextId++; }
        else if (m.waitMs > 0) { own.ownTip = own.tip; later.push(() => run(own, m.timedOut)); }   // ours to tip, not checked or retried
        return;
      }
      if (t.by === 'partner') {
        // wait for the partner's tip: shoot at the side after it once that side is up
        const ni = tips.findIndex((x, i) => i > st.tip && x.by !== 'partner');
        if (ni < 0) break;
        const next = tips[ni];
        if (!st.pollen) {
          const h = pickHarvest(st, next, 0);
          if (!h) { warn('noHarvest' + st.tip, 'no harvest left to shoot while waiting for the partner'); break; }
          warn('or1', `rule OR1: the robot harvests ${SOURCE_LABEL[h.source]} and then holds the pollen while it waits for the partner’s ${SIDE_LABEL[t.side].toLowerCase()} tip; reorder the goals if that is not wanted`);
          harvestMoves(st, h, out, true);
          st.shot = h.shot;
        }
        const s = Object.assign({}, st.shot || shotDefault(), { condition: 'waitUp', waitMs: t.waitMs || 0 });
        const at = st, ours = t.onTimeout !== 'tip' ? null : list => {
          const held = cloneSt(at);
          if (parkAt !== 'none') nextId++;   // the park's id, so the main run's ids are the same as with "park"
          later.push(() => tipIt(held, ni, list));
        };
        const r = afterPartner(st, ni, s, out, ours);
        if (r.done) return;
        out = r.out;
        continue;
      }
      // a tip of ours: get pollen, shoot it at this side
      if (!st.pollen) {
        const h = pickHarvest(st, t, st.volleys);
        if (!h) break;
        if (harvestMoves(st, h, out, t.side !== 'loading')) {   // Top flower for the loading side: its cycle has shot already
          st.volleys++;
          if (finishVolley(st, out)) return;
          continue;
        }
        st.pollen = true; st.shot = h.shot;
      }
      const more = st.volleys + 1 < (t.volleys ?? VOLLEYS[t.side]);   // this tip needs another volley after this one
      // what comes next, as seen from the shot spot
      const peek = more ? pickHarvest(Object.assign(cloneSt(st), { at: spotFor(t.side, st.at, st), flowerDown: false }), t, st.volleys + 1) : null;
      out = shotMoves(st, t.side, st.shot, out, !!peek && peek.source === 'topFlower');
      st.pollen = false; st.shot = null; st.volleys++;
      if (finishVolley(st, out)) return;
    }
    flushShot(st, out);
    out.push(...parkMoves());
  }
  // after a volley: once the tip has had its planned volleys, pick up the next harvest, check nearby and branch (tipped:
  // carry it on; still up: shoot it, the one retry), or assume it tipped.  true = branched (the run is finished)
  function finishVolley(st, out) {
    const t = tips[st.tip] && tipAt(st, st.tip);
    if (!t || st.volleys < (t.volleys ?? VOLLEYS[t.side])) return false;
    if (t.by === 'partner' || t.check === false || t.retries === 0) { advance(st); return false; }
    // rule CF1 (2026-12-15, Mr Phil): a plan with only one tip of ours checks first, where it shot, after
    // ONE_TIP_WAIT_MS; tipped: nothing is left to do (park); still up: then collect the retry and shoot it.  Harvesting
    // before the check (HC1) only pays off when the volley missed
    // (no harvest left for a retry: no check, as before)
    const r1 = tips.filter(x => x.on !== false && x.by !== 'partner').length === 1 ? pickHarvest(st, null) : null;
    if (r1) {
      const m = mv({ move: 'tipCheck', at: 'here', waitMs: ONE_TIP_WAIT_MS, up: [], tipped: [] });
      out.push(m);
      const done = cloneSt(st); advance(done); run(done, m.tipped);
      const still = cloneSt(st);
      if (!harvestMoves(still, r1, m.up, true)) shotMoves(still, t.side, Object.assign({}, r1.shot, { condition: 'now' }), m.up);
      advance(still); run(still, m.up);
      return true;
    }
    const h = pickHarvest(st, null);
    if (!h) { advance(st); return false; }
    harvestMoves(st, h, out, true);
    const end = checkEnd(st), at = checkSpot(st);
    const far = end !== t.side;   // the other end reads the other side: "up" there means ours has tipped
    // at Left flower: the tool stays down through the check, the next drive raises it (flowerUp no)
    const m = mv(Object.assign({ move: 'tipCheck', at, waitMs: 0, up: [], tipped: [] }, far ? { far: true } : {},
      at === 'here' && st.at === 'leftFlower' ? { flowerUp: 'no' } : {}));
    out.push(m);
    if (at !== 'here') { st.at = at; st.flowerDown = false; st.here = null; }
    st.pollen = true; st.shot = h.shot;
    const done = cloneSt(st); advance(done);
    run(done, far ? m.up : m.tipped);
    const still = cloneSt(st);
    const list = shotMoves(still, t.side, Object.assign({}, h.shot, { condition: 'now' }), far ? m.tipped : m.up);
    still.pollen = false; still.shot = null; advance(still);
    run(still, list);
    return true;
  }
  function advance(st) { st.tip++; st.volleys = 0; }   // the target tip is done: the next one is the target

  const moves = [mv({ move: 'start', at: STARTS.includes(startAt) ? startAt : 'garden' })];
  if (g.start && g.start.delayMs > 0) moves.push(mv({ move: 'wait', ms: g.start.delayMs }));
  const st = { at: START_LOC[startAt] || 'gardenStart', pollen: !(g.start && g.start.preload === false),
    shot: g.start && g.start.shot && Object.assign({}, g.start.shot, { delayMs: 0 }),   // the preload has no shot delay (Start delay does that)
    used: [], tip: 0, volleys: 0, flowerDown: false };
  run(st, moves);
  while (later.length) later.shift()();
  return { moves, warnings, notes };
}

// Tuned values (a number changed on a generated block) live in the moves' `tune`.  A rebuild from the goals makes new
// move objects; this copies each old move's tune onto the new move with the same id when it is still the same move.
function carryTune(oldMoves, newMoves) {
  const old = {};
  (function w(ms) { for (const m of ms || []) { old[m.id] = m; for (const l of (PB.KINDS[m.move] || {}).lists || []) w(m[l]); } })(oldMoves);
  const same = (a, b) => a.move === b.move && a.at === b.at && a.source === b.source && a.to === b.to && a.position === b.position;
  (function w(ms) { for (const m of ms || []) {
    const o = old[m.id]; if (o && o.tune && same(o, m)) m.tune = JSON.parse(JSON.stringify(o.tune));
    for (const l of (PB.KINDS[m.move] || {}).lists || []) w(m[l]);
  } })(newMoves);
  return newMoves;
}

const startEnd = at => LOADING_STARTS.includes(at) ? 'loading' : 'garden';   // the end of the field a start is at
const GOALPLAN = { startEnd, SHOOT_HERE, STARTS, SOURCES, SOURCE_LABEL, SIDE_LABEL, START_LABEL, PARK_LABEL, VOLLEYS, doEverything, expand,
  allowed, carryTune, describeTip, describeShot, shotDefault };
if (typeof module !== 'undefined' && module.exports) module.exports = GOALPLAN; else root.GOALPLAN = GOALPLAN;
})(typeof window !== 'undefined' ? window : this);
