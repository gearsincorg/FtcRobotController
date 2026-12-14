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
//     (wait for up, with its timeout) at the side after it
//   * the preload is shot at the target side first; then each harvest (the next unused one in the Harvest order) is
//     followed by a volley at the target side (never at a side that is not up, SH1)
//   * once a tip has had its volleys (garden side 1, the preload; loading side 2), a hive check (after the 750 ms
//     in-flight wait, HC1) splits the run: tipped -> the next tip is the target; still up -> a retry (RT1: the next
//     unused harvest, same side, check again) while retries are left, else park
//   * Top flower pollen can only go to the loading side with today's moves (the top flower cycle shoots at Top flower
//     Shot): while the garden side is the target it is passed over, and used later
//   * every branch ends with the park
//
// Runs in the planner (window.GOALPLAN; field.js already has a GOALS, the goal positions) and in Node (module.exports; tools/planner/goals_test.js).
(function (root) {
"use strict";

const PB = (typeof module !== 'undefined' && module.exports) ? require('./moves.js') : root.PLAYBOOK;
const CHECK_WAIT_MS = 750;   // HC1: a check right after our own volley waits for the last ball in flight

// ---------------------------------------------------------------- the goal catalogue (for the Goals tab)
const STARTS = ['garden', 'garden2', 'loading', 'corner', 'allianceWall'];
const SOURCES = ['gardenCorner', 'leftFlower', 'topFlower', 'preload', 'cornerPL'];
const SOURCE_LABEL = { gardenCorner: 'Garden corner', leftFlower: 'Left flower', topFlower: 'Top flower',
  preload: 'Alliance P/L', cornerPL: 'Corner P/L' };
const SIDE_LABEL = { garden: 'Garden side', loading: 'Loading side' };
const START_LABEL = { garden: 'G1 (garden)', garden2: 'G2 (garden 2)', loading: 'L1 (loading)', corner: 'PL (corner)',
  allianceWall: 'PR (alliance wall)' };
const PARK_LABEL = { left: 'Park left', right: 'Park right', none: 'no park' };
const VOLLEYS = { garden: 1, loading: 2 };   // volleys of ours that tip a side (the garden side starts part full)

// Shot spots by side (today's fixed spots; SH2 / computed spots come in a later phase).  Garden: Tilt check first
// (in the shot band), loading: Top flower Shot first (on the way to and from most harvests).
const SPOTS = { garden: ['tiltCheck', 'gardenClose', 'gardenShot', 'gardenShot2'],
                loading: ['topFlowerShot', 'loadingShot1', 'flowerLane'] };
// The place each harvest leaves the robot (moves.js locations)
const HARVEST_END = { gardenCorner: 'gardenCorner', leftFlower: 'leftFlower', preload: 'preload', cornerPL: 'cornerPL',
  topFlower: 'topFlowerShot' };
const START_LOC = { garden: 'gardenStart', garden2: 'gardenStart2', loading: 'loadingStart', corner: 'corner',
  allianceWall: 'allianceWall' };

const shotDefault = () => ({ delayMs: 0, condition: 'now', waitMs: 0 });

// "Do Everything" (design doc 3.6): every goal, in a sensible order, for this start.  A loading-end start waits for the
// partner's garden tip.
function doEverything(at) {
  at = STARTS.includes(at) ? at : 'garden';
  const loadingEnd = at === 'loading' || at === 'corner';
  const h = (source, optional) => ({ source, on: true, optional: !!optional, shot: shotDefault() });
  return {
    version: 1,
    start: { at, preload: true, delayMs: 0, shot: shotDefault() },
    tips: loadingEnd
      ? [{ side: 'garden', on: true, by: 'partner', waitMs: 5000 },
         { side: 'loading', on: true, by: 'us', volleys: VOLLEYS.loading, check: true, retries: 1, retryFrom: 'next' }]
      : [{ side: 'garden', on: true, by: 'us', volleys: VOLLEYS.garden, check: true, retries: 1, retryFrom: 'next' },
         { side: 'loading', on: true, by: 'us', volleys: VOLLEYS.loading, check: true, retries: 1, retryFrom: 'next' }],
    harvest: loadingEnd
      ? [h('topFlower'), h('cornerPL'), h('leftFlower'), h('gardenCorner', true)]
      : [h('gardenCorner'), h('topFlower'), h('leftFlower'), h('preload', true)],
    park: { at: loadingEnd ? 'left' : 'right' },
  };
}

// One line per goal, for the Goals tab and messages
function describeTip(t) {
  if (t.by === 'partner') return `${SIDE_LABEL[t.side]}: partner tips it (wait up to ${((t.waitMs || 0) / 1000) || '∞'} s)`;
  return `${SIDE_LABEL[t.side]}: ${t.volleys ?? VOLLEYS[t.side]} volley${(t.volleys ?? VOLLEYS[t.side]) === 1 ? '' : 's'}`
    + (t.check === false ? ', no check' : `, check, ${t.retries ?? 1} retr${(t.retries ?? 1) === 1 ? 'y' : 'ies'}`)
    + (t.retryFrom && t.retryFrom !== 'next' ? ` from ${SOURCE_LABEL[t.retryFrom]}` : '');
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
  const ROUTES = PB.routes().routes || {};
  let nextId = 1;
  const mv = o => Object.assign({ id: 'g' + (nextId++) }, o);
  const tips = (g.tips || []).filter(t => t.on !== false);
  const harvests = (g.harvest || []).filter(h => h.on !== false && SOURCES.includes(h.source));
  const parkAt = (g.park && g.park.at) || 'none';
  const parkMoves = () => parkAt === 'none' ? [] : [mv({ move: 'park', at: parkAt })];

  if (!tips.some(t => t.by !== 'partner')) warn('notips', 'no tip of ours is in the Tip order, so nothing is shot');
  for (const h of harvests) if (h.optional) { warn('optional', 'harvests marked “if time allows” are not dropped to fit 30 s yet (a later phase); check the time on the Check card'); break; }
  if (tips.length && tips[tips.length - 1].by === 'partner') warn('partnerLast', 'the last tip is the partner’s: nothing of ours follows it, so it is ignored');

  // the shot spot for a side, from where the robot is: here if it is one of the side's spots, else the first spot with
  // a standard route from here, else the first spot (moves.js then warns: driven straight)
  function spotFor(side, at) {
    const list = SPOTS[side];
    if (list.includes(at)) return at;
    return list.find(s => ROUTES[s] && ROUTES[s][at]) || list[0];
  }
  // the next unused harvest that can feed this side (preferring the tip's retry source on a retry)
  function pickHarvest(st, side, prefer, noTop) {   // noTop: not Top flower (its cycle shoots at once)
    const ok = h => !st.used.includes(h.source) && (h.source !== 'topFlower' || (side === 'loading' && !noTop));
    if (prefer && prefer !== 'next') { const p = harvests.find(h => h.source === prefer); if (p && ok(p)) return p; }
    for (const h of harvests) {
      if (ok(h)) return h;
      if (h.source === 'topFlower' && !st.used.includes('topFlower') && side === 'garden')
        warn('topGarden', 'Top flower pollen can only be shot at the loading side with today’s moves, so it is passed over while the garden side is the target');
    }
    return null;
  }
  // the moves of one harvest (Top flower: the whole top flower cycle, which shoots at Top flower Shot itself)
  function harvestMoves(st, h, out) {
    st.used.push(h.source);
    if (h.source === 'topFlower') {
      if (st.at === 'topFlowerShot' || st.at === 'loadingShot1') { if (!st.flowerDown) out.push(mv({ move: 'flower', position: 'down' })); }
      else if (['gardenCorner', 'tiltCheck', 'leftFlower'].includes(st.at)) out.push(mv({ move: 'cross', to: 'loading' }));
      else { out.push(mv({ move: 'goto', to: PB.LOC.topFlowerShot }), mv({ move: 'flower', position: 'down' })); }
      out.push(mv({ move: 'topFlowerCycle', firstShot: 'no' }));
      st.at = 'topFlowerShot'; st.flowerDown = false;
      return true;   // shot already
    }
    out.push(mv({ move: 'harvest', source: h.source }));
    st.at = HARVEST_END[h.source]; st.flowerDown = h.source === 'leftFlower';
    return false;
  }
  // a volley at side with shot options s; returns the list the run carries on in (a timed-out wait parks in its own branch)
  // downAfter: the next harvest is Top flower, so a shot at Top flower Shot lowers the flower on the way (as the hand
  // plans do), ready for the cycle
  function shotMoves(st, side, s, out, downAfter) {
    s = s || shotDefault();
    const spot = spotFor(side, st.at);
    if (s.delayMs > 0) out.push(mv({ move: 'wait', ms: s.delayMs }));
    if (s.condition === 'waitUp') {
      const m = mv({ move: 'waitUpAt', at: spot, waitMs: s.waitMs > 0 ? s.waitMs : 0, shot: [], timedOut: [] });
      out.push(m);
      st.at = spot; st.flowerDown = false;
      if (m.waitMs > 0) { m.timedOut.push(...parkMoves()); return m.shot; }
      return out;
    }
    const down = downAfter && spot === 'topFlowerShot' && spot !== st.at;
    out.push(spot === st.at ? mv({ move: 'shoot' }) : mv(Object.assign({ move: 'shootAt', at: spot }, down ? { flowerDown: 'onTheWay' } : {})));
    st.at = spot; st.flowerDown = down;
    return out;
  }
  const cloneSt = st => Object.assign({}, st, { used: st.used.slice() });

  // one branch of the run, from state st, into list out
  function run(st, out) {
    for (let guard = 0; guard < 40; guard++) {
      const t = tips[st.tip];
      if (!t) break;
      if (t.by === 'partner') {
        // wait for the partner's tip: shoot at the side after it once that side is up
        const ni = tips.findIndex((x, i) => i > st.tip && x.by !== 'partner');
        if (ni < 0) break;
        const next = tips[ni];
        if (!st.pollen) {
          const h = pickHarvest(st, next.side, null, true);
          if (!h) { warn('noHarvest' + st.tip, 'no harvest left to shoot while waiting for the partner'); break; }
          warn('or1', `rule OR1: the robot harvests ${SOURCE_LABEL[h.source]} and then holds the pollen while it waits for the partner’s ${SIDE_LABEL[t.side].toLowerCase()} tip; reorder the goals if that is not wanted`);
          harvestMoves(st, h, out);
          st.shot = h.shot;
        }
        const s = Object.assign({}, st.shot || shotDefault(), { condition: 'waitUp', waitMs: t.waitMs || 0 });
        out = shotMoves(st, next.side, s, out);
        st.pollen = false; st.shot = null;
        st.tip = ni; st.volleys = 1; st.retries = next.retries ?? 1;
        if (finishVolley(st, out)) return;
        continue;
      }
      // a tip of ours: get pollen, shoot it at this side
      if (!st.pollen) {
        const h = pickHarvest(st, t.side, st.retrying ? t.retryFrom : null);
        if (!h) { if (st.retrying) notes.push({ text: `${SIDE_LABEL[t.side]}: no harvest left for a retry on one branch, so it parks` }); break; }
        if (harvestMoves(st, h, out)) {   // Top flower: its cycle has shot already
          st.volleys++; st.retrying = false;
          if (finishVolley(st, out)) return;
          continue;
        }
        st.pollen = true; st.shot = h.shot;
      }
      const more = st.volleys + 1 < (t.volleys ?? VOLLEYS[t.side]);   // this tip needs another volley after this one
      const peek = more ? pickHarvest(cloneSt(st), t.side) : null;
      out = shotMoves(st, t.side, st.shot, out, !!peek && peek.source === 'topFlower');
      st.pollen = false; st.shot = null; st.volleys++; st.retrying = false;
      if (finishVolley(st, out)) return;
    }
    out.push(...parkMoves());
  }
  // after a volley: once the tip has had its volleys, check (two branches) or assume it tipped.  true = branched (done)
  function finishVolley(st, out) {
    const t = tips[st.tip];
    if (!t || st.volleys < (t.volleys ?? VOLLEYS[t.side])) return false;
    if (t.check === false || t.by === 'partner') { advance(st); return false; }
    const m = mv({ move: 'tipCheck', at: 'here', waitMs: CHECK_WAIT_MS, up: [], tipped: [] });
    out.push(m);
    const tipped = cloneSt(st); advance(tipped);
    const up = cloneSt(st);
    run(tipped, m.tipped);
    if (up.retries > 0) { up.retries--; up.retrying = true; run(up, m.up); }
    else m.up.push(...parkMoves());
    return true;
  }
  function advance(st) {   // the target tip is done: the next one is the target
    st.tip++; st.volleys = 0; st.retrying = false;
    const n = tips[st.tip]; st.retries = n ? (n.retries ?? 1) : 0;
  }

  const startAt = (g.start && g.start.at) || 'garden';
  const moves = [mv({ move: 'start', at: STARTS.includes(startAt) ? startAt : 'garden' })];
  if (g.start && g.start.delayMs > 0) moves.push(mv({ move: 'wait', ms: g.start.delayMs }));
  const st = { at: START_LOC[startAt] || 'gardenStart', pollen: !(g.start && g.start.preload === false), shot: g.start && g.start.shot,
    used: [], tip: 0, volleys: 0, retries: tips[0] ? (tips[0].retries ?? 1) : 0, retrying: false, flowerDown: false };
  run(st, moves);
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

const GOALPLAN = { STARTS, SOURCES, SOURCE_LABEL, SIDE_LABEL, START_LABEL, PARK_LABEL, VOLLEYS, doEverything, expand,
  carryTune, describeTip, describeShot, shotDefault };
if (typeof module !== 'undefined' && module.exports) module.exports = GOALPLAN; else root.GOALPLAN = GOALPLAN;
})(typeof window !== 'undefined' ? window : this);
