// Suggest (goal planner, 2026-12-14): searches small changes to a plan's goals and ranks what comes out, so Stinger can
// show options the person may not have thought of.  Each candidate is expanded (goals.js), built (moves.js) and run in
// The Hive's simulator (hive_sim.js) with every volley Good, and again with the first volley a Miss.
//
// Score (the user's choice): tips completed within 30 s, then balls shot into a side that was up within 30 s, then the
// time the run ends (after tips: how many runs end within 30 s).  Tips and balls are added over both runs (all Good, and first volley missed), so a change that
// only saves time when every shot goes in (e.g. dropping check & retry) doesn't win.  Ties keep the plan closest to the
// current one.
//
// What it may change: harvests on / off / order (and add a missing one), volleys per tip of ours, check & retry, the
// park side, and "shoot here" / "shoot while collecting" on the harvests that can.  Never: the start, the partner's
// tips and their waits, delays.  A partner tip of the garden side is simulated as a partner at Garden start 2 that
// shoots its preload at once; a loading-side partner tip is not simulated (its wait then times out).
//
// Runs in the planner (window.GOALSUGGEST; needs field.js, moves.js, goals.js, hive_sim.js) and in Node.
(function (root) {
"use strict";
const node = typeof module !== 'undefined' && module.exports;
const GO = node ? require('./goals.js') : root.GOALPLAN;
const PB = node ? require('./moves.js') : root.PLAYBOOK;
const HS = node ? require('./hive_sim.js') : root.HIVESIM;
const BUDGET = 30;

const clone = v => JSON.parse(JSON.stringify(v));
const key = g => JSON.stringify([g.harvest.map(h => [h.source, h.on !== false, !!h.shootHere]),
  g.tips.map(t => [t.on !== false, t.volleys ?? null, t.check !== false && t.retries !== 0]), g.park && g.park.at, g.reorder !== false, g.spots === 'computed']);

// one candidate: { ok, tips, balls, end, missTips, missEnd, blocks, startPose, errors }
function evaluate(goals, points) {
  const ex = GO.expand(goals, points);
  const r = PB.build({ moves: ex.moves, goals }, points);
  if (r.errors.length) return { ok: false, errors: r.errors.map(e => e.text) };
  const plan = { startPose: r.startPose, blocks: r.blocks };
  const robots = [{ name: 'Us', plan }];
  const tips = (goals.tips || []).filter(t => t.on !== false);
  if (tips.some(t => t.by === 'partner' && t.side === 'garden')) {
    const p = (points || []).find(q => q.id === 'p29') || { x: 30, y: 10 };
    robots.push({ name: 'Partner', plan: { startPose: { x: p.x, y: p.y, headingDeg: -90 }, blocks: [{ type: 'shoot', minShootTimeMs: 0 }] } });
  }
  const sim = shots => {
    const res = HS.run({ robots: shots ? [Object.assign({ shots }, robots[0]), ...robots.slice(1)] : robots, points, dt: 0.05, maxTime: 45 });
    const by30 = e => e.t <= BUDGET + 1e-9;
    const tipN = res.events.filter(e => e.kind === 'volley' && e.result === 'tip' && by30(e)).length;
    const us = res.robots[0];
    const balls = us.volleys.filter(v => v.t1 <= BUDGET + 1e-9 && res.events.some(e => e.kind === 'volley' && e.robot === 0 && e.key === v.key
      && Math.abs(e.t - v.t1) < 0.06 && (e.result === 'good' || e.result === 'tip'))).reduce((a, v) => a + Math.max(v.balls, 1), 0);
    return { tips: tipN, balls, end: us.done ? us.endT : 99 };
  };
  const good = sim(null);
  const first = HS.listShoots(plan)[0];
  const miss = first ? sim({ [first.key]: 'miss' }) : good;
  return { ok: true, tips: good.tips, balls: good.balls, end: good.end, missTips: miss.tips, missBalls: miss.balls, missEnd: miss.end,
    straight: r.warnings.filter(w => /no standard route/.test(w.text)).length,
    blocked: r.warnings.filter(w => /no clear way round/.test(w.text)).length,
    blocks: r.blocks, startPose: r.startPose, warnings: ex.warnings.concat(r.warnings).map(w => w.text) };
}
// after tips: how many of the two runs end (park) within 30 s, so a run that misses the park isn't preferred for balls
const T = e => e.tips + e.missTips, B = e => e.balls + e.missBalls, P = e => (e.end <= BUDGET ? 1 : 0) + (e.missEnd <= BUDGET ? 1 : 0);
const better = (a, b) => T(a) !== T(b) ? T(a) > T(b) : P(a) !== P(b) ? P(a) > P(b) : B(a) !== B(b) ? B(a) > B(b)
  : Math.abs(a.end - b.end) > 0.05 ? a.end < b.end : a.steps < b.steps;
const cmp = (a, b) => better(a, b) ? -1 : better(b, a) ? 1 : 0;

// every one-step change of goals g: [{ goals, what }]
function neighbours(g) {
  const out = [], add = (what, fn) => { const c = clone(g); fn(c); out.push({ goals: c, what }); };
  const at = (g.start && g.start.at) || 'garden', L = GO.SOURCE_LABEL;
  g.harvest.forEach((h, i) => {
    if (!GO.allowed(at, h.source)) return;
    add(`${h.on === false ? 'use' : 'drop'} ${L[h.source]}`, c => { c.harvest[i].on = h.on === false; });
    if (h.on === false) return;
    if (i > 0) add(`${L[h.source]} earlier`, c => { c.harvest.splice(i - 1, 0, c.harvest.splice(i, 1)[0]); });
    if (i > 1) add(`${L[h.source]} first`, c => { c.harvest.unshift(c.harvest.splice(i, 1)[0]); });
    if (GO.SHOOT_HERE[h.source]) add(`${h.shootHere ? 'no ' : ''}${h.source === 'topFlower' ? 'shoot while collecting at' : 'shoot at'} ${L[h.source]}`, c => { c.harvest[i].shootHere = !h.shootHere; });
  });
  for (const s of GO.SOURCES) if (GO.allowed(at, s) && !g.harvest.some(h => h.source === s))
    add(`add ${L[s]}`, c => { c.harvest.push({ source: s, on: true, optional: false, shot: GO.shotDefault() }); });
  g.tips.forEach((t, i) => {
    if (t.on === false || t.by === 'partner') return;
    const v = t.volleys ?? GO.VOLLEYS[t.side], side = GO.SIDE_LABEL[t.side].toLowerCase();
    if (v < 3) add(`${side} tip ${i + 1}: ${v + 1} volleys`, c => { c.tips[i].volleys = v + 1; });
    if (v > 1) add(`${side} tip ${i + 1}: ${v - 1} volley${v - 1 === 1 ? '' : 's'}`, c => { c.tips[i].volleys = v - 1; });
    const ck = t.check !== false && t.retries !== 0;
    add(`${side} tip ${i + 1}: ${ck ? 'no' : ''} check & retry`, c => { c.tips[i].check = !ck; delete c.tips[i].retries; });
  });
  add(g.spots === 'computed' ? 'fixed shot spots' : 'work out shot spots (SH2)', c => { c.spots = g.spots === 'computed' ? 'fixed' : 'computed'; });
  if (g.park && g.park.at !== 'none') add(`park ${g.park.at === 'left' ? 'right' : 'left'}`, c => { c.park.at = g.park.at === 'left' ? 'right' : 'left'; });
  return out;
}

// Beam search from the current goals.  opts: { beam (5), depth (3), limit (results, 6), budget (evaluations, 400) }
function suggest(goals, points, opts) {
  opts = Object.assign({ beam: 5, depth: 3, limit: 6, budget: 400 }, opts || {});
  const g0 = clone(goals); g0.harvest = g0.harvest || []; g0.tips = g0.tips || [];
  const seen = new Map(), t0 = Date.now();
  const base = Object.assign(evaluate(g0, points), { goals: g0, changes: [], steps: 0 });
  seen.set(key(g0), base);
  let frontier = [base];
  for (let d = 0; d < opts.depth && seen.size < opts.budget; d++) {
    const next = [];
    for (const f of frontier) for (const n of neighbours(f.goals)) {
      const k = key(n.goals); if (seen.has(k) || seen.size >= opts.budget) continue;
      const e = Object.assign(evaluate(n.goals, points), { goals: n.goals, changes: f.changes.concat(n.what), steps: d + 1 });
      seen.set(k, e);
      if (e.ok) next.push(e);
    }
    next.sort(cmp);
    frontier = next.slice(0, opts.beam);
  }
  const all = [...seen.values()].filter(e => e.ok && e !== base).sort(cmp);
  // the best few that beat the current plan, without repeating the same result (same score and moves)
  const list = [], shown = new Set();
  for (const e of all) {
    if (list.length >= opts.limit || !better(e, base)) break;
    const sig = JSON.stringify([e.tips, e.missTips, e.balls, e.end.toFixed(1)]);
    if (shown.has(sig)) continue;
    shown.add(sig); list.push(e);
  }
  return { base, list, tried: seen.size, ms: Date.now() - t0 };
}

const GOALSUGGEST = { suggest, evaluate, neighbours, BUDGET };
if (node) module.exports = GOALSUGGEST; else root.GOALSUGGEST = GOALSUGGEST;
})(typeof window !== 'undefined' ? window : this);
