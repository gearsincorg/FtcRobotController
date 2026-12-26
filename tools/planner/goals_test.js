// Test for goals.js: the "Do Everything" goals for every start expand to moves that moves.js builds without errors,
// and every branch ends with the park.  Run:  node tools/planner/goals_test.js
//   --show   print each start's move tree
//   --write DIR   also write each start's plan to DIR/GOALS-<start>.json (for check.py --times)
"use strict";
const fs = require('fs'), path = require('path');
const PB = require('./moves.js'), GO = require('./goals.js');
const window = {}; eval(fs.readFileSync(path.join(__dirname, 'points.js'), 'utf8'));
const POINTS = window.PLAN_POINTS.points;
eval(fs.readFileSync(path.join(__dirname, 'routes.js'), 'utf8')); PB.setRoutes(window.PLAN_ROUTES);
const show = process.argv.includes('--show'), wi = process.argv.indexOf('--write'), outDir = wi > 0 ? process.argv[wi + 1] : null;

let bad = 0;
const ok = (cond, text) => { console.log((cond ? 'ok   ' : 'FAIL ') + text); if (!cond) bad++; };
function tree(ms, ind) { for (const m of ms) { console.log(ind + PB.describe(m) + '  [' + m.id + ']');
  for (const l of PB.shownLists(m)) { console.log(ind + '  ' + PB.LIST_LABEL[l] + ':'); tree(m[l] || [], ind + '    '); } } }
function leaves(ms, out = []) {   // the last move of every run
  const last = ms[ms.length - 1];
  const ls = last ? PB.shownLists(last).filter(l => (last[l] || []).length || last.move === 'tipCheck') : [];
  if (!ls.length) out.push(last); else for (const l of ls) leaves(last[l], out);
  return out;
}

function check(name, goals, wantPark) {
  const ex = GO.expand(goals, POINTS);
  const plan = { name, version: 1, keepOut: [], blocks: [], moves: ex.moves, goals };
  const r = PB.build(plan, POINTS);
  if (show) { console.log('--- ' + name); tree(ex.moves, '  '); for (const w of ex.warnings.concat(r.warnings)) console.log('  warn ' + w.text); }
  ok(!r.errors.length, `${name}: builds without errors${r.errors.length ? ' (' + r.errors.map(e => e.text).join('; ') + ')' : ''}`);
  if (wantPark) ok(leaves(ex.moves).every(m => m && m.move === 'park'), `${name}: every branch ends with the park`);
  if (outDir) { plan.startPose = r.startPose; plan.blocks = r.blocks; fs.mkdirSync(outDir, { recursive: true });
    fs.writeFileSync(path.join(outDir, name + '.json'), JSON.stringify(plan, null, 2)); }
  return { ex, r };
}

for (const at of GO.STARTS) check('GOALS-' + at, GO.doEverything(at), true);

// same goals -> same moves (stable ids, so tuned values carry over)
const a = GO.expand(GO.doEverything('garden'), POINTS), b = GO.expand(GO.doEverything('garden'), POINTS);
ok(JSON.stringify(a.moves) === JSON.stringify(b.moves), 'expand is repeatable');
a.moves[1].tune = { goto: { headingDeg: 123 } };
GO.carryTune(a.moves, b.moves);
ok(b.moves[1].tune && b.moves[1].tune.goto.headingDeg === 123, 'carryTune keeps a tuned value on the same move');

// H2: no source twice on any branch
(function () {
  let twice = false;
  (function walk(ms, used) { for (const m of ms) {
    const src = m.move === 'harvest' ? m.source : m.move === 'topFlowerCycle' ? 'topFlower' : null;
    if (src) { if (used.includes(src)) twice = true; used = used.concat(src); }
    for (const l of PB.shownLists(m)) walk(m[l] || [], used.slice());
  } })(a.moves, []);
  ok(!twice, 'no harvest twice on any branch (H2)');
})();

// no preload, no checks, shot delay + wait for up
const g = GO.doEverything('garden');
g.start.preload = false; g.tips[0].check = false; g.harvest[0].shot = { delayMs: 500, condition: 'waitUp', waitMs: 3000 };
const r2 = check('GOALS-variant', g, false);
ok(r2.ex.moves[1].move === 'harvest', 'no preload: the run starts with a harvest');
ok(JSON.stringify(r2.ex.moves).includes('"waitUpAt"'), 'shot condition wait for up gives a wait for up move');

// partner tip on a garden start with no preload: order warning OR1
const g3 = GO.doEverything('garden'); g3.start.preload = false; g3.tips[0] = { side: 'garden', on: true, by: 'partner', waitMs: 4000 };
const r3 = check('GOALS-or1', g3, false);
ok(r3.ex.warnings.some(w => /OR1/.test(w.text)), 'harvest while waiting for the partner warns (OR1)');

// Today's hand plans written as goals (design doc phase 1 check).  With --write DIR they are written there too as
// GOALS-<plan>.json; compare with  python tools/playbook/check.py tools/plans/<plan>.json DIR/GOALS-<plan>.json --times
const t = (side, o) => Object.assign({ side, on: true, by: 'us', volleys: GO.VOLLEYS[side], check: true, retries: 1, retryFrom: 'next' }, o || {});
const h = (source, o) => Object.assign({ source, on: true, optional: false, shot: GO.shotDefault() }, o || {});
const HAND = {
  'Garden-1Tip-PR': { version: 1, start: { at: 'garden', preload: true, delayMs: 0, shot: GO.shotDefault() },
    tips: [t('garden')], harvest: [h('gardenCorner')], park: { at: 'right' } },
  'Garden-Solo-PR': { version: 1, start: { at: 'garden', preload: true, delayMs: 0, shot: GO.shotDefault() },
    tips: [t('garden'), t('loading', { retries: 0 }), t('garden', { volleys: 2, retries: 0 })], harvest: [h('gardenCorner'), h('topFlower'), h('leftFlower')], park: { at: 'right' } },
  'A-Loading': { version: 1, start: { at: 'loading', preload: true, delayMs: 0, shot: GO.shotDefault() },
    tips: [{ side: 'garden', on: true, by: 'partner', waitMs: 14000 }, t('loading', { retries: 0 }), t('garden', { volleys: 2, retries: 0 })],
    harvest: [h('topFlower'), h('leftFlower')], park: { at: 'right' } },
};
for (const [name, goals] of Object.entries(HAND)) check('GOALS-' + name, goals, true);


// H3: a loading-end start never harvests a P/L, even when the Harvest order lists one
for (const at of ['loading', 'corner']) {
  const gp = GO.doEverything(at); gp.harvest.unshift({ source: 'cornerPL', on: true, optional: false, shot: GO.shotDefault() });
  const e = GO.expand(gp);
  ok(!/"(preload|cornerPL)"/.test(JSON.stringify(e.moves.filter(m => m.move !== 'start'))) && e.warnings.some(w => w.text.includes('H3')), 'H3: no P/L harvest from ' + at);
  ok(PB.build({ moves: [{ id: 'm1', move: 'start', at }, { id: 'm2', move: 'harvest', source: 'cornerPL' }] }).errors.some(x => JSON.stringify(x).includes('H3')), 'H3: a hand-added P/L harvest is an error from ' + at);
}

// PT1: a partner tip that times out can be tipped by us
{
  const base = GO.doEverything('loading'), tip = GO.doEverything('loading'); tip.tips[0].onTimeout = 'tip';
  const a = GO.expand(base, POINTS), b = GO.expand(tip, POINTS);
  const wait = ms => ms.find(m => m.move === 'waitUpAt');
  ok(wait(a.moves).timedOut.length === 1 && wait(a.moves).timedOut[0].move === 'park', 'PT1: default parks on a timeout');
  const chk = wait(b.moves).timedOut.find(m => m.move === 'tipCheck');
  ok(!(PB.build({ moves: b.moves }, POINTS).warnings || []).some(w => /to Tilt check/.test(w.text)), 'PT1: the drive to the partner side is on a standard route');
  ok(chk && chk.move === 'tipCheck' && chk.at === 'tiltCheck' && chk.up[0].move === 'shoot', 'PT1: check the partner side; still up: shoot there');
  ok(chk.tipped.length > 0 && chk.tipped[0].move === 'shootAt' && chk.tipped[0].at !== 'tiltCheck', 'PT1: already down: back to the next side');
  ok(chk.up.length > 1 && chk.up[1].move !== 'tipCheck', 'PT1: our shot at the partner side is not checked or retried');
  ok(JSON.stringify(wait(a.moves).shot) === JSON.stringify(wait(b.moves).shot), 'PT1: the on-time run is unchanged, ids included');
  const built = PB.build({ moves: b.moves }, POINTS);
  ok(!built.errors.length, 'PT1: builds without errors' + (built.errors.length ? ': ' + JSON.stringify(built.errors) : ''));
}

// PT2: a garden start waits at the garden side for the partner to tip it (seen as down); not in time: we shoot it
{
  const gp = GO.doEverything('garden'); gp.tips[0] = { side: 'garden', on: true, by: 'partner', waitMs: 4000, waitAt: 'here' };
  const { ex, r } = check('GOALS-pt2', gp, true);
  const w = ex.moves.find(m => m.move === 'waitDownAt');
  ok(w && w.waitMs === 4000, 'PT2: a wait for down at the garden side');
  ok(w && !ex.moves.slice(0, ex.moves.indexOf(w)).some(m => m.move === 'harvest' || m.move === 'shoot' || m.move === 'shootAt'), 'PT2: with a preload the robot waits first');
  ok(w && w.tipped.length && w.timedOut.length, 'PT2: both ways go on (tipped: next tip; timed out: we shoot, then next tip)');
  const txt = JSON.stringify(r.blocks);
  ok(/"waitHiveDown"/.test(txt) && /"notSeen":"up"/.test(txt), 'PT2: builds a waitHiveDown and a check that counts not seen as up');
  const gn = JSON.parse(JSON.stringify(gp)); gn.start.preload = false;
  const e2 = GO.expand(gn, POINTS);
  ok(e2.warnings.some(x => /PT2/.test(x.text)) && e2.moves[1].move === 'harvest', 'PT2: no preload: harvest first (warned)');
  const gk = JSON.parse(JSON.stringify(gp)); gk.tips[0].onTimeout = 'park';
  const ek = GO.expand(gk, POINTS), wk = ek.moves.find(m => m.move === 'waitDownAt'), bk = PB.build({ moves: ek.moves, goals: gk }, POINTS);
  ok(wk.onTimeout === 'park' && wk.timedOut.length === 1 && wk.timedOut[0].move === 'park', 'PT2: not down in time, park');
  ok(JSON.stringify(wk.tipped) === JSON.stringify(w.tipped), 'PT2: park leaves the tipped run unchanged, ids included');
  const ck = JSON.stringify(bk.blocks); ok(!bk.errors.length && !/"ifUp":\[\{"type":"shoot"/.test(ck), 'PT2: park: no shot when still up');
}

// TP1: Top flower for the garden side: collect only, then carry the balls to a garden spot
{
  const gp = GO.doEverything('garden'); gp.harvest.sort((x, y) => (x.source !== 'topFlower') - (y.source !== 'topFlower'));
  const e = GO.expand(gp, POINTS), r = PB.build({ moves: e.moves }, POINTS);
  const i = e.moves.findIndex(m => m.move === 'topFlowerCycle'), c = e.moves[i + 1];
  ok(i >= 0 && e.moves[i].shoot === 'no' && c.move === 'tipCheck' && c.at === 'here' && c.far, 'TP1: garden retry pollen from Top flower is collected, then checked from there');
  ok(c.tipped[0].move === 'cross' && c.tipped[1].at === 'tiltCheck', 'TP1: garden still up: carry the balls to Tilt check');
  ok(!r.errors.length, 'TP1: builds without errors' + (r.errors.length ? ': ' + JSON.stringify(r.errors.slice(0, 3)) : ''));
}

// TP2 (2026-12-26): a robot that arrives full shoots at Top flower Shot, then runs in; its second volley is fired at the
// flower, with no drive out (2026-12-24); the tool is raised on the next drive
{
  const blocks = PB.build({ moves: [{ id: 'a', move: 'start', at: 'gardenStart' }, { id: 'b', move: 'topFlowerCycle', firstShot: 'outside', approach: 'direct' },
    { id: 'c', move: 'park', at: 'right' }] }, POINTS).blocks;
  const parts = blocks.filter(b => b.move === 'b').map(b => b.part).join(), next = blocks.find(b => b.move === 'c');
  ok(parts === 'par,shoot1,in,collect,shoot', 'TP2: shoot outside, run in, collect, shoot there (' + parts + ')');
  const g = blocks[0].blocks.find(b => b.type === 'goto'), in_ = blocks.find(b => b.part === 'in');
  ok(g.point === 'Top flower Shot' && blocks.find(b => b.part === 'shoot1').minShootTimeMs === 0 && in_.point === 'Top flower' && in_.untilStopped, 'TP2: the first volley is a plain shoot at Top flower Shot');
  ok(/"part":"flowerUp"/.test(JSON.stringify(next)) && /"ms":200/.test(JSON.stringify(next)), 'TP2: the next drive raises the tool 0.2 s after it starts');
}

// The straight drive into Top flower can be saved as a standard route (2026-12-24), and a saved one is used
{
  const mv = [{ id: 'a', move: 'start', at: 'gardenStart' }, { id: 'h', move: 'harvest', source: 'leftFlower', approach: 'direct' },
    { id: 'b', move: 'topFlowerCycle', firstShot: 'no', approach: 'direct' }];
  const goto = r => r.blocks.find(b => b.move === 'b' && b.part === 'par').blocks.find(b => b.part === 'in');
  // with none saved (removed from a copy, so a route saved in routes.js doesn't change the test): offered
  const all = PB.routes(), none = JSON.parse(JSON.stringify(all)); if (none.routes.topFlower) delete none.routes.topFlower.leftFlower;
  PB.setRoutes(none); const k = PB.build({ moves: mv }, POINTS).routed.get('b|in'); PB.setRoutes(all);
  ok(k && k.to === 'topFlower' && k.from === 'leftFlower' && !k.found, 'route: Left flower to Top flower is offered as a standard route');
  const t = JSON.parse(JSON.stringify(all)); (t.routes.topFlower = t.routes.topFlower || {}).leftFlower = { h: 90, via: [[39, 91.5], [48, 115.8]] };
  PB.setRoutes(t); const r = PB.build({ moves: mv }, POINTS); PB.setRoutes(all);
  ok(goto(r).via[0].x === 39 && r.routed.get('b|in').found, 'route: once saved, it is the path that is driven');
}

// HC1 / RT1: pick up, then check; still up: shoot it once and assume, no second check
{
  const e = GO.expand(GO.doEverything('garden'), POINTS), m = e.moves;
  const i = m.findIndex(x => x.move === 'tipCheck');
  ok(m[i - 1].move === 'harvest' && m[i].at === 'tiltCheck' && !m[i].far, 'HC1: the check comes after the next pickup, at Tilt check');
  ok(m[i].up[0].move === 'shoot' && m[i].up.slice(0, 2).every(x => x.move !== 'tipCheck'), 'RT1: still up: shoot them, no second check');
  const off = GO.doEverything('garden'); off.tips.forEach(t => { t.check = false; });
  ok(!JSON.stringify(GO.expand(off, POINTS).moves).includes('tipCheck'), 'RT1: without check & retry the tips are assumed');
}

// HS1: the harvests a tip is sure to collect are taken in the sequence with the least driving
{
  const goals = GO.doEverything('garden');
  goals.harvest = goals.harvest.slice(0, 3);
  const e = GO.expand(goals, POINTS), c = e.moves.find(x => x.move === 'tipCheck');
  const order = l => l.filter(x => x.move === 'harvest' || x.move === 'topFlowerCycle').map(x => x.source || 'topFlower').join();
  ok(order(c.up).startsWith('leftFlower,topFlower'), 'HS1: after a missed garden shot, Left flower on the way up, then Top flower');
  ok(order(c.tipped).startsWith('topFlower,leftFlower'), 'HS1: after the tip, Top flower, then Left flower');
  const listed = GO.expand(Object.assign({}, goals, { reorder: false }), POINTS).moves.find(x => x.move === 'tipCheck');
  ok(order(listed.up).startsWith('topFlower,leftFlower'), 'HS1: switched off, the listed order is followed');
}

// SW1 / TP2: shoot where you collect; Suggest finds better goals
{
  const goals = GO.doEverything('garden');
  for (const h of goals.harvest) h.shootHere = true;
  const e = GO.expand(goals, POINTS), flat = []; (function w(l) { for (const m of l) { flat.push(m); for (const k of (PB.KINDS[m.move] || {}).lists || []) w(m[k] || []); } })(e.moves);
  ok(!GO.SHOOT_HERE.leftFlower && !GO.SHOOT_HERE.preload, 'SW1: never at Left flower or Alliance P/L (the angle is too steep)');
  ok(!GO.SHOOT_HERE.topFlower, 'TP2: no shooting while collecting at Top flower any more (2026-12-15): the first shot is outside, before the run in');
  ok(!PB.build({ moves: e.moves }, POINTS).errors.length, 'SW1: builds without errors');
  const SG = require('./suggest.js'), r = SG.suggest(GO.doEverything('garden'), POINTS, { budget: 60 });
  ok(r.base.ok && r.tried > 10, 'Suggest: evaluates the plan and its variations');
}

// SH2 / PD1: worked-out shot spots and planned drives
{
  const FK = require('./field.js');
  ok(FK.shotQuality(24, 24).ok && !FK.shotQuality(15.5, 48).ok && !FK.shotQuality(9.5, 70.5).ok,
    'SH2: Tilt check is in range, Left flower and Alliance P/L are not (angle)');
  const pl = FK.planDrive({ x: 58, y: 134 }, { x: 24, y: 24 }, 90);
  ok(pl.via && pl.via.length >= 1, 'PD1: Loading start to Tilt check goes round the hive');
  ok(FK.planDrive({ x: 24, y: 24 }, { x: 31, y: 10 }, 90).straight, 'PD1: an open drive stays straight');
  const goals = Object.assign(GO.doEverything('garden'), { spots: 'computed' });
  const e = GO.expand(goals, POINTS), b = PB.build({ moves: e.moves }, POINTS);
  ok(!b.errors.length && !b.warnings.some(w => /no clear way round/.test(w.text)), 'SH2: builds, every drive has a clear way');
}

console.log(bad ? `${bad} failed` : 'all passed');
process.exit(bad ? 1 : 0);
