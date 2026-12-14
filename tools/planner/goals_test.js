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

console.log(bad ? `${bad} failed` : 'all passed');
process.exit(bad ? 1 : 0);
