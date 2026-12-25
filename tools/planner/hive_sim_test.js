// Test for hive_sim.js (The Hive's simulator).  Run:  node tools/planner/hive_sim_test.js
//   Checks the hive model on small made-up plans (tip after N good volleys, the tip timing each side reads, misses,
//   the see-saw, collisions), then runs every pair of plans in tools/plans once (all volleys good) to make sure
//   none of them throws.  --pairs prints each pair's end times, tips and warnings.
"use strict";
const fs = require('fs'), path = require('path');
const HS = require('./hive_sim.js');
const window = {}; eval(fs.readFileSync(path.join(__dirname, 'points.js'), 'utf8'));   // window.PLAN_POINTS
const POINTS = window.PLAN_POINTS.points;

let fails = 0;
const ok = (cond, what) => { if (!cond) { fails++; console.log('FAIL  ' + what); } else console.log('ok    ' + what); };
const near = (a, b) => a !== undefined && Math.abs(a - b) < 0.011;
const ev = (res, kind, robot) => res.events.filter(e => e.kind === kind && (robot === undefined || e.robot === robot));

const START_G = { x: 24, y: 24, headingDeg: 90 }, START_L = { x: 24, y: 120, headingDeg: -90 };
const plan = (startPose, blocks) => ({ name: 't', startPose, blocks });
const shoot = () => ({ type: 'shoot' });
const wait = ms => ({ type: 'wait', ms });
const EMPTY = { startVolleys: 0 };   // most tests count from an empty hive
const run = (a, b, extra) => HS.run(Object.assign({ robots: [{ name: 'A', plan: a }, { name: 'B', plan: b }], points: POINTS, hive: EMPTY, unlimitedBalls: true }, extra || {}));   // the hive tests shoot without harvesting

// 0. The match starts with one volley already in the garden side.
{
  const res = HS.run({ robots: [{ name: 'A', plan: plan(START_G, [shoot()]) }], points: POINTS });
  ok(res.frames[0].hive.count === 1 && (ev(res, 'volley', 0)[0] || {}).result === 'tip', 'default start: 1/2 already in, the first good garden volley tips');
}
// 0b. The hive tips by balls: shooting a full robot while collecting at Top flower (about 8 balls) is worth 2 volleys,
// so it tips the loading side alone (2026-12-14)
{
  const tf = POINTS.find(p => p.id === 'p8') || { x: 48, y: 129.8 };
  const at = { x: tf.x, y: tf.y, headingDeg: 90 };
  const blocks = [{ type: 'parallel', blocks: [{ type: 'sequence', blocks: [{ type: 'collect', timeoutMs: 1000 }] }, { type: 'shoot', minShootTimeMs: 1500 }] }];
  const res = HS.run({ robots: [{ name: 'A', plan: plan(at, blocks) }], points: POINTS, hive: { startVolleys: 0, gardenUp: true } });
  const hv = HS.makeHive(Object.assign({}, HS.DEFAULTS, { startVolleys: 0 }));
  ok(hv.volley(1, true, true, 2).result === 'tip', 'a volley worth 2 (8 balls) tips a side by itself');
  const hv2 = HS.makeHive(Object.assign({}, HS.DEFAULTS, { startVolleys: 0 }));
  ok(hv2.volley(1, true, true, 0.5).result === 'good' && hv2.volley(2, true, true, 1).result === 'good' && hv2.volley(3, true, true, 0.5).result === 'tip', '2 + 4 + 2 balls tip it (8 in all)');
  const h = ev(res, 'harvest', 0)[0] || {};
  ok(h.got === 4, 'a full robot collecting beside its volley still takes the flower\'s 4 balls');
}
// 1. Two good volleys at the garden end tip the hive; the loading robot's wait ends tipTime - seenInterval after.
{
  const res = run(plan(START_G, [shoot(), shoot()]), plan(START_L, [{ type: 'waitHiveUp', timeoutMs: 10000 }]));
  const v = ev(res, 'volley', 0);
  ok(v.length === 2 && v[0].result === 'good' && v[1].result === 'tip' && near(v[1].t, 5.0), 'two good garden volleys: the first tip starts at 5.0 s (2.0 s spin-up, then 1.5 + 1.5)');
  ok(near((ev(res, 'waitDone', 1)[0] || {}).t, 6.8), 'loading robot sees up at T0 + 2.0 - 0.2 = 6.8 s');
  ok(near((ev(res, 'tipDone')[0] || {}).t, 7.0), 'hive fully tipped at T0 + 2.0 = 7.0 s');
}
// 2. The shooter's side still reads up for seenInterval after T0, then down.
{
  const chk = { type: 'checkHive', ifUp: [], ifTipped: [] };
  const a1 = run(plan(START_G, [shoot(), shoot(), wait(100), chk]), plan(START_L, []));
  const a2 = run(plan(START_G, [shoot(), shoot(), wait(300), chk]), plan(START_L, []));
  ok((ev(a1, 'check', 0)[0] || {}).up === true, 'garden check 0.1 s after the tip starts: still UP');
  ok((ev(a2, 'check', 0)[0] || {}).up === false, 'garden check 0.3 s after the tip starts: TIPPED');
  // the waiting side reads down in the middle of the tip
  const b1 = run(plan(START_G, [shoot(), shoot()]), plan(START_L, [wait(4000), chk]));
  ok((ev(b1, 'check', 1)[0] || {}).up === false, 'loading check at 4.0 s (mid-tip): not up yet');
}
// 3. A miss doesn't count: one good volley, no tip, the wait times out.
{
  const a = plan(START_G, [shoot(), shoot()]);
  const res = HS.run({ robots: [{ name: 'A', plan: a, shots: { 'blocks[0]': 'miss' } }, { name: 'B', plan: plan(START_L, [{ type: 'waitHiveUp', timeoutMs: 6000 }]) }], points: POINTS, hive: EMPTY, unlimitedBalls: true });
  ok(ev(res, 'volley', 0).map(e => e.result).join() === 'miss,good', 'a Miss then a Good: miss, 1/2');
  ok(!ev(res, 'tipDone').length && near((ev(res, 'waitTimeout', 1)[0] || {}).t, 6.0), 'no tip; the loading wait times out at 6.0 s');
}
// 4. checkHive remember sets its flag only when tipped, and ifFlag follows it.
{
  const b = plan(START_L, [{ type: 'checkHive', remember: 'early', ifUp: [], ifTipped: [] },
    { type: 'ifFlag', flag: 'early', ifSet: [shoot()], ifNotSet: [] }]);
  const res = run(plan(START_G, []), b);
  ok((ev(res, 'check', 1)[0] || {}).up === false && ev(res, 'flag', 1).length === 0 && ev(res, 'volley', 1).length === 1, 'loading check before any tip: tipped, remember set, ifFlag takes if set');
}
// 5. Two volleys from different robots add up; volleys while the hive moves are wasted; the second tip see-saws back.
{
  const a = plan(START_G, [shoot(), wait(500), shoot()]);   // ends 1.5 and 3.5
  const b = plan({ x: 30, y: 30, headingDeg: 0 }, [wait(1000), shoot(),   // 2.5: garden 2/2 with A's first -> tip at 2.5
    { type: 'goto', x: 30, y: 110, headingDeg: 0, timeoutMs: 5000 }, { type: 'waitHiveUp', timeoutMs: 0 }, shoot(), shoot()]);
  const res = run(a, b);
  const all = ev(res, 'volley').map(e => e.result);
  ok(all.slice(0, 3).join() === 'good,tip,wasted', 'volleys from both robots count together; one during the tip is wasted');
  ok(ev(res, 'tipDone').length === 2, 'the loading side tips too (second tip)');
  const last = res.frames[res.frames.length - 1].hive;
  ok(last.gardenUp === true && last.count === 0, 'after the second tip the garden side is up again (see-saw)');
}
// 6. Robots driving at each other collide.
{
  const a = plan({ x: 20, y: 60, headingDeg: 0 }, [{ type: 'goto', x: 50, y: 60, headingDeg: 0, timeoutMs: 5000 }]);
  const b = plan({ x: 50, y: 30, headingDeg: 90 }, [{ type: 'goto', x: 50, y: 90, headingDeg: 90, timeoutMs: 5000 }]);
  const res = run(a, b);
  ok(ev(res, 'collision').length >= 1 && res.warnings.some(w => /collide/.test(w.text)), 'crossing paths: collision found');
  const c = run(plan(START_G, []), plan(START_L, []));
  ok(!ev(c, 'collision').length, 'robots far apart: no collision');
}
// 7. Shoot keys from listShoots match the keys the simulator uses.
{
  const p = plan(START_G, [{ type: 'checkHive', ifUp: [shoot()], ifTipped: [{ type: 'parallel', blocks: [shoot(), wait(10)] }] }]);
  const keys = HS.listShoots(p).map(s => s.key);
  ok(keys.join() === 'blocks[0].ifUp[0],blocks[0].ifTipped[0].blocks[0]', 'listShoots keys: ' + keys.join(' '));
  const res = HS.run({ robots: [{ name: 'A', plan: p, shots: { 'blocks[0].ifUp[0]': 'miss' } }], points: POINTS });
  ok((ev(res, 'volley', 0)[0] || {}).result === 'miss', 'a Miss on a shoot inside a branch is used');
}
// 8. Balls: 4 at the start, a shot empties them, a harvest refills once per spot (for both robots together).
{
  const at = id => { const p = POINTS.find(q => q.id === id); return { x: p.x, y: p.y, headingDeg: 180 }; };
  const collect = { type: 'collect', timeoutMs: 1000 };
  const res = HS.run({ robots: [{ name: 'A', plan: plan(at('p6'), [shoot(), shoot(), collect, shoot()]) },
    { name: 'B', plan: plan(at('p8'), [wait(6000), shoot(), { type: 'goto', x: at('p6').x, y: at('p6').y, headingDeg: 180, timeoutMs: 9000 }, collect, shoot()]) }], points: POINTS });
  ok(ev(res, 'volley', 0).map(e => e.result === 'empty').join() === 'false,true,false', 'A: shoots, then has none, then shoots again after the harvest');
  ok((ev(res, 'harvest', 0)[0] || {}).got === 4, 'A gets 4 from the Left flower');
  ok((ev(res, 'harvest', 1)[0] || {}).got === 0 && (ev(res, 'volley', 1)[1] || {}).result === 'empty', 'B gets nothing there afterwards and shoots empty');
  const full = HS.run({ robots: [{ name: 'A', plan: plan(at('p6'), [collect]) }], points: POINTS });
  ok((ev(full, 'harvest', 0)[0] || {}).got === 0 && full.frames[full.frames.length - 1].taken.length === 0, 'a full robot takes nothing and leaves the spot');
}
// 8b. The P/L preloads (2026-12-10): the harvest ends with collect 1000/0 at Preload harvest / Corner harvest, and
// that collect takes the 4 balls, once (arriving there takes nothing by itself).
{
  const pt = id => POINTS.find(q => q.id === id);
  const go = (id, h) => ({ type: 'goto', x: pt(id).x, y: pt(id).y, headingDeg: h, pointId: id, timeoutMs: 5000 });
  const pl = { type: 'collect', timeoutMs: 1000, jiggleMs: 0 };
  const a = plan({ x: pt('p31').x, y: pt('p31').y, headingDeg: 180 }, [shoot(), go('p32', 180), pl, shoot()]);
  const b = plan({ x: pt('p33').x, y: pt('p33').y, headingDeg: 90 }, [shoot(), go('p34', 90), pl, shoot(), go('p33', 90), go('p34', 90), pl]);
  const res = HS.run({ robots: [{ name: 'A', plan: a }, { name: 'B', plan: b }], points: POINTS });
  const hA = ev(res, 'harvest', 0), hB = ev(res, 'harvest', 1);
  ok(hA.length === 1 && hA[0].got === 4 && hA[0].spot === 'Alliance preload', 'A collects at Preload harvest: +4 from the Alliance preload, once');
  ok(hB.length === 2 && hB[0].got === 4 && hB[0].spot === 'Corner preload' && hB[1].got === 0, 'B collects at Corner harvest: +4, then nothing the second time');
  ok(ev(res, 'volley', 0).concat(ev(res, 'volley', 1)).every(e => e.result !== 'empty'), 'both shoot full after the P/L harvest');
  const noCollect = HS.run({ robots: [{ name: 'A', plan: plan({ x: pt('p31').x, y: pt('p31').y, headingDeg: 180 }, [shoot(), go('p32', 180)]) }], points: POINTS });
  ok(ev(noCollect, 'harvest', 0).length === 0, 'driving onto Preload harvest without a collect takes nothing');
  const approachOnly = HS.run({ robots: [{ name: 'A', plan: plan({ x: 40, y: 71, headingDeg: 180 }, [shoot(), go('p31', 180), pl]) }], points: POINTS });
  ok((ev(approachOnly, 'harvest', 0)[0] || {}).got === 0, 'collecting at Preload approach takes nothing (12.9 in out, past the 10 in spot radius)');
}
// 9. Every pair of real plans runs.
{
  const dir = path.join(__dirname, '..', 'plans');
  const plans = fs.readdirSync(dir).filter(f => f.endsWith('.json')).map(f => ({ name: f.slice(0, -5), plan: JSON.parse(fs.readFileSync(path.join(dir, f), 'utf8')) }));
  let runs = 0, errs = 0;
  for (const a of plans) for (const b of plans) {
    if (a === b) continue;
    try {
      const res = HS.run({ robots: [{ name: a.name, plan: a.plan }, { name: b.name, plan: b.plan }], points: POINTS }); runs++;
      if (process.argv.includes('--pairs')) console.log(`      ${a.name} + ${b.name}: ends ${res.robots.map(r => r.endT == null ? 'never' : r.endT.toFixed(1)).join(' / ')} s, tips ${ev(res, 'tipDone').length}${res.warnings.length ? ', ' + res.warnings.map(w => w.text).join('; ') : ''}`);
    } catch (e) { errs++; console.log(`FAIL  ${a.name} + ${b.name}: ${e.stack}`); }
  }
  ok(errs === 0, `${runs} plan pairs from tools/plans run without errors`);
  fails += errs ? 0 : 0;
}
// 10. All paths (runAll): one robot with two checks in a row splits into every way they can go (4 runs), each forced
// to its own branch, named A2.. in the order they split.
{
  const chk = (n, ifUp) => ({ type: 'checkHive', ifUp, ifTipped: [{ type: 'wait', ms: 1000 * n }] });
  const plan = { startPose: { x: 20, y: 20, headingDeg: 0 }, blocks: [{ type: 'wait', ms: 500 }, chk(1, [{ type: 'wait', ms: 500 }, chk(2, [])])] };
  const far = { startPose: { x: -100, y: -100 }, blocks: [] };
  const all = HS.runAll({ robots: [{ name: 'A', plan }, { name: '', plan: far }], points: POINTS });
  const ways = [all.base, ...all.variants.map(v => v.res)].map(r => r.robots[0].decisions.map(d => d.up ? 'U' : 'D').join(''));
  ok(all.variants.length === 2 && new Set(ways).size === 3, `runAll: two nested checks give three ways (${ways.join(' ')})`);
  ok(all.variants.map(v => v.name).join() === 'A2,A3' && all.variants.every(v => v.res.robots[0].decisions.some(d => d.key === v.key && d.up === v.up)), 'runAll: splits are named in order and take the other branch');
  const both = { startPose: { x: 20, y: 20, headingDeg: 0 }, blocks: [chk(1, [chk(1, [])]), chk(1, [])] };
  const all2 = HS.runAll({ robots: [{ name: 'A', plan: both }, { name: '', plan: far }], points: POINTS });
  const w2 = [all2.base, ...all2.variants.map(v => v.res)].map(r => r.robots[0].decisions.map(d => d.up ? 'U' : 'D').join(''));
  ok(new Set(w2).size === w2.length && w2.length === 6, `runAll: every way once (${w2.join(' ')})`);
}
console.log(fails ? `${fails} FAILED` : 'all passed');
process.exit(fails ? 1 : 0);
