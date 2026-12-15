// Test for moves.js: every plan in tools/plans that has moves must rebuild, from those moves, to the blocks it was
// saved with.  Run:  node tools/planner/moves_test.js
//   --recipes  check the original 8 recipes below instead (the plans build.py made; Q-GDN1-Solo-PkL has been
//              edited in Stinger since, so it no longer matches its recipe)
//   --write    also store each recipe's moves (and the move / part tags on its blocks) in its plan file
//   --regen    after a moves.js change that is MEANT to change the blocks (e.g. untilStopped, 2026-12-07): write each
//              plan's blocks rebuilt from its own moves, but only for plans that build without errors and whose blocks
//              still have the generated shape (not changed by hand); the plans' tuned values are kept (they are in the moves)
"use strict";
const fs = require('fs'), path = require('path');
const PB = require('./moves.js');
const TOOLS = path.join(__dirname, '..');
const window = {}; eval(fs.readFileSync(path.join(__dirname, 'points.js'), 'utf8'));   // window.PLAN_POINTS
const POINTS = window.PLAN_POINTS.points;
eval(fs.readFileSync(path.join(__dirname, 'routes.js'), 'utf8')); PB.setRoutes(window.PLAN_ROUTES);   // the standard routes

const V = (...xy) => { const out = []; for (let i = 0; i < xy.length; i += 2) out.push({ x: xy[i], y: xy[i + 1] }); return out; };
const park = (at, h, via, extra) => ({ move: 'park', at, tune: { goto: Object.assign({ headingDeg: h, via }, extra || {}) } });
const afterShot = (up = [], tipped = []) => ({ move: 'tipCheck', at: 'afterShot', up, tipped });

function gdn1Solo(p) {
  return [
    { move: 'start', at: 'garden' },
    { move: 'shootAt', at: 'gardenClose' },
    { move: 'harvest', source: 'gardenCorner' },
    { move: 'tipCheck', at: 'tiltCheck', remember: 'Flower Full', tune: { goto: { via: V(19, 13.5) } },
      up: [{ move: 'shoot' },
           afterShot([{ move: 'retry', source: 'leftFlower' }, { move: 'cross', to: 'loading' }],
                     [{ move: 'harvest', source: 'leftFlower' }, { move: 'cross', to: 'loading' }])],
      tipped: [{ move: 'cross', to: 'loading' }] },
    { move: 'topFlowerCycle' },
    { move: 'ifFlag', flag: 'Flower Full',
      set: [{ move: 'cross', to: 'garden' }, { move: 'harvest', source: 'leftFlower' },
            { move: 'tipCheck', at: 'here',
              up: [{ move: 'shootAt', at: 'tiltCheck', flowerUp: 'yes' }, afterShot(), { move: 'park', at: p }],
              tipped: [{ move: 'cross', to: 'loadingShot' }, { move: 'park', at: p }] }],
      notSet: [{ move: 'park', at: p }] },
  ];
}
const RECIPES = {
  'Q-GDN1-Solo-PkL': gdn1Solo('left'),
  'Q-GDN1-Solo-PkR': gdn1Solo('right'),
  'Q-GDN1-NoRet-PkL': [
    { move: 'start', at: 'garden' },
    { move: 'shootAt', at: 'betterShot' },
    { move: 'harvest', source: 'leftFlower' },
    { move: 'tipCheck', at: 'tiltCheck', up: [{ move: 'shoot' }, afterShot([{ move: 'retry', source: 'gardenCorner' }])], tipped: [] },
    { move: 'cross', to: 'loading' },
    { move: 'topFlowerCycle' },
    { move: 'park', at: 'left' },
  ],
  'P-GDN1-Wait5-NoPk': [
    { move: 'start', at: 'garden' },
    { move: 'tipCheck', at: 'tiltCheck', waitMs: 5000,
      up: [{ move: 'shoot' }, { move: 'harvest', source: 'gardenCorner' }, { move: 'cross', to: 'loading' }],
      tipped: [{ move: 'cross', to: 'loading' }] },
    { move: 'topFlowerCycle' },
    { move: 'cross', to: 'garden' },
    { move: 'harvest', source: 'leftFlower' },
    { move: 'tipCheck', at: 'here', up: [{ move: 'shootAt', at: 'tiltCheck', flowerUp: 'yes' }, afterShot()],
      tipped: [{ move: 'cross', to: 'loadingShot' }] },
  ],
  'Q-LOD2-Both-PkR': [
    { move: 'start', at: 'loading' },
    { move: 'shootAt', at: 'loadingShot1', waitMs: 6000 },
    { move: 'topFlowerCycle' },
    { move: 'cross', to: 'garden' },
    { move: 'harvest', source: 'leftFlower' },
    { move: 'tipCheck', at: 'here',
      up: [{ move: 'shootAt', at: 'tiltCheck', flowerUp: 'yes' }, afterShot([{ move: 'retry', source: 'gardenCorner' }]), { move: 'park', at: 'right' }],
      tipped: [{ move: 'cross', to: 'loadingShot', tune: { goto: { headingDeg: -180 } } }, park('right', -180, V(26.5, 94))] },
  ],
  'Q-LOD2-Half-PkL': [
    { move: 'start', at: 'loading' },
    { move: 'shootAt', at: 'loadingShot1', waitMs: 6000 },
    { move: 'topFlowerCycle' },
    park('left', -180, V(32.5, 124, 31.5, 119.5), { maxSpeed: 50 }),
  ],
  'Q-CORM-Pre-PkL': [
    { move: 'start', at: 'corner' },
    { move: 'tipCheck', at: 'flowerLane',
      up: [{ move: 'shoot' }, park('left', 180, V(30, 121), { maxSpeed: 0 })],
      tipped: [{ move: 'shootAt', at: 'tiltCheck' }, afterShot([{ move: 'retry', source: 'gardenCorner' }]), park('left', -175, V(41.5, 48, 39.5, 126.5), { maxSpeed: 0 })] },
  ],
  'Q-WALM-Pre-PkR': [
    { move: 'start', at: 'allianceWall' },
    { move: 'tipCheck', at: 'parkRight',
      up: [{ move: 'shootAt', at: 'topFlowerShot' }, park('right', 180, V(37.5, 119.5, 38, 96), { maxSpeed: 0 })],
      tipped: [{ move: 'shootAt', at: 'tiltCheck' }, afterShot([{ move: 'retry', source: 'gardenCorner' }]), { move: 'park', at: 'right', tune: { goto: { maxSpeed: 0 } } }] },
  ],
};

const strip = v => JSON.parse(JSON.stringify(v, (k, x) => (k === 'move' || k === 'part') && typeof x === 'string' ? undefined : x));
const canon = v => JSON.stringify(v, (k, x) => x && typeof x === 'object' && !Array.isArray(x) ? Object.fromEntries(Object.entries(x).sort(([a], [b]) => a < b ? -1 : 1)) : x);
function firstDiff(a, b, at = '') {
  if (canon(a) === canon(b)) return null;
  if (typeof a !== 'object' || typeof b !== 'object' || !a || !b) return `${at}: ${JSON.stringify(a)} != ${JSON.stringify(b)}`;
  for (const k of new Set([...Object.keys(a), ...Object.keys(b)])) { const d = firstDiff(a[k], b[k], at + '/' + k); if (d) return d; }
  return at + ': differ';
}

// Default: every plan in tools/plans that has moves is rebuilt from ITS OWN moves (they are edited in Stinger now), so
// this checks that moves.js still makes the blocks each plan was saved with.  --recipes: the original 8 recipes above
// instead (how the moves were first written into the plans, with --write).
const write = process.argv.includes('--write'), useRecipes = write || process.argv.includes('--recipes');
const regen = !useRecipes && process.argv.includes('--regen');
const CASES = useRecipes ? Object.entries(RECIPES)
  : fs.readdirSync(path.join(TOOLS, 'plans')).filter(f => f.endsWith('.json')).sort()
      .map(f => [f.slice(0, -5), JSON.parse(fs.readFileSync(path.join(TOOLS, 'plans', f), 'utf8')).moves])
      .filter(([, moves]) => Array.isArray(moves) && moves.length);
let bad = 0;
for (const [name, moves] of CASES) {
  const file = path.join(TOOLS, 'plans', name + '.json');
  const plan = JSON.parse(fs.readFileSync(file, 'utf8'));
  const mine = { moves: PB.giveIds(JSON.parse(JSON.stringify(moves))), goals: plan.goals };   // goals: a goal plan's rules (SP1, EN1)
  const r = PB.build(mine, POINTS);
  let d = firstDiff(strip(r.blocks), strip(plan.blocks)) || firstDiff(r.startPose, plan.startPose);
  const msgs = r.errors.map(e => 'ERROR ' + e.text).concat(r.warnings.map(w => 'warn ' + w.text));
  if (regen && d && !r.errors.length && !PB.capture(JSON.parse(JSON.stringify(plan)), POINTS).handEdited) {
    fs.writeFileSync(file, JSON.stringify(Object.assign({}, plan, { startPose: r.startPose, blocks: r.blocks }), null, 2) + '\n');
    console.log(`       regenerated ${path.relative(process.cwd(), file)} (was: ${d})`);
    d = null;
  }
  if (d || r.errors.length) bad++;
  console.log(`${d || r.errors.length ? 'FAIL' : 'ok  '} ${name}${d ? '  first difference ' + d : ''}`);
  for (const m of msgs) console.log('       ' + m);
  if (write && !d && !r.errors.length) {
    const out = Object.assign({}, plan, { startPose: r.startPose, blocks: r.blocks, moves: mine.moves });
    fs.writeFileSync(file, JSON.stringify(out, null, 2) + '\n');
    console.log('       wrote moves into ' + path.relative(process.cwd(), file));
  }
}
process.exit(bad ? 1 : 0);
