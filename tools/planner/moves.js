// Playbook moves for Stinger (tools/playbook/PLAYBOOK.md): a plan's `moves` list -> its `blocks`.
//
// The moves are the source; the blocks are generated from them.  Each generated block records the move it came from
// (`move`: the move's id, e.g. "m3") and its part in that move (`part`, e.g. "goto", "collect"); the robot ignores both.
// A number changed on a generated block (a via point, a heading, a timeout ...) is kept in its move's `tune`
// ({part: {field: value}}; null = the field is removed) and re-applied on every rebuild.
//
// The engine knows where the robot is after each move (and whether the flower is down, which pollen it has already
// collected and which flags are set), separately for every way the branches can go (a "world"), so a move picks its
// route from where the robot is, and refuses what can't work ("harvest Left flower: already collected on this run").
//
// Runs in the planner (window.PLAYBOOK) and in Node (module.exports; tools/planner/moves_test.js).
(function (root) {
"use strict";

const FK = (typeof module !== 'undefined' && module.exports) ? require('./field.js') : root.FIELDKIT;   // the drive-time estimate
const CHECK_WAIT_MS = 750;                       // a tip check right after a shot: the last ball is still in flight
const SAME_PLACE_IN = 3;                         // two worlds at places closer than this are "the same place"
const LEFT_SQUARE = [23, 48];                    // via of the last Left flower leg: 8.3 in straight out, so it ends square

// Places the robot can be, by their named point (ids are permanent; the names are only for messages).
const LOC = {
  gardenStart: 'p1', gardenClose: 'p17', gardenCorner: 'p4', tiltCheck: 'p3', leftFlower: 'p6', betterShot: 'p25',
  gardenLane: 'p18', flowerLane: 'p7', topFlowerShot: 'p19', topFlower: 'p8', loadingShot1: 'p11',
  loadingStart: 'p10', corner: 'p23', allianceWall: 'p22', parkLeft: 'p9', parkRight: 'p13', parkMid: 'p21',
  leftStage: 'p26', gardenShot: 'p27', gardenShot2: 'p28', gardenShot3: 'p35', gardenStart2: 'p29', preloadApproach: 'p31', preload: 'p32',
  cornerPLApproach: 'p33', cornerPL: 'p34', loadingPLApproach: 'p37', loadingPL: 'p36',
};
const LOC_LABEL = {
  gardenStart: 'Garden start', gardenClose: 'Garden close', gardenCorner: 'Garden corner', tiltCheck: 'Tilt check',
  leftFlower: 'Left flower', betterShot: 'better shot', gardenLane: 'Garden lane', flowerLane: 'Flower lane',
  topFlowerShot: 'Top flower Shot', topFlower: 'Top flower', loadingShot1: 'Loading shot 1', loadingStart: 'Loading start',
  corner: 'Corner', allianceWall: 'Alliance Wall', leftStage: 'Left flower approach', gardenShot: 'Garden shot', gardenShot2: 'Garden shot 2', gardenShot3: 'Garden shot 3', parkLeft: 'Park left', parkRight: 'Park right', parkMid: 'Park Mid',
  gardenStart2: 'Garden start 2', preloadApproach: 'Preload approach', preload: 'Preload harvest',
  cornerPLApproach: 'Corner approach', cornerPL: 'Corner harvest', loadingPLApproach: 'Loading approach', loadingPL: 'PLL',
};
// Any named point can be a place too (2026-12-10, the generic "go to" move): a point with a LOC name above is known by
// that name (so the moves that care about a place, e.g. the top flower cycle at Top flower Shot, still see it), any
// other point by its id ('p29').  PT_NAMES (id -> name) is refreshed from the points file by build() and nextMoves().
let PT_NAMES = {};
const LOC_OF_ID = {}; for (const [k, id] of Object.entries(LOC)) LOC_OF_ID[id] = k;
const locOfPoint = id => LOC_OF_ID[id] || id;
// A place can also be a bare position, 'xy:X,Y' (2026-12-14: the goal planner's worked-out shot spots, SH2): no named
// point, so its gotos are not linked (the robot has nothing to look up).
const xyOf = loc => { const m = typeof loc === 'string' && /^xy:(-?[\d.]+),(-?[\d.]+)$/.exec(loc); return m ? { x: +m[1], y: +m[2] } : null; };
const xyLoc = (x, y) => `xy:${Math.round(x * 2) / 2},${Math.round(y * 2) / 2}`;
const label = loc => { const p = xyOf(loc); return p ? `(${p.x}, ${p.y})` : LOC_LABEL[loc] || PT_NAMES[LOC[loc] || loc] || loc; };
const notePoints = points => { if (points && points.length) { PT_NAMES = {}; for (const p of points) PT_NAMES[p.id] = p.name; } };
// garden2 (2026-12-10): Garden start 2 (p29, x 54), same heading as Garden start 1
const START = { garden: ['gardenStart', -90], garden2: ['gardenStart2', -90], loading: ['loadingStart', 90], corner: ['corner', 180], allianceWall: ['allianceWall', 180] };

// Standard routes, from tools/planner/routes.js (window.PLAN_ROUTES; the planner's "Save as standard route" writes it):
// routes[to][from] = {h: heading, via: [[x, y]...], mx: speed cap (0 = none)} for shoot at / tip check gotos,
// park[at][from] the same for park (no speed cap unless mx is set).  A route that isn't there is driven straight (and
// warned about): tune it on the Blocks tab, then save it as a standard route.
let ROUTES = {}, PARK = {};
function setRoutes(r) { ROUTES = (r && r.routes) || {}; PARK = (r && r.park) || {}; }
const hasRoute = (table, to, from) => !!(table[to] && table[to][from]);
if (root && root.PLAN_ROUTES) setRoutes(root.PLAN_ROUTES);
function routesFileText(r) {   // routes.js as the planner writes it: one line per route, sorted, so diffs stay small
  const NL = '\n';
  const tab = t => '{' + NL + Object.keys(t || {}).sort().map(to => '    ' + JSON.stringify(to) + ': {' + NL
    + Object.keys(t[to]).sort().map(from => {
      const x = t[to][from], o = { h: x.h }; if (x.via && x.via.length) o.via = x.via; if (typeof x.mx === 'number') o.mx = x.mx;
      return '      ' + JSON.stringify(from) + ': ' + JSON.stringify(o);
    }).join(',' + NL) + NL + '    }').join(',' + NL) + NL + '  }';
  return '// Standard routes for the playbook moves (tools/planner/moves.js): routes[to][from] and park[at][from] =' + NL
    + '// {h: heading deg, via: [[x, y]...], mx: speed cap in/s}.  Written by Stinger (Save as standard route); commit it.' + NL
    + 'window.PLAN_ROUTES = {' + NL + '  "routes": ' + tab(r.routes) + ',' + NL + '  "park": ' + tab(r.park) + NL + '};' + NL;
}
// The shooting spots of "shoot at", in the order of the "shoot at" list.  All are offered from everywhere: a spot with no
// standard route from where the robot is gets driven straight, with a warning (route()).
const SHOOT_SPOTS = ['tiltCheck', 'gardenClose', 'gardenShot', 'gardenShot2', 'gardenShot3', 'flowerLane', 'topFlowerShot', 'loadingShot1'];
const PARK_AT = { left: 'parkLeft', right: 'parkRight', mid: 'parkMid', wall: 'allianceWall' };
// The P/L harvests (alliance partner's pollen at the wall): source -> [its approach point, heading of the run in]
// SP1: the points a goal plan's gotos slow down for (Preload harvest p32, Corner harvest p34, PLL p36), and the speed (in/s)
const SLOW_POINT_IDS = ['p32', 'p34', 'p36'], SLOW_IPS = 30, SLOW_IPS_BY_POINT = { p34: 25 };   // p34 Corner harvest 25 (2026-12-27), p32 Preload harvest 30, p36 PLL 30 (as Preload harvest, 2026-12-28)
const PL_HARVEST = { preload: ['preloadApproach', 180], cornerPL: ['cornerPLApproach', 90], loadingPL: ['loadingPLApproach', 180] };
// flowerUp = upOnTheWay: default wait after the goto starts (also cross to the loading shot).  200 since 2026-12-15,
// Mr Phil (rule FL3, tools/planner/RULES.md: raise the flower 0.2 s after leaving; was 650 from 2026-12-14, 500 before).
const FLOWER_UP_DELAY_MS = 200;
// Flower down before a flower (2026-12-15, Mr Phil; the BUMP position was removed): a move that drives to a flower
// has the flower DOWN at least FLOWER_DOWN_LEAD_MS before the path ends, or for the whole path when it is shorter.
// The servo takes FLOWER_MOVE_MS (IntakeSubsystem.FLOWER_MOVE_MS) to get there, so the command goes out that much
// earlier: delay = max(0, drive - lead - move), rounded down to 100 ms.
const FLOWER_DOWN_LEAD_MS = 1000, FLOWER_MOVE_MS = 200;
// New Flower Tool (2026-12-24, Mr Phil; tested on the robot): 20 mm shorter, and its leading edge is pushed in by
// the flower, which flips up a "pollen popper" that knocks loose the pollen at the back, so a collect at a flower
// (Left flower, Top flower) has no jiggle (rule F3; it was 1000 ms).  The prune (250 ms back, then stop, since 2026-12-26)
// may come down once the new tool has been run.
const FLOWER_JIGGLE_MS = 0, FLOWER_PRUNE_MS = 250;
// a Top flower cycle whose first volley is shot outside, at Top flower Shot ('atFlower' = the same move saved before 2026-12-26)
const shootsOutside = m => m.firstShot === 'outside' || m.firstShot === 'atFlower';
const lowerDelayMs = driveMs => Math.max(0, Math.floor((driveMs - FLOWER_DOWN_LEAD_MS - FLOWER_MOVE_MS) / 100) * 100);

// ---------------------------------------------------------------- the move catalogue (for the planner's Playbook tab)
// params: [name, options or 'text' / 'ms', default]; lists: the branches a move has.
const KINDS = {
  start:          { label: 'start', params: [['at', ['garden', 'garden2', 'loading', 'corner', 'allianceWall'], 'garden']] },
  shoot:          { label: 'shoot', params: [['minMs', 'ms', 0]] },
  // shoot at: drive there, shoot; never waits.  flowerUp lifts the flower before the shot.  (Replaced the 'preload' move
  // 2026-12-07.  Until 2026-12-09 Loading shot 1 was special: flower down + wait for up; that is now "wait for up, shoot
  // at Loading shot 1" with flowerDown = atSpot, and upgrade() turns old plans into it.)
  // At Top flower Shot, flowerDown = onTheWay lowers the flower while it drives there (after flowerDelayMs), so a top
  // flower cycle can follow.
  // flowerUp = upOnTheWay (2026-12-08; shoot at, wait for up, hive check, park): raise the flower while the move's first
  // goto drives away, flowerUpDelayMs (FLOWER_UP_DELAY_MS, 200) after it starts, so it clears the flower it was down on before it lifts; a
  // move that doesn't drive raises it first.  flowerUp = auto (the default) does this when the flower is still down
  // from a flower harvest (harvest / retry Left flower) on any way the branches can have gone, otherwise nothing.
  shootAt:        { label: 'shoot at', params: [['at', SHOOT_SPOTS, 'tiltCheck'], ['flowerUp', ['auto', 'no', 'yes', 'upOnTheWay'], 'auto'], ['flowerUpDelayMs', 'ms', FLOWER_UP_DELAY_MS],
                                                ['flowerDown', ['no', 'onTheWay'], 'no'], ['flowerDelayMs', 'ms', 0]] },
  // wait for up, shoot at: drive there (if not there already), wait for the hive to be up, shoot.  waitMs 0 (the
  // default) = no timeout.  flowerDown = atSpot puts the flower down once there, before the wait (e.g. at Loading shot 1,
  // ready for a top flower cycle); then there is no flower up on the way.
  waitUpAt:       { label: 'wait for up, shoot at', params: [['at', SHOOT_SPOTS, 'tiltCheck'], ['waitMs', 'ms', 0], ['flowerDown', ['no', 'atSpot'], 'no'],
                                                         ['flowerUp', ['auto', 'no', 'upOnTheWay'], 'auto'], ['flowerUpDelayMs', 'ms', FLOWER_UP_DELAY_MS]],
                    lists: ['shot', 'timedOut'] },   // 2026-12-09: with a timeout, what to do after the shot / when the wait timed out (no shot)
  // wait for the partner's tip here, else shoot at (2026-12-15, rule PT2): the partner tips the side at OUR end, so the
  // robot waits at `at` for that side to be SEEN tipped down (waitHiveDown); a check then decides (a hive the camera
  // can't see counts as up): tipped = the partner did it, no shot (the robot keeps its pollen); still up = the wait
  // timed out: shoot it ourselves.  waitMs 0 = no timeout (warned, W1).
  // at = here: wait where the robot is (no drive; 2026-12-16, Mr Phil: a G1 start waits at G1).  onTimeout = park or
  // branch: still up after the wait, no shot here (the timed-out branch, a park or our own shot elsewhere, runs with the
  // pollen)
  waitDownAt:     { label: 'wait for the partner’s tip here, else shoot at', params: [['at', SHOOT_SPOTS.concat('here'), 'tiltCheck'], ['waitMs', 'ms', 5000], ['onTimeout', ['shoot', 'park', 'branch'], 'shoot'],
                                                         ['flowerUp', ['auto', 'no', 'upOnTheWay'], 'auto'], ['flowerUpDelayMs', 'ms', FLOWER_UP_DELAY_MS]],
                    lists: ['tipped', 'timedOut'] },
  // go to (2026-12-10): drive from wherever the robot is to any named point (to = its permanent id, so renaming a point
  // is safe), on the standard route from here to there if there is one, else straight (warned; tune it and save it as
  // a standard route).  Every point in the points file is a target, and a source once the robot is there.
  goto:           { label: 'go to', params: [['to', 'point', '']] },
  // flower: only move the Flower Intake arm
  flower:         { label: 'flower', params: [['position', ['up', 'down'], 'down']] },
  // source = preload (2026-12-10, "Harvest Alliance P/L"): the pollen left by the alliance partner at the wall, Preload
  // approach then in to Preload harvest (9.5, 70.5, on the ball line) at h180, max 20, until stopped, then collect 1000/0; no flower move.
  // source = cornerPL (2026-12-10, "Harvest Corner P/L"): the same at the loading-end corner, Corner approach
  // then in to Corner harvest (25.5, 134.5, on the ball line) at h90, max 20, until stopped.
  // source = loadingPL (2026-12-28, Mr Phil, "Harvest Loading P/L"): the same in the loading-zone corner, Loading
  // approach (p37) then in to PLL (p36) at h180, until stopped; a goal plan caps the run in at 30 in/s, as Preload harvest.
  harvest:        { label: 'harvest', params: [['source', ['gardenCorner', 'leftFlower', 'preload', 'cornerPL', 'loadingPL'], 'gardenCorner'], ['approach', ['stop', 'direct'], 'stop']] },
  tipCheck:       { label: 'hive check', params: [['at', ['here', 'tiltCheck', 'leftStage', 'flowerLane', 'parkRight'], 'here'], ['waitMs', 'ms', 0], ['remember', 'text', ''], ['flowerUp', ['auto', 'no', 'upOnTheWay'], 'auto'], ['flowerUpDelayMs', 'ms', FLOWER_UP_DELAY_MS]], lists: ['up', 'tipped'] },
  retry:          { label: 'retry', params: [['source', ['gardenCorner', 'leftFlower'], 'gardenCorner']] },
  // cross to the garden end: ends at Garden lane, or (end = leftStage, 2026-12-09) at the Left flower approach facing
  // the flower, ready to harvest it
  cross:          { label: 'cross', params: [['to', ['loading', 'garden', 'loadingShot'], 'loading'], ['end', ['gardenLane', 'leftStage'], 'gardenLane']] },
  // firstShot = no (2026-12-14, for the goal planner): never the first shot, even when the move before didn't end with a
  // shot (the goal planner only starts a cycle with the robot already empty)
  // shoot = no (2026-12-14): collect, back out, flower up, and keep the balls (to shoot somewhere else); timed as the
  // Left flower harvest (collect 1000, then a FLOWER_PRUNE_MS prune)
  topFlowerCycle: { label: 'top flower cycle', params: [['firstShot', ['auto', 'no', 'outside'], 'auto'], ['shoot', ['yes', 'no', 'atFlower'], 'yes'], ['approach', ['stop', 'direct'], 'stop']] },
  park:           { label: 'park', params: [['at', ['left', 'right'], 'left'], ['flowerUp', ['auto', 'no', 'upOnTheWay'], 'auto'], ['flowerUpDelayMs', 'ms', FLOWER_UP_DELAY_MS]] },
  ifFlag:         { label: 'if flag', params: [['flag', 'text', '']], lists: ['set', 'notSet'] },
  wait:           { label: 'wait', params: [['ms', 'ms', 1000]] },
};
const LIST_LABEL = { up: 'if up', tipped: 'if down', set: 'if set', notSet: 'if not set', shot: 'if shot', timedOut: 'if timed out' };
const OPT_LABEL = Object.assign({}, LOC_LABEL, {
  garden: 'garden', garden2: 'Garden start 2', preload: 'Alliance P/L', cornerPL: 'Corner P/L', loadingPL: 'Loading P/L', loading: 'loading', corner: 'corner', allianceWall: 'alliance wall', here: 'here',
  afterShot: 'after the shot', loadingShot: 'loading shot (Flower lane)', left: 'Park left', right: 'Park right',
  mid: 'Park Mid', wall: 'Alliance Wall', yes: 'flower up', no: '', onTheWay: 'down on the way', atSpot: 'down at the spot', upOnTheWay: 'up on the way', auto: 'auto (up on the way after a flower harvest)',
});

function upgrade(moves) {   // older plans: a 'preload' move is a 'shoot at' (same blocks, same parts)
  (function w(ms) { for (const m of ms || []) {
    if (m.move === 'preload') { m.move = 'shootAt'; if (!m.at) m.at = 'gardenClose'; if (m.at !== 'loadingShot1') delete m.waitMs; else if (m.waitMs === undefined) m.waitMs = 6000; }
    // before 2026-12-09 "shoot at Loading shot 1" put the flower down and waited for up (it always had waitMs): now that
    // is "wait for up, shoot at Loading shot 1, flower down at the spot" (same blocks, same parts)
    if (m.move === 'shootAt' && m.at === 'loadingShot1' && m.waitMs !== undefined) {
      m.move = 'waitUpAt'; m.flowerDown = 'atSpot'; delete m.flowerUp; delete m.flowerUpDelayMs; }
    else if (m.move === 'shootAt') delete m.waitMs;
    for (const l of (KINDS[m.move] || {}).lists || []) w(m[l]);
  } })(moves);
  return moves;
}

function describe(m) {   // one line, e.g. "harvest Left flower", "tip check at Tilt check (remember Flower Full)"
  const k = KINDS[m.move]; if (!k) return m.move + ' (unknown move)';
  const d = describe1(m);
  if (m.flowerUp !== 'upOnTheWay' || (m.move === 'shootAt' && m.at === 'topFlowerShot' && m.flowerDown === 'onTheWay')
      || (m.move === 'waitUpAt' && m.flowerDown === 'atSpot')) return d;
  const ms = m.flowerUpDelayMs ?? FLOWER_UP_DELAY_MS;
  return d + ', flower up on the way' + (ms > 0 ? ` (after ${ms / 1000} s)` : '');
}
function describe1(m) {
  const k = KINDS[m.move];
  const o = v => OPT_LABEL[v] !== undefined ? OPT_LABEL[v] : xyOf(v) ? label(v) : v;
  switch (m.move) {
    case 'start': return m.at === 'garden2' ? 'start at ' + o('garden2') : 'start at the ' + o(m.at || 'garden') + (m.at === 'corner' || m.at === 'allianceWall' ? '' : ' end');
    case 'shoot': return 'shoot' + (m.minMs ? ` (min ${m.minMs} ms)` : '');
    case 'shootAt': return 'shoot at ' + o(m.at || 'tiltCheck') + (m.at === 'topFlowerShot' && m.flowerDown === 'onTheWay' ? ', flower down on the way' + (m.flowerDelayMs > 0 ? ` (after ${m.flowerDelayMs / 1000} s)` : '')
      : m.flowerUp === 'yes' ? ', flower up' : '');
    case 'waitDownAt': return `wait for the partner’s tip ${m.at === 'here' ? 'here' : 'at ' + o(m.at || 'tiltCheck')}` + (m.waitMs > 0 ? (m.onTimeout === 'park' ? `, give up after ${m.waitMs / 1000} s` : m.onTimeout === 'branch' ? ` (up to ${m.waitMs / 1000} s)` : `, else shoot there after ${m.waitMs / 1000} s`) : ' (no timeout)');
    case 'waitUpAt': return `wait for up, shoot at ${o(m.at || 'tiltCheck')}` + (m.flowerDown === 'atSpot' ? ', flower down' : '')
      + (m.waitMs > 0 ? ` (skip after ${m.waitMs / 1000} s)` : '');
    case 'flower': return 'flower ' + (m.position || 'down');
    case 'harvest': return 'harvest ' + o(m.source || 'gardenCorner') + (m.approach === 'direct' && m.source === 'leftFlower' ? ', straight to the flower' : '');
    case 'tipCheck': {
      const at = m.at || 'here';
      return 'hive check ' + (at === 'here' ? 'here' : at === 'afterShot' ? 'after the shot' : 'at ' + o(at))
        + (m.far ? ' (reads the other side)' : '') + (m.waitMs ? `, after ${m.waitMs / 1000} s` : '') + (m.remember ? ` (remember down as “${m.remember}”)` : '');
    }
    case 'retry': return 'retry with ' + o(m.source || 'gardenCorner') + ' pollen';
    case 'cross': return { loading: 'cross to the loading end', garden: 'cross to the garden end', loadingShot: 'to Flower lane, shoot' }[m.to || 'loading']
      + (m.to === 'garden' && m.end === 'leftStage' ? ', at ' + o('leftStage') : '');
    case 'topFlowerCycle': return 'top flower cycle' + (m.approach === 'direct' ? (shootsOutside(m) ? ', shoot at Top flower Shot first' : ', straight to the flower') : '') + (m.shoot === 'no' ? ' (collect only, no shot)' : m.firstShot === 'no' ? ' (no first shot)' : '');
    case 'park': return 'park at ' + o(m.at || 'left');
    case 'ifFlag': return `if flag “${m.flag || ''}”`;
    case 'goto': return 'go to ' + (m.to ? label(locOfPoint(m.to)) : '(pick a point)');
    case 'wait': return `wait ${m.ms ?? 1000} ms`;
  }
  return k.label;
}

// The branches Stinger shows for move m: all of its kind's lists, except that "wait for up, shoot at" shows its "if shot"
// / "if timed out" only with a timeout (or while one still holds moves).
function shownLists(m) {
  const ls = (KINDS[m.move] || {}).lists || [];
  if (m.move === 'waitUpAt' && !(m.waitMs > 0)) return ls.filter(k => (m[k] || []).length);
  return ls;
}
// ---------------------------------------------------------------- geometry (as the planner and check.py)
function bezier(p0, b) {
  const P = [p0, ...(b.via || []).slice(0, 2), { x: b.x, y: b.y }], pts = [];
  for (let i = 0; i <= 30; i++) {
    const t = i / 30, u = 1 - t;
    const c = P.length === 2 ? [u, t] : P.length === 3 ? [u * u, 2 * u * t, t * t] : [u ** 3, 3 * u * u * t, 3 * u * t * t, t ** 3];
    pts.push({ x: c.reduce((s, k, j) => s + k * P[j].x, 0), y: c.reduce((s, k, j) => s + k * P[j].y, 0) });
  }
  return pts;
}
const plen = pts => pts.reduce((s, p, i) => i ? s + Math.hypot(p.x - pts[i - 1].x, p.y - pts[i - 1].y) : 0, 0);
// A goto's timeout is only a backstop: the planner's drive-time estimate (field.js) + TIMEOUT_MARGIN_S.  The margin
// covers the logged moves that ran over the estimate (by up to 1.0 s, long moves that also turn; 2026-12-08).
const TIMEOUT_MARGIN_S = 1.5;
const timeoutFor = s => Math.ceil(s * 10) * 100;   // seconds -> ms, up to the next 100
const noLimit = b => ({ maxSpeed: b.maxSpeed });    // the estimate without the block's own timeout

// ---------------------------------------------------------------- build
const clone = v => JSON.parse(JSON.stringify(v));
const LISTS_OF_BLOCK = { parallel: ['blocks'], sequence: ['blocks'], path: ['blocks'], checkHive: ['ifUp', 'ifTipped'], ifFlag: ['ifSet', 'ifNotSet'] };

function build(plan, points) {
  const byId = {}; for (const p of points || []) byId[p.id] = p;
  const errors = [], warnings = [];
  notePoints(points);
  const solid = new WeakSet(), fixed = new WeakSet(), routed = new Map();   // routed: 'moveId|part' of a goto -> {table, to, from, found}
  const GOAL_PLAN = !!plan.goals;   // a plan made from goals: the goal rules SP1 (no speed caps) and EN1 (until stopped) apply
  const after = new Map(), listEnd = new Map(), before = new Map();   // move -> worlds after it; list -> worlds at its end; move -> worlds before it
  const moves = upgrade(plan.moves || []);
  const err = (m, text) => errors.push({ id: m && m.id, text: (m ? describe(m) + ': ' : '') + text });
  const warn = (m, text) => warnings.push({ id: m && m.id, text: (m ? describe(m) + ': ' : '') + text });
  const pt = loc => { const p = xyOf(loc); return p ? { x: p.x, y: p.y, name: label(loc) } : byId[LOC[loc] || loc]; };
  const where = loc => { const p = pt(loc); return p ? { x: p.x, y: p.y } : null; };
  const pathLen = (from, g) => { const P = FK.pathPts(from, g); let L = 0; for (let i = 1; i < P.length; i++) L += Math.hypot(P[i].x - P[i - 1].x, P[i].y - P[i - 1].y); return L; };
  const endOf = w => w.pos && w.pos.y > 72 ? 'loading' : 'garden';

  // ---- start pose
  const first = moves[0];
  let startPose = plan.startPose ? clone(plan.startPose) : { x: 30, y: 10, headingDeg: 270 };
  let worlds = [];
  if (!first || first.move !== 'start') err(null, 'the first move must be start');
  else {
    const [loc, h] = START[first.at || 'garden'] || START.garden, p = pt(loc);
    if (!p) err(first, `named point ${LOC[loc]} (${LOC_LABEL[loc]}) is missing`);
    else startPose = { point: p.name, pointId: p.id, x: p.x, y: p.y, headingDeg: h };
    if (first.tune && first.tune.start) for (const [k, v] of Object.entries(first.tune.start)) { if (v === null) delete startPose[k]; else startPose[k] = clone(v); }
    worlds = [{ at: loc, pos: { x: startPose.x, y: startPose.y }, flower: 'up', used: [], flags: {}, noPL: loc === 'loadingStart' || loc === 'corner' }];   // noPL: rule H3

    after.set(first, worlds.map(w => ({ ...w, pos: { ...w.pos }, used: [], flags: {} })));   // so Add after the start move works
  }

  // ---- blocks
  function G(m, part, loc, spec, isSolid) {   // a goto to a named place (loc) or a plain {x, y}
    const b = { type: 'goto', label: '' };
    if (typeof loc === 'string') {
      const p = pt(loc);
      if (!p) { err(m, `named point ${LOC[loc]} (${LOC_LABEL[loc]}) is missing`); b.x = 0; b.y = 0; }
      else if (!p.id) Object.assign(b, { x: p.x, y: p.y });   // a bare position ('xy:X,Y')
      else Object.assign(b, { point: p.name, pointId: p.id, x: p.x, y: p.y });
    } else Object.assign(b, { x: loc.x, y: loc.y });
    // goal plans: rule SP1 (revised 2026-12-15, Mr Phil): every goto at the default 65 in/s, the harvest caps of the
    // playbook moves (and of routes.js) are not used, EXCEPT a goto to Corner harvest or Preload harvest, 30 in/s; a
    // maxSpeed tuned in Stinger still applies
    Object.assign(b, { headingDeg: spec.h, maxSpeed: GOAL_PLAN ? (SLOW_POINT_IDS.includes(b.pointId) ? (SLOW_IPS_BY_POINT[b.pointId] || SLOW_IPS) : 0) : spec.mx || 0, via: (spec.via || []).map(([x, y]) => ({ x, y })), timeoutMs: 0 });
    if (isSolid) { solid.add(b); b.untilStopped = true; }   // into a wall / flower: also ends once stopped there (GoToCommand)
    if (spec.key && spec.key.from) routed.set(m.id + '|' + part, spec.key);
    return tag(b, m, part);
  }
  function tag(b, m, part) { b.move = m.id; b.part = part; return b; }
  const shootB = (m, part, min) => tag({ type: 'shoot', minShootTimeMs: min || 0, transferOnly: false }, m, part);
  const flowerB = (m, part, pos) => tag({ type: 'flower', position: pos }, m, part);
  const collectB = (m, part, t, j) => tag({ type: 'collect', timeoutMs: t, jiggleMs: j }, m, part);
  // rule PU1 (2026-12-24, Mr Phil): at Garden corner, Left flower and Top flower the robot pushes forward in pulses while it collects (PushCommand)
  const pushCollectB = (m, part, t) => tag({ type: 'collect', timeoutMs: t, jiggleMs: 0, push: true }, m, part);
  const waitB = (m, part, ms) => tag({ type: 'wait', ms }, m, part);
  const par = (m, part, ...bs) => tag({ type: 'parallel', blocks: bs }, m, part);
  const seq = (m, part, ...bs) => tag({ type: 'sequence', blocks: bs }, m, part);
  const pathB = (m, part, ...bs) => tag({ type: 'path', blocks: bs }, m, part);
  // flowerUp = upOnTheWay: the move's first goto (null if it doesn't drive) runs beside "wait, flower up"; returns the
  // block(s) to use in its place.  Parts: upPar, upSeq, upWait, flowerUp.
  function upOnTheWay(m, ws, g) {
    const auto = (m.flowerUp ?? 'auto') === 'auto' && ws.some(w => w.flower === 'down' && w.harvested);
    if (m.flowerUp !== 'upOnTheWay' && !auto) return g ? [g] : [];
    const d = m.flowerUpDelayMs ?? (FLOWER_UP_DELAY_MS), up = flowerB(m, 'flowerUp', 'up');
    for (const w of ws) w.flower = 'up';
    if (!g) return [up];
    return [par(m, 'upPar', g, d > 0 ? seq(m, 'upSeq', waitB(m, 'upWait', d), up) : up)];
  }

  // The robot is still at Top flower with the tool down (a cycle that shot there and didn't drive out) and move m has
  // no flowerUp option: its first drive runs beside "wait, flower up" (FL3, 8 in clear); if the move lowered the tool
  // just before that drive (a flower harvest), it is lowered again on the way instead, about 0.8 s before the drive ends
  // (F1).  start: where the drive starts.  Returns false when the move doesn't drive (the next one raises it then).
  // Parts: raisePar, raiseSeq, raiseWait, raiseUp, lowerWait, lowerDown.
  // drive time (ms) of a goto or path block from a start place
  function driveMsOf(start, b) {
    const legs = b.type === 'path' ? b.blocks : [b];
    let p = start || { x: legs[0].x, y: legs[0].y };
    const lens = legs.map(l => { const P = FK.pathPts(p, l); p = { x: l.x, y: l.y }; let s = 0; for (let k = 1; k < P.length; k++) s += Math.hypot(P[k].x - P[k - 1].x, P[k].y - P[k - 1].y); return s; });
    return 1000 * FK.pathTimes(legs, lens).reduce((a, c) => a + c, 0);
  }
  // A flower harvest's drive with the flower lowered ON THE WAY, not at the start (2026-12-15, Mr Phil: it was down the
  // whole way): a parallel of "wait, flower down" (first, so check.py sees the tool down before the approach) and the
  // drive; down FLOWER_DOWN_LEAD_MS before the path ends (all of it when shorter).  Parts: dnPar, dnSeq, dnWait, flower.
  function downOnTheWay(m, pre, start, drive) {
    const d = lowerDelayMs(driveMsOf(start, drive)), dn = flowerB(m, pre + 'flower', 'down');
    return par(m, pre + 'dnPar', d > 0 ? seq(m, pre + 'dnSeq', waitB(m, pre + 'dnWait', d), dn) : dn, drive);
  }
  function raiseOnTheWay(m, bs, start, upDelay) {
    const i = bs.findIndex(b => b.type === 'goto' || b.type === 'path' || /dnPar$/.test(b.part || ''));
    if (i < 0) return false;
    const dnp = /dnPar$/.test(bs[i].part || '') ? bs[i] : null;   // a harvest's drive that lowers the flower on the way
    if (dnp) bs[i] = dnp.blocks[1];
    const lower = !!dnp;
    const ud = upDelay ?? FLOWER_UP_DELAY_MS, steps = [...(ud > 0 ? [waitB(m, 'raiseWait', ud)] : []), flowerB(m, 'raiseUp', 'up')];
    if (lower) {
      const d = lowerDelayMs(driveMsOf(start, bs[i]) - ud);
      steps.push(waitB(m, 'lowerWait', d), flowerB(m, 'lowerDown', 'down'));
    }
    const j = i;
    // (the sequence first in the parallel only so check.py, which walks a parallel's children in order, sees the tool
    // down before the flower approach; both run together)
    bs[j] = par(m, 'raisePar', seq(m, 'raiseSeq', ...steps), bs[j]);
    return true;
  }

  // ---- worlds: every way the run can have gone so far
  // harvested: the flower is down from a flower harvest (for flowerUp = auto)
  const cloneW = w => ({ at: w.at, pos: w.pos && { ...w.pos }, flower: w.flower, harvested: !!w.harvested, raise: !!w.raise, raiseNow: !!w.raiseNow, used: w.used.slice(), flags: { ...w.flags }, shot: !!w.shot, noPL: !!w.noPL });   // shot: the last thing done was a shot
  function here(m, ws, what) {   // the one place every world is at (null + an error if they differ)
    if (!ws.length) return null;
    const a = ws[0];
    for (const w of ws) if (!w.pos || !a.pos || Math.hypot(w.pos.x - a.pos.x, w.pos.y - a.pos.y) > SAME_PLACE_IN) {
      err(m, `the branches before it end in different places (${[...new Set(ws.map(v => LOC_LABEL[v.at] || 'somewhere'))].join(', ')}): ${what || 'put this move at the end of each branch'} (rule V1)`);
      return null;
    }
    return a.at;
  }
  function route(m, table, to, from) {   // the spec carries where it came from (key), for "Save as standard route"
    const key = { table: table === PARK ? 'park' : 'routes', to, from, found: false };
    const r = table[to] && table[to][from];
    if (r) return Object.assign({}, r, { key: Object.assign(key, { found: true }) });
    // from Top flower itself (a cycle that shot there ends there, 2026-12-14): Top flower Shot's route, 9 in away
    const near = from === 'topFlower' && table[to] && table[to].topFlowerShot;
    if (near) {
      warn(m, `no standard route to ${label(to)} from Top flower: Top flower Shot's route is used (9 in away); check it on the Blocks tab, then save it as a standard route`);
      return Object.assign({}, near, { key });
    }
    // no standard route: plan the drive around the hive (field.js planDrive, step 2, 2026-12-14)
    const a = from ? where(from) : null, b = where(to), pl = a && b && FK.planDrive ? FK.planDrive(a, b, 90) : null;
    const tail = 'check it on the Blocks tab, then save it as a standard route';
    if (pl && pl.via) {
      warn(m, `no standard route to ${label(to)} from ${label(from)}: planned around the hive (via ${pl.via.map(v => '(' + v.join(', ') + ')').join(' ')}); ${tail}`);
      return { h: 90, via: pl.via, key };
    }
    warn(m, `no standard route to ${label(to)} from ${from ? label(from) : 'here'}: driven straight`
      + (pl && pl.straight ? ' (clear of the hive and walls)' : pl ? ', and no clear way round was found' : '') + `; ${tail}`);
    return { h: 90, key };
  }
  const moveTo = (ws, loc) => { for (const w of ws) { w.at = loc; w.pos = where(loc); } };

  function harvest(m, ws, source, pre) {   // pre: part prefix (a retry's parts are "harvest.goto" ...)
    const from = here(m, ws); if (from === null && ws.length) return [];
    for (const w of ws) if (w.used.includes(source)) { err(m, `${LOC_LABEL[source]} is already collected on this run (rule H2)`); break; }
    if (PL_HARVEST[source] && ws.some(w => w.noPL)) err(m, `no ${OPT_LABEL[source]} on a loading-end start: the partner shoots its preload at the garden side first (rule H3)`);
    let out;
    if (source === 'gardenCorner') {
      const r = route(m, ROUTES, 'gardenCorner', from);   // routes.js; none: straight in, facing the corner
      out = [G(m, pre + 'goto', 'gardenCorner', r.key.found ? r : { h: -90, mx: 40, key: r.key }, true),
             pushCollectB(m, pre + 'collect', from === 'gardenClose' ? 1500 : 2000)];
    } else if (PL_HARVEST[source]) {
      // leg 1 to the approach point is a route in routes.js (routes[approach][from]); leg 2, the slow run in to the
      // wall, is the same from everywhere.  The two legs are one continuous path (2026-12-14: were two gotos with a
      // stop at the approach point); the run in keeps its own max 20.  Then collect 1000/0 (2026-12-10: Mr Phil wants the intake to finish taking the balls at the wall; no jiggle).
      const [ap, h] = PL_HARVEST[source], r = route(m, ROUTES, ap, from);
      const run = () => G(m, pre + 'contact', source, { h, mx: 20 }, true);
      out = [from === ap ? run() : pathB(m, pre + 'path', G(m, pre + 'approach', ap, r.key.found ? r : { h, key: r.key }), run()),
             collectB(m, pre + 'collect', 1000, 0)];
    } else if (from === 'leftStage') {   // already at the approach point: only the run in is left
      out = [downOnTheWay(m, pre, from ? where(from) : (ws[0] && ws[0].pos), G(m, pre + 'contact', 'leftFlower', { h: 180, mx: 30, via: [LEFT_SQUARE] }, true)),
             pushCollectB(m, pre + 'collect', 1000), tag({ type: 'prune', power: 0.4, ms: FLOWER_PRUNE_MS }, m, pre + 'prune')];
      for (const w of ws) { w.flower = 'down'; w.harvested = true; }
    } else if (m.approach === 'direct') {
      // rule LF1 (2026-12-14, Mr Phil, as TP3 for Top flower): ONE goto from where the robot is straight to the flower,
      // no Left flower approach point; its curve from planSquareDrive (the last via straight out from the flower, so it
      // comes in square, rule F2); Mr Phil fits the via points by hand (tuned values / a standard route)
      const lf = where('leftFlower') || { x: 14.7, y: 48 }, a = from ? where(from) : (ws[0] && ws[0].pos);
      const key = { table: 'routes', to: 'leftFlower', from, found: false }, saved = ROUTES.leftFlower && ROUTES.leftFlower[from];
      let spec = saved ? Object.assign({}, saved, { key: Object.assign(key, { found: true }) }) : null;
      if (!spec) {
        const sq = a && FK.planSquareDrive ? FK.planSquareDrive(a, lf, 180, 180) : { none: true };
        if (sq.none) warn(m, `no clear square drive to Left flower from ${label(from)} was found: driven straight; check it on the Blocks tab`);
        spec = { h: 180, mx: 30, via: sq.via || [], key };
      }
      out = [downOnTheWay(m, pre, a, G(m, pre + 'in', 'leftFlower', spec, true)),
             pushCollectB(m, pre + 'collect', 1000), tag({ type: 'prune', power: 0.4, ms: FLOWER_PRUNE_MS }, m, pre + 'prune')];
      for (const w of ws) { w.flower = 'down'; w.harvested = true; }
    } else {
      // leg 1 (to the Left flower approach point) is a route in routes.js (routes.leftStage[from]); leg 2, curving in to
      // end square to the flower (rule F2), is the same from everywhere and stays fixed here
      const r = route(m, ROUTES, 'leftStage', from);
      out = [downOnTheWay(m, pre, from ? where(from) : (ws[0] && ws[0].pos),
               pathB(m, pre + 'path', G(m, pre + 'stage', 'leftStage', r.key.found ? r : { h: 180, mx: 40, key: r.key }),
                     G(m, pre + 'contact', 'leftFlower', { h: 180, mx: 30, via: [LEFT_SQUARE] }, true))),
             pushCollectB(m, pre + 'collect', 1000), tag({ type: 'prune', power: 0.4, ms: FLOWER_PRUNE_MS }, m, pre + 'prune')];
      for (const w of ws) { w.flower = 'down'; w.harvested = true; }
    }
    moveTo(ws, source);
    for (const w of ws) w.used.push(source);
    return out;
  }
  function shootAt(m, ws, at, flowerUp, pre) {
    const from = here(m, ws);
    const g = G(m, pre + 'goto', at, route(m, ROUTES, at, from));
    const down = at === 'topFlowerShot' && m.flowerDown === 'onTheWay', out = [];
    if (down) {   // lower the flower while driving there (after a delay, if set), ready for a top flower cycle
      // (the delay is capped so the flower is down FLOWER_DOWN_LEAD_MS before the drive ends)
      const sp = from ? where(from) : (ws[0] && ws[0].pos), cap = sp ? lowerDelayMs(1000 * FK.gotoTime(g, pathLen(sp, g))) : 0;
      const d = Math.min(m.flowerDelayMs > 0 ? m.flowerDelayMs : 0, cap), fd = flowerB(m, pre + 'flower', 'down');
      out.push(par(m, pre + 'par', g, d ? seq(m, pre + 'seq', waitB(m, pre + 'flowerWait', d), fd) : fd));
      for (const w of ws) w.flower = 'down';
    } else out.push(...upOnTheWay(m, ws, g));
    if (down) { /* the flower is down: no flower up */ }
    else if (flowerUp) { out.push(flowerB(m, pre + 'flower', 'up')); for (const w of ws) w.flower = 'up'; }
    out.push(shootB(m, pre + 'shoot'));
    moveTo(ws, at);
    return out;
  }
  function hasFlower(m, bs) {
    return bs.some(b => b.move === m.id && (b.type === 'flower' || (LISTS_OF_BLOCK[b.type] || []).some(l => hasFlower(m, b[l] || []))));
  }
  function checkB(m, part, remember, up, tipped) { return tag({ type: 'checkHive', remember: remember || '', ifUp: up, ifTipped: tipped }, m, part); }

  function list(ms, ws) {   // build a list of moves from worlds ws; returns [blocks, worlds at its end]
    const out = [];
    for (const m of ms) {
      if (m === first) continue;
      before.set(m, ws.map(cloneW));
      const raising = ws.some(w => w.raise) && !(KINDS[m.move] && (KINDS[m.move].params || []).some(p => p[0] === 'flowerUp'));
      const start = raising ? (ws[0] && ws[0].pos) : null;
      const r = one(m, ws);
      if (raising && raiseOnTheWay(m, r.blocks, start, undefined)) for (const w of r.worlds) { w.raise = false; w.raiseNow = false; }
      else if (!raising) for (const w of r.worlds) if (!r.keepHarvested) { w.raise = false; w.raiseNow = false; }
      for (const b of r.blocks) out.push(b);
      ws = r.worlds;
      // a move (not a harvest) that moves the flower itself decides where it is from then on (flowerUp = auto)
      if (!r.keepHarvested && m.move !== 'harvest' && m.move !== 'retry' && hasFlower(m, r.blocks)) for (const w of ws) w.harvested = false;
      // a move with branches leaves "shot" as its branches did; any other move: did it end with a shot?
      if (!(KINDS[m.move] || {}).lists) { // a shot skipped because the hive stayed down counts too, so a top flower cycle doesn't fire it after all
        const last = r.blocks[r.blocks.length - 1];
        const shot = !!last && (last.type === 'shoot' || (last.type === 'checkHive' && last.ifUp.some(b => b.type === 'shoot')));
        for (const w of ws) w.shot = shot; }
      applyTune(m, r.blocks);
      after.set(m, ws.map(cloneW));
    }
    listEnd.set(ms, ws.map(cloneW));
    return [out, ws];
  }
  function branch(m, key, ws) {   // a branch list of move m, built from worlds ws
    if (!Array.isArray(m[key])) m[key] = [];
    if (!ws.length) warn(m, `the “${LIST_LABEL[key]}” branch can never run`);
    return list(m[key], ws);
  }

  function one(m, ws) {
    ws = ws.map(cloneW);
    const from = () => here(m, ws);
    switch (m.move) {
      case 'start': err(m, 'start must be the first move, and only once'); return { blocks: [], worlds: ws };
      case 'shoot': return { blocks: [shootB(m, 'shoot', m.minMs)], worlds: ws };
      case 'goto': {
        if (!m.to || !byId[m.to]) { err(m, m.to ? `named point ${m.to} is missing` : 'pick the point to go to'); return { blocks: [], worlds: ws }; }
        const to = locOfPoint(m.to), f = from();
        if (f === to) warn(m, `the robot is already at ${label(to)}`);
        const blocks = [G(m, 'goto', to, route(m, ROUTES, to, f))];
        moveTo(ws, to);
        return { blocks, worlds: ws };
      }
      case 'wait': return { blocks: [waitB(m, 'wait', m.ms ?? 1000)], worlds: ws };
      case 'shootAt': return { blocks: shootAt(m, ws, m.at || 'tiltCheck', m.flowerUp === 'yes', ''), worlds: ws };
      case 'waitDownAt': {
        const at = m.at || 'tiltCheck', wt = m.waitMs > 0 ? m.waitMs : 0, here = at === 'here';
        const a = ws[0], same = !!a && ws.every(w => w.pos && a.pos && Math.hypot(w.pos.x - a.pos.x, w.pos.y - a.pos.y) <= SAME_PLACE_IN);
        const f = same ? a.at : null, g = !here && f !== at ? G(m, 'goto', at, route(m, ROUTES, at, f)) : null;
        const blocks = [...upOnTheWay(m, ws, g)];
        if (!here) moveTo(ws, at);
        if (!wt) warn(m, 'the wait for the partner’s tip has no timeout: if the partner never tips, the auto stops here (rule W1)');
        blocks.push(tag({ type: 'waitHiveDown', timeoutMs: wt }, m, 'wait'));
        const shoots = m.onTimeout !== 'park' && m.onTimeout !== 'branch';
        const tipW = ws.map(cloneW), ownW = ws.map(cloneW); for (const w of tipW) w.shot = false; for (const w of ownW) w.shot = shoots;
        const [tb, tw] = branch(m, 'tipped', tipW), [ob, ow] = branch(m, 'timedOut', ownW);
        const cb = checkB(m, 'check', '', shoots ? [shootB(m, 'shoot'), ...ob] : ob, tb);
        cb.notSeen = 'up';   // not seen after the wait must not read as "the partner tipped it"
        blocks.push(cb);
        return { blocks, worlds: tw.concat(ow) };
      }
      case 'waitUpAt': {
        const at = m.at || 'tiltCheck', wt = m.waitMs > 0 ? m.waitMs : 0, blocks = [];
        // allowed even where the branches end in different places: the robot then drives straight from wherever it is
        const a = ws[0], same = !!a && ws.every(w => w.pos && a.pos && Math.hypot(w.pos.x - a.pos.x, w.pos.y - a.pos.y) <= SAME_PLACE_IN);
        const f = same ? a.at : null, g = f !== at ? G(m, 'goto', at, route(m, ROUTES, at, f)) : null;
        if (m.flowerDown === 'atSpot') {   // drive there, flower down, then wait (no flower up on the way)
          if (g) blocks.push(g);
          blocks.push(flowerB(m, 'flower', 'down'));
          for (const w of ws) w.flower = 'down';
        } else blocks.push(...upOnTheWay(m, ws, g));
        moveTo(ws, at);
        blocks.push(tag({ type: 'waitHiveUp', timeoutMs: wt }, m, 'wait'));
        // with a timeout the wait can end with the hive still down: then no shot.  The "if shot" branch runs after the
        // shot, the "if timed out" one instead of it (both inside the checkHive that follows the wait, so the robot code
        // is unchanged).  Stinger shows the branches only with a timeout; without one, moves left in them still build:
        // "if shot" right after the shot, "if timed out" never (warned).
        const shotW = ws.map(cloneW); for (const w of shotW) w.shot = true;
        if (wt > 0) {
          const outW = ws.map(cloneW); for (const w of outW) w.shot = false;
          const [sb, sw] = branch(m, 'shot', shotW), [tb, tw] = branch(m, 'timedOut', outW);
          blocks.push(checkB(m, 'check', '', [shootB(m, 'shoot'), ...sb], tb));
          return { blocks, worlds: sw.concat(tw) };
        }
        const [sb, sw] = branch(m, 'shot', shotW);
        if ((m.timedOut || []).length) branch(m, 'timedOut', []);   // warns: it can never run without a timeout
        blocks.push(shootB(m, 'shoot'), ...sb);
        return { blocks, worlds: sw };
      }
      case 'flower': {
        const pos = m.position || 'down';
        for (const w of ws) w.flower = pos;
        return { blocks: [flowerB(m, 'flower', pos)], worlds: ws };
      }
      case 'harvest': return { blocks: harvest(m, ws, m.source || 'gardenCorner', ''), worlds: ws };
      case 'retry': {
        const src = m.source || 'gardenCorner', f = from();
        if (f !== null && f !== 'tiltCheck') warn(m, `a retry starts at Tilt check (the robot is at ${LOC_LABEL[f] || 'another place'})`);
        const blocks = harvest(m, ws, src, 'harvest.');
        blocks.push(...shootAt(m, ws, 'tiltCheck', false, 'shoot.'));
        blocks.push(waitB(m, 'check.wait', CHECK_WAIT_MS), checkB(m, 'check', '', [], []));
        return { blocks, worlds: ws };
      }
      case 'tipCheck': {
        const at = m.at || 'here', blocks = [];
        // at = afterShot (no longer offered since 2026-12-09, the user's choice: use "hive check here" and set waitMs):
        // old plans still build it, a fixed CHECK_WAIT_MS wait first
        if (at === 'afterShot') blocks.push(...upOnTheWay(m, ws, null), waitB(m, 'wait', CHECK_WAIT_MS));
        else if (at !== 'here') {
          const r = route(m, ROUTES, at, from());
          if (at === 'leftStage' && !r.key.found) r.h = 180;   // face the flower, ready to harvest it
          blocks.push(...upOnTheWay(m, ws, G(m, 'goto', at, r))); moveTo(ws, at);
        } else if (m.flowerUp === 'no') {
          // checked where it harvested (HC2: at Left flower): the tool stays down; each branch's first drive raises it
          for (const w of ws) if (w.flower === 'down' && w.harvested) w.raise = true;
        } else blocks.push(...upOnTheWay(m, ws, null));
        if (m.waitMs > 0) blocks.push(waitB(m, at === 'afterShot' ? 'wait2' : 'wait', m.waitMs));
        const upW = ws.map(cloneW), tipW = ws.map(cloneW);
        if (m.remember) { for (const w of upW) delete w.flags[m.remember]; for (const w of tipW) w.flags[m.remember] = true; }
        const [ub, uw] = branch(m, 'up', upW), [tb, tw] = branch(m, 'tipped', tipW);
        const cb = checkB(m, 'check', m.remember, ub, tb);
        if (m.far) cb.far = true;   // read at the other end: its "up" is the success and midway counts as up (rule HC4)
        blocks.push(cb);
        return { blocks, worlds: uw.concat(tw) };
      }
      case 'ifFlag': {
        if (!m.flag) err(m, 'name the flag');
        const setW = ws.filter(w => w.flags[m.flag]), notW = ws.filter(w => !w.flags[m.flag]);
        const [sb, sw] = branch(m, 'set', setW), [nb, nw] = branch(m, 'notSet', notW);
        return { blocks: [tag({ type: 'ifFlag', flag: m.flag || '', ifSet: sb, ifNotSet: nb }, m, 'if')], worlds: sw.concat(nw) };
      }
      case 'cross': {
        const to = m.to || 'loading', f = from();
        if (to === 'garden') {
          if (f !== null && f !== 'topFlowerShot') warn(m, `the standard crossing to the garden starts at Top flower Shot (the robot is at ${LOC_LABEL[f] || 'another place'})`);
          const end = m.end === 'leftStage' ? 'leftStage' : 'gardenLane';
          const blocks = [end === 'leftStage' ? G(m, 'goto', 'leftStage', { h: 180, via: [[33.5, 118], [32, 62]] })
                                              : G(m, 'goto', 'gardenLane', { h: -180, via: [[33.5, 118], [32.5, 101]] })];
          moveTo(ws, end);
          return { blocks, worlds: ws };
        }
        if (to === 'loadingShot') {
          if (f !== null && f !== 'leftFlower') warn(m, `the standard drive to the loading shot starts at Left flower (the robot is at ${LOC_LABEL[f] || 'another place'})`);
          const blocks = [par(m, 'par', G(m, 'goto', 'flowerLane', { h: 90 }), seq(m, 'seq', waitB(m, 'wait', FLOWER_UP_DELAY_MS), flowerB(m, 'flower', 'up'))), shootB(m, 'shoot')];
          moveTo(ws, 'flowerLane'); for (const w of ws) w.flower = 'up';
          return { blocks, worlds: ws };
        }
        // one goto on the standard route to Top flower Shot (2026-12-14: was a path through the Flower lane point, a
        // leftover of the old fast-then-slow driving); the flower is lowered on the way, down FLOWER_DOWN_LEAD_MS
        // before the path ends (2026-12-15: it used to be bumped first)
        const g = G(m, 'goto', 'topFlowerShot', route(m, ROUTES, 'topFlowerShot', f));
        const cs = f ? where(f) : (ws[0] && ws[0].pos), cd = cs ? lowerDelayMs(1000 * FK.gotoTime(g, pathLen(cs, g))) : 0;
        const blocks = [par(m, 'par', g, cd > 0 ? seq(m, 'seq', waitB(m, 'wait', cd), flowerB(m, 'down', 'down')) : flowerB(m, 'down', 'down'))];
        moveTo(ws, 'topFlowerShot'); for (const w of ws) w.flower = 'down';
        return { blocks, worlds: ws };
      }
      case 'topFlowerCycle': {
        const f = from();
        const direct = m.approach === 'direct' && f !== 'topFlowerShot' && f !== 'loadingShot1';
        if (!direct) for (const w of ws) if (w.flower !== 'down') { err(m, 'the flower must be down first (cross to the loading end, or wait for up at Loading shot 1 with the flower down)'); break; }
        for (const w of ws) if (w.used.includes('topFlower')) { err(m, 'Top flower is already collected on this run (rule H2)'); break; }
        let blocks;
        // rule PU1 (2026-12-25, Mr Phil): every Top flower cycle pushes into the flower while it collects (PushCommand)
        // the collect-only cycle (shoot no) collects for 1500 ms (2026-12-25, Mr Phil)
        const tfCollect = t => pushCollectB(m, 'collect', m.shoot === 'no' ? 1500 : t);
        const outside = direct && shootsOutside(m);
        if (outside) {
          // The robot arrives full (rule TP2; 2026-12-26, Mr Phil; tested on the robot): stop outside the flower, at
          // Top flower Shot, and shoot there, THEN run in, so the intake is running when the tool lets the pollen go.  (It
          // used to shoot at the flower: a full robot's intake is stopped, so the pollen piled up at the bottom of the
          // flower and then didn't flow into the intake.)  The flower is lowered on the way to Top flower Shot.  A plain
          // shoot: nothing falls while it shoots, so it needs no minimum time.
          const g = G(m, 'goto', 'topFlowerShot', route(m, ROUTES, 'topFlowerShot', f));
          const a = f ? where(f) : (ws[0] && ws[0].pos), d = a ? lowerDelayMs(1000 * FK.gotoTime(g, pathLen(a, g))) : 0;
          blocks = [par(m, 'par', (d > 0 ? seq(m, 'seq', waitB(m, 'wait', d), flowerB(m, 'down', 'down')) : seq(m, 'seq', flowerB(m, 'down', 'down'))), g),
                    shootB(m, 'shoot1')];
          moveTo(ws, 'topFlowerShot'); for (const w of ws) w.flower = 'down';   // the run in is timed from here
          blocks.push(G(m, 'in', 'topFlower', { h: 90, mx: 40 }, true), tfCollect(1000));
        } else if (direct) {
          // straight to the flower (2026-12-14, Mr Phil; tested on the robot): ONE goto from where the robot is to
          // Top flower, no Top flower Shot and no point in between.  Its curve (field.js planSquareDrive) has its last
          // via point straight behind the flower, so it comes in square (rule F2), and stays clear of the hive.  Speed: a
          // goal plan ignores every mx (rule SP1, in G()), so 65 in/s; a playbook plan gets the mx: 40 below on the
          // planned curve, or a saved route's own mx (none = 65).  The flower is lowered FLOWER_DOWN_LEAD_MS before it arrives (all of the drive if that is shorter).
          const tf = where('topFlower') || { x: 48, y: 129.8 }, a = f ? where(f) : (ws[0] && ws[0].pos);
          // A standard route (routes.topFlower[from], saved from a reshaped path, 2026-12-24) is used instead when there is one.
          const key = { table: 'routes', to: 'topFlower', from: f, found: false }, saved = ROUTES.topFlower && ROUTES.topFlower[f];
          let spec = saved ? Object.assign({}, saved, { key: Object.assign(key, { found: true }) }) : null;
          if (!spec) {
            const sq = a && FK.planSquareDrive ? FK.planSquareDrive(a, tf, 90, 90) : { none: true };
            if (sq.none) warn(m, `no clear square drive to Top flower from ${label(f)} was found: driven straight; check it on the Blocks tab`);
            spec = { h: 90, mx: 40, via: sq.via || [], key };
          }
          const path = G(m, 'in', 'topFlower', spec, true);
          const P = a ? FK.pathPts(a, path) : [];
          let len = 0; for (let i = 1; i < P.length; i++) len += Math.hypot(P[i].x - P[i - 1].x, P[i].y - P[i - 1].y);
          const d = lowerDelayMs(FK.gotoTime(path, len) * 1000);
          // (the flower sequence goes first in the parallel only so check.py, which walks a parallel's children in order,
          // sees the tool down before the run in; both run together)
          blocks = [par(m, 'par', (d > 0 ? seq(m, 'seq', waitB(m, 'wait', d), flowerB(m, 'down', 'down')) : seq(m, 'seq', flowerB(m, 'down', 'down'))), path),
                    tfCollect(1000)];
          for (const w of ws) w.flower = 'down';
        } else if (f === 'loadingShot1') blocks = [G(m, 'in', 'topFlower', { h: 90, via: [[48, 119.5]], mx: 40 }, true), tfCollect(2000)];
        else {
          if (f !== null && f !== 'topFlowerShot') warn(m, `starts at Top flower Shot or Loading shot 1 (the robot is at ${LOC_LABEL[f] || 'another place'})`);
          // the first shot empties the robot before it collects; skipped when it has just shot (e.g. shoot at Top flower
          // Shot, flower down on the way), on every way the branches can have gone
          blocks = (m.firstShot === 'no' || (ws.length && ws.every(w => w.shot)) ? [] : [shootB(m, 'shoot1')]).concat(G(m, 'in', 'topFlower', { h: 90, mx: 40 }, true), tfCollect(1000));
        }
        // (shoot = atFlower, the old shoot-while-collecting, is read as 'yes')
        // no prune in the double shoot (2026-12-26, Mr Phil): shoot #2 is fired where the collect leaves the robot
        if (m.shoot === 'no') blocks.push(tag({ type: 'prune', power: 0.4, ms: FLOWER_PRUNE_MS }, m, 'prune'));
        // The double shoot's second volley is fired where it collected, at the flower, with no drive out to
        // Top flower Shot (2026-12-24, Mr Phil; tested on the robot).  The other cycles still drive out.
        const stay = outside && m.shoot !== 'no';
        // The flower is raised by the NEXT move's first drive, FLOWER_UP_DELAY_MS into it (rule FL3; 2026-12-15, Mr Phil:
        // raising it after the shot took too long).  (A next move that doesn't drive leaves it down until one does, as
        // after a flower harvest.)
        blocks.push(...(stay ? [] : [G(m, 'out', 'topFlowerShot', { h: 90 })]), ...(m.shoot !== 'no' ? [shootB(m, 'shoot', outside ? 0 : 1500)] : []));
        moveTo(ws, stay ? 'topFlower' : 'topFlowerShot'); for (const w of ws) { w.flower = 'down'; w.harvested = true; w.raise = true; w.raiseNow = !stay; w.used.push('topFlower'); }
        return { blocks, worlds: ws, keepHarvested: true };
      }
      case 'park': {
        const at = PARK_AT[m.at || 'left'] || 'parkLeft', f = from();
        const r = route(m, PARK, at, f);
        const blocks = upOnTheWay(m, ws, G(m, 'goto', at, { h: r.h, via: r.via, mx: r.mx, key: r.key }));
        moveTo(ws, at); for (const w of ws) w.parked = at;
        return { blocks, worlds: ws };
      }
    }
    err(m, 'unknown move');
    return { blocks: [], worlds: ws };
  }

  function applyTune(m, blocks) {
    const t = m.tune; if (!t) return;
    const walk = bs => { for (const b of bs) {
      if (b.move === m.id && t[b.part]) for (const [k, v] of Object.entries(t[b.part])) {
        if (v === null) delete b[k]; else b[k] = clone(v);
        if (k === 'timeoutMs' && v !== null) fixed.add(b);
      }
      for (const l of LISTS_OF_BLOCK[b.type] || []) if (b.move === m.id) walk(b[l]);   // a branch's own moves apply their own tune
    } };
    walk(blocks);
  }

  const [blocks, endW] = list(moves, worlds);

  // K1: one park point per plan
  const parks = new Set(endW.map(w => w.parked || ''));
  if (parks.size > 1) err(null, `runs end at different park points (${[...parks].map(p => p ? LOC_LABEL[p] : 'no park').join(', ')}): use one park point in every branch (rule K1)`);

  parkHeadings(blocks);
  if (GOAL_PLAN) untilStoppedAll(blocks);
  finish(blocks, { x: startPose.x, y: startPose.y });
  return { startPose, blocks, errors, warnings, after, before, listEnd, routed };

  // ---- rule PK2 (2026-12-28, Mr Phil): a drive to Park left / Park right keeps the heading the robot arrives with
  // (the heading of the goto before it on every way the branches can go; the start pose's if none), so it doesn't turn
  // into the park; a park route's own `h` is not used.  Worked out on the finished blocks, so tuned headings earlier in
  // the plan count.  A heading tuned on the park move itself still wins.  Arrivals that differ keep the route's heading
  // (warned).
  function parkHeadings(bs) {
    const norm = h => { h = ((h + 180) % 360 + 360) % 360 - 180; return h === -180 ? 180 : h; };
    const isPark = b => { const k = routed.get(b.move + '|' + b.part); return k && k.table === 'park'; };
    const tunedH = b => { const m = findMove(moves, b.move), t = m && m.tune && m.tune[b.part]; return !!t && typeof t.headingDeg === 'number'; };
    const walk = (l, hs) => {   // hs: the headings the robot can arrive with -> the headings after the list
      for (const b of l) {
        if (b.type === 'goto') {
          if (isPark(b) && !tunedH(b)) {
            const arr = [...new Set([...hs].map(norm))];
            if (arr.length === 1) b.headingDeg = arr[0];
            else warn(findMove(moves, b.move), `arrives with different headings (${arr.join(', ')}): the park route's heading is used (rule PK2)`);
          }
          hs = new Set([b.headingDeg]);
        } else if (b.type === 'checkHive' || b.type === 'ifFlag') {
          const out = new Set();
          for (const k of LISTS_OF_BLOCK[b.type]) for (const h of walk(b[k] || [], hs)) out.add(h);
          hs = out;
        } else if (LISTS_OF_BLOCK[b.type]) hs = walk(b.blocks || [], hs);   // parallel / sequence / path: in order
      }
      return hs;
    };
    walk(bs, new Set([Number(startPose.headingDeg) || 0]));
  }
  // ---- goal rule EN1 (2026-12-14, Mr Phil): every goto ends once stopped near its end (untilStopped; in a path, the
  // last leg only), so a move in the open ends quickly despite a small error; the timeout only acts when blocked
  function untilStoppedAll(bs) {
    for (const b of bs) {
      if (b.type === 'goto') b.untilStopped = true;
      else if (b.type === 'path') (b.blocks || []).forEach((k, i, a) => { if (i === a.length - 1) k.untilStopped = true; else delete k.untilStopped; });
      else for (const l of LISTS_OF_BLOCK[b.type] || []) untilStoppedAll(b[l] || []);
    }
  }
  // ---- timeouts (rules T1 / T2), as build.py: every goto gets the generous (open) timeout; a goto into a wall or
  // flower ends by itself once stopped there (untilStopped), so its timeout is only a backstop too (since 2026-12-07)
  function finish(bs, pose) {
    for (const b of bs) {
      const t = b.type;
      if (t === 'goto') {
        if (!fixed.has(b)) b.timeoutMs = timeoutFor(FK.gotoTime(noLimit(b), plen(bezier(pose, b))) + TIMEOUT_MARGIN_S);
        pose = { x: b.x, y: b.y };
      } else if (t === 'path') {
        const legs = b.blocks;
        // one move: its time (and one margin) shared between the legs, as the robot adds up their timeouts
        const lens = legs.map(leg => { const len = plen(bezier(pose, leg)); pose = { x: leg.x, y: leg.y }; return len; });
        FK.pathTimes(legs.map(noLimit), lens).forEach((s, i) => {
          if (!fixed.has(legs[i])) legs[i].timeoutMs = timeoutFor(s + TIMEOUT_MARGIN_S / legs.length);
        });
      } else if (t === 'parallel' || t === 'sequence') {
        const p = pose;
        for (const k of b.blocks) { const q = finish([k], p); if (q.x !== p.x || q.y !== p.y) pose = q; }
      } else if (t === 'checkHive') { const a = finish(b.ifUp, pose); finish(b.ifTipped, pose); pose = a; }
      else if (t === 'ifFlag') { const a = finish(b.ifSet, pose); finish(b.ifNotSet, pose); pose = a; }
    }
    return pose;
  }
}

// ---------------------------------------------------------------- what can come next (for the Add buttons)
// worlds: where the robot can be at the insert point.  Returns [{label, move}] of the moves that make sense there
// ("shoot at" is one entry, {label, choices: [{label, move}]}: the planner shows it as a list of destinations).
function nextMoves(ws, points) {
  const byId = {}; for (const p of points || []) byId[p.id] = p;
  notePoints(points);
  const out = [], add = (label, m) => out.push({ label, move: m });
  if (!ws || !ws.length) return [{ label: 'wait', move: { move: 'wait', ms: 1000 } }];
  const a = ws[0], same = ws.every(w => w.pos && a.pos && Math.hypot(w.pos.x - a.pos.x, w.pos.y - a.pos.y) <= SAME_PLACE_IN);
  const at = same ? a.at : null, used = s => ws.some(w => w.used.includes(s)), down = ws.every(w => w.flower === 'down');
  add('shoot here', { move: 'shoot' });
  out.push({ label: 'wait for up, shoot at…', choices: SHOOT_SPOTS.map(to => ({ label: LOC_LABEL[to], move: { move: 'waitUpAt', at: to, waitMs: 0 } }))
    .concat({ label: LOC_LABEL.loadingShot1 + ', flower down (for a top flower cycle)', move: { move: 'waitUpAt', at: 'loadingShot1', waitMs: 0, flowerDown: 'atSpot' } }) });
  out.push({ label: 'flower…', choices: ['up', 'down'].map(p => ({ label: p, move: { move: 'flower', position: p } })) });
  if (at) {   // one "shoot at" with a list of destinations (at is null when the branches end in different places, rule V1)
    const choices = SHOOT_SPOTS.filter(to => to !== at).map(to => ({ label: LOC_LABEL[to], move: Object.assign({ move: 'shootAt', at: to },
      to === 'tiltCheck' ? { flowerUp: down ? 'yes' : 'no' } : {}) }));
    out.push({ label: 'shoot at…', choices });
  }
  if (at && hasRoute(ROUTES, 'gardenCorner', at) && !used('gardenCorner')) add('harvest Garden corner', { move: 'harvest', source: 'gardenCorner' });
  if (at && (at === 'leftStage' || hasRoute(ROUTES, 'leftStage', at)) && !used('leftFlower')) add('harvest Left flower', { move: 'harvest', source: 'leftFlower' });
  for (const [s, [ap]] of Object.entries(PL_HARVEST))
    if (at && (at === ap || hasRoute(ROUTES, ap, at)) && !used(s) && !ws.some(w => w.noPL)) add('harvest ' + OPT_LABEL[s], { move: 'harvest', source: s });
  if (at === 'tiltCheck') for (const s of ['gardenCorner', 'leftFlower']) if (!used(s)) add('retry with ' + LOC_LABEL[s] + ' pollen', { move: 'retry', source: s });
  add('hive check here', { move: 'tipCheck', at: 'here', up: [], tipped: [] });
  if (at && at !== 'tiltCheck' && hasRoute(ROUTES, 'tiltCheck', at)) add('hive check at Tilt check', { move: 'tipCheck', at: 'tiltCheck', up: [], tipped: [] });
  if (at && at !== 'leftStage') add('hive check at Left flower approach', { move: 'tipCheck', at: 'leftStage', up: [], tipped: [] });
  if (at && hasRoute(ROUTES, 'flowerLane', at)) add('hive check at Flower lane', { move: 'tipCheck', at: 'flowerLane', up: [], tipped: [] });
  if (at && hasRoute(ROUTES, 'parkRight', at)) add('hive check at Park right', { move: 'tipCheck', at: 'parkRight', up: [], tipped: [] });
  if (at === 'leftFlower' || at === 'gardenCorner' || at === 'tiltCheck') add('cross to the loading end', { move: 'cross', to: 'loading' });
  if (at === 'leftFlower') add('to Flower lane, shoot', { move: 'cross', to: 'loadingShot' });
  if (at === 'topFlowerShot') out.push({ label: 'cross to the garden end…', choices: [
    { label: LOC_LABEL.gardenLane, move: { move: 'cross', to: 'garden' } },
    { label: LOC_LABEL.leftStage, move: { move: 'cross', to: 'garden', end: 'leftStage' } }] });
  // shown with the flower up too (2026-12-10), but grayed out (disabled, with a tip) until the flower is down
  if ((at === 'topFlowerShot' || at === 'loadingShot1') && !used('topFlower')) {
    add('top flower cycle', { move: 'topFlowerCycle' });
    if (!down) Object.assign(out[out.length - 1], { disabled: true, tip: 'lower Flower to enable' });
  }
  // one "park at…" list (2026-12-09; was a "park at Park left" and a "park at Park right" entry): Park left and Park
  // right only (the user's choice), offered from anywhere like "shoot at…"; with no standard route from here the
  // goto is driven straight and the planner warns
  // go to…: every named point but the one the robot is at (new points show up here by themselves)
  if (at) out.push({ label: 'go to…', choices: (points || []).filter(p => locOfPoint(p.id) !== at).map(p => ({ label: p.name, move: { move: 'goto', to: p.id } })) });
  if (at) out.push({ label: 'park at…', choices: ['left', 'right'].map(k => ({ label: LOC_LABEL[PARK_AT[k]], move: { move: 'park', at: k } })) });
  const flags = new Set(); for (const w of ws) for (const f of Object.keys(w.flags)) flags.add(f);
  for (const f of flags) add(`if flag “${f}”`, { move: 'ifFlag', flag: f, set: [], notSet: [] });
  add('wait', { move: 'wait', ms: 1000 });
  const byLabel = (p, q) => p.label.localeCompare(q.label);   // buttons and their lists are shown alphabetically
  for (const o of out) if (o.choices) o.choices.sort(byLabel);
  return out.sort(byLabel);
}

// ---------------------------------------------------------------- tuning: carry block edits back into the moves
// Compares the plan's blocks with a fresh build of its moves.  Where only numbers differ (same blocks, same order),
// each difference on a generated block becomes its move's tune, and the computed timeouts are refreshed IN PLACE
// (the block objects stay the same, so the planner's selection and drags carry on).  Returns {handEdited, changed}.
const KEYS_SKIP = new Set(['type', 'move', 'part', 'blocks', 'ifUp', 'ifTipped', 'ifSet', 'ifNotSet']);
function flatten(bs) { const out = []; (function w(l) { for (const b of l) { out.push(b); for (const k of LISTS_OF_BLOCK[b.type] || []) { out.push('[' + k); w(b[k] || []); out.push(']'); } } })(bs); return out; }
const sig = x => typeof x === 'string' ? x : x.type + '|' + (x.move || '') + '|' + (x.part || '');
function sameShape(a, b) { if (a.length !== b.length) return false; for (let i = 0; i < a.length; i++) if (sig(a[i]) !== sig(b[i])) return false; return true; }
function findMove(ms, id) { for (const m of ms || []) { if (m.id === id) return m; for (const l of (KINDS[m.move] || {}).lists || []) { const r = findMove(m[l], id); if (r) return r; } } return null; }
const eq = (a, b) => JSON.stringify(a) === JSON.stringify(b);

function capture(plan, points) {
  if (!plan.moves || !plan.moves.length) return { handEdited: false, changed: false };
  const r0 = build(plan, points), cur = flatten(plan.blocks), gen0 = flatten(r0.blocks);
  let changed = false;
  const m0 = plan.moves[0];   // the start pose belongs to the start move
  if (m0 && m0.move === 'start' && plan.startPose) for (const k of new Set([...Object.keys(plan.startPose), ...Object.keys(r0.startPose)])) {
    const cv = k in plan.startPose ? plan.startPose[k] : null, gv = k in r0.startPose ? r0.startPose[k] : null;
    if (eq(cv, gv)) continue;
    m0.tune = m0.tune || {}; m0.tune.start = m0.tune.start || {}; m0.tune.start[k] = cv === null ? null : clone(cv); changed = true;
  }
  if (!sameShape(cur, gen0)) return { handEdited: true, changed };
  for (let i = 0; i < cur.length; i++) {
    const c = cur[i], g = gen0[i]; if (typeof c === 'string' || !c.move) continue;
    const m = findMove(plan.moves, c.move); if (!m) continue;
    for (const k of new Set([...Object.keys(c), ...Object.keys(g)])) {
      if (KEYS_SKIP.has(k)) continue;
      const cv = k in c ? c[k] : null, gv = k in g ? g[k] : null;
      if (eq(cv, gv)) continue;
      m.tune = m.tune || {}; m.tune[c.part] = m.tune[c.part] || {};
      m.tune[c.part][k] = cv === null ? null : clone(cv);
      changed = true;
    }
  }
  if (changed) {   // refresh the computed timeouts in place
    const gen1 = flatten(build(plan, points).blocks);
    for (let i = 0; i < cur.length; i++) if (typeof cur[i] !== 'string' && 'timeoutMs' in gen1[i] && cur[i].type === 'goto') cur[i].timeoutMs = gen1[i].timeoutMs;
  }
  return { handEdited: false, changed };
}

// ---------------------------------------------------------------- ids
function nextMoveId(moves) {
  let n = 0;
  (function w(ms) { for (const m of ms || []) { const k = /^m(\d+)$/.exec(m.id || ''); if (k) n = Math.max(n, +k[1]); for (const l of (KINDS[m.move] || {}).lists || []) w(m[l]); } })(moves);
  return 'm' + (n + 1);
}
function giveIds(moves) {   // every move gets an id (m1, m2 ...); returns moves
  upgrade(moves);
  (function w(ms) { for (const m of ms || []) { if (!m.id) m.id = nextMoveId(moves); for (const l of (KINDS[m.move] || {}).lists || []) { if (!Array.isArray(m[l])) m[l] = []; w(m[l]); } } })(moves);
  return moves;
}

const PB = { xyOf, xyLoc, shownLists, setRoutes, routesFileText, routes: () => ({ routes: ROUTES, park: PARK }), KINDS, LIST_LABEL, OPT_LABEL, LOC, LOC_LABEL, build, nextMoves, capture, describe, flatten, findMove, nextMoveId, giveIds, label, locOfPoint };
if (typeof module !== 'undefined' && module.exports) module.exports = PB; else root.PLAYBOOK = PB;
})(typeof window !== 'undefined' ? window : this);
