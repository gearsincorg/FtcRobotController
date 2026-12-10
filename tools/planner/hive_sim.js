// The Hive's simulator: runs two auto plans at the same time against a hive that tips when it is shot into, so the
// plans' checkHive / waitHiveUp blocks decide by themselves.  Pure logic, no DOM.
// Runs in a page (window.HIVESIM, needs field.js first) and in Node (module.exports; tools/planner/hive_sim_test.js).
//
// Hive model (tools/playbook/PLAYBOOK.md, "Field terms"):
//   - The garden side starts up with `startVolleys` already in it (the match starts that way), so one good volley tips
//     it the first time.  A good volley into the side that is up adds 1 to its count; at `volleysToTip` the hive
//     starts to tip (T0).  It is fully tipped at T0 + `tipTime`, when the up side swaps and the count restarts.  After
//     the second tip (the loading side) the hive is back where it started (it see-saws).
//   - Which side a volley goes into: the turret aims at the nearer goal, so y < 72 (where the robot is when the volley
//     ends) is the garden side, otherwise the loading side.
//   - What a robot reads (checkHive, waitHiveUp) depends on its own end of the field: at the garden end the hive is up
//     while the garden side is up; at the loading end, while the loading side is up.
//   - While tipping: the side that was shot into still reads up until T0 + `seenInterval`; the other side reads down
//     until T0 + tipTime - seenInterval; between the two, both read down.  Volleys while tipping don't count.
//   - Volleys into the side that is down, misses, and volleys while the hive moves change nothing (logged).
// Balls: each robot starts with CAPACITY (4).  A shoot empties it (Good or Miss); a shoot with none does nothing to the
// hive.  A collect block at a harvest spot (SPOTS, within SPOT_RADIUS) fills the robot, unless that spot has already
// been harvested by either robot.  A full robot takes nothing and leaves the spot.  Balls picked up while just driving
// are not modelled, except at the two P/L spots (2026-12-10, Alliance preload and Corner preload: 4 balls in a row
// against a wall, the moves.js harvest sources preload / cornerPL): there the robot drives in with the intake running
// and no collect block, so a goto that ends on the spot's point (within DRIVE_IN_RADIUS) harvests it when it arrives.
// A collect block there works too.
// Timing is the planner's rough estimate (field.js gotoTime, SHOOT_S, the blocks' own times), the same as Stinger's.
(function (root) {
"use strict";
const FK = (typeof module !== 'undefined' && module.exports) ? require('./field.js') : root.FIELDKIT;
const { pathPts, plen, gotoTime, pathTimes, poseAlong, robotsOverlap, SHOOT_S, HIVE_MID_Y, FIELD_W, BUDGET_S, num } = FK;

const DEFAULTS = { volleysToTip: 2, startVolleys: 1, tipTime: 2.0, seenInterval: 0.2 };
const LISTS = { checkHive: ['ifUp', 'ifTipped'], ifFlag: ['ifSet', 'ifNotSet'], parallel: ['blocks'], sequence: ['blocks'], path: ['blocks'] };
const CAPACITY = 4, SPOT_RADIUS = 10, DRIVE_IN_RADIUS = 3;   // DRIVE_IN_RADIUS < 10: the approach points are 10-11.5 in out
// the places with balls, by their named point (x, y: used if the point is not in points.js).  driveIn: harvested by
// driving onto the point (no collect block needed).
const SPOTS = [{ id: 'p4', name: 'Garden corner', x: 6.5, y: 9.5 }, { id: 'p6', name: 'Left flower', x: 15.5, y: 48 }, { id: 'p8', name: 'Top flower', x: 48, y: 129 },
  { id: 'p32', name: 'Alliance preload', x: 9.5, y: 70.5, driveIn: true }, { id: 'p34', name: 'Corner preload', x: 25.5, y: 134.5, driveIn: true }];
const spotsFrom = points => SPOTS.map(s => { const q = (points || []).find(p => p.id === s.id); return q ? { ...s, x: q.x, y: q.y } : { ...s }; });
const atGarden = pose => pose.y < HIVE_MID_Y;
const sideName = garden => garden ? 'garden' : 'loading';

// ---------- the hive ----------
function makeHive(opt) {
  const h = { gardenUp: true, count: Math.max(0, Math.min(opt.startVolleys, opt.volleysToTip - 1)), tip: null, tips: 0 };   // tip: { t0, garden (the side shot into) }
  h.update = (t, emit) => {
    if (h.tip && t >= h.tip.t0 + opt.tipTime - 1e-9) {
      h.gardenUp = !h.gardenUp; h.count = 0; h.tip = null; h.tips++;
      emit({ kind: 'tipDone', text: `hive fully tipped: the ${sideName(h.gardenUp)} side is up` });
    }
  };
  // Does a robot at this end (garden = true) read the hive as up?
  h.isUp = (t, garden) => {
    if (h.tip) return garden === h.tip.garden ? t < h.tip.t0 + opt.seenInterval - 1e-9 : t >= h.tip.t0 + opt.tipTime - opt.seenInterval - 1e-9;
    return garden ? h.gardenUp : !h.gardenUp;
  };
  // A volley ends: returns what it did.
  h.volley = (t, garden, good) => {
    const side = sideName(garden);
    if (!good) return { result: 'miss', text: `volley into the ${side} side: MISS` };
    if (h.tip) return { result: 'wasted', text: `volley into the ${side} side: wasted (the hive is moving)` };
    if (garden !== h.gardenUp) return { result: 'wasted', text: `volley into the ${side} side: wasted (that side is down)` };
    h.count++;
    if (h.count >= opt.volleysToTip) {
      h.tip = { t0: t, garden };
      return { result: 'tip', text: `volley into the ${side} side: ${h.count}/${opt.volleysToTip}, TIP ${h.tips + 1} starts (${garden ? 'first tip: garden side' : 'second tip: loading side'})` };
    }
    return { result: 'good', text: `volley into the ${side} side: ${h.count}/${opt.volleysToTip}` };
  };
  h.snapshot = t => ({ gardenUp: h.gardenUp, count: h.count, tip: h.tip ? { ...h.tip, f: Math.min(1, (t - h.tip.t0) / opt.tipTime) } : null,
    seen: { garden: h.isUp(t, true), loading: h.isUp(t, false) } });
  return h;
}

// ---------- plans ----------
// A copy of the plan with every linked pose (pointId) moved to its named point, as the robot does at init.
function applyPoints(plan, points) {
  const p = JSON.parse(JSON.stringify(plan)), missing = [];
  const byId = new Map((points || []).map(q => [q.id, q])), byName = new Map((points || []).map(q => [q.name, q]));
  (function w(n) {
    if (Array.isArray(n)) { n.forEach(w); return; }
    if (!n || typeof n !== 'object') return;
    if ('x' in n && (n.pointId || n.point)) {
      const q = (n.pointId && byId.get(n.pointId)) || (!n.pointId && byName.get(n.point));
      if (q) { n.x = q.x; n.y = q.y; } else missing.push(n.point || n.pointId);
    }
    Object.values(n).forEach(w);
  })(p);
  return { plan: p, missing };
}
const branchName = (b, list) => list === 'ifUp' ? 'if up' : list === 'ifTipped' ? 'if down'
  : list === 'ifSet' ? `if '${b.flag}' set` : list === 'ifNotSet' ? `if '${b.flag}' not set` : null;
const gotoName = b => b.label || b.point || `(${Math.round(b.x)}, ${Math.round(b.y)})`;
// Every shoot block, in plan order: { key, label, where }.  key is its place in the plan (e.g. blocks[3].ifTipped[0]),
// so the Good / Miss choices don't depend on which branches run.  where: the goto before it in the plan's order.
function listShoots(plan) {
  const out = []; let lastGoto = plan.startPose ? (plan.startPose.point || 'start') : 'start';
  (function w(list, key, crumbs) {
    list.forEach((b, i) => {
      const k = `${key}[${i}]`;
      if (b.type === 'goto') lastGoto = gotoName(b);
      if (b.type === 'shoot') out.push({ key: k, where: lastGoto, branch: crumbs.join(' › '), label: (crumbs.length ? crumbs.join(' › ') + ' › ' : '') + 'shoot at ' + lastGoto });
      for (const l of LISTS[b.type] || []) { const bn = branchName(b, l); w(b[l] || [], `${k}.${l}`, bn ? [...crumbs, bn] : crumbs); }
    });
  })(plan.blocks || [], 'blocks', []);
  return out;
}
// Every goto's path drawn from where the planner thinks it starts (both branches of each check, like Stinger's map),
// for the faint "could run" layer.
function staticSegs(plan) {
  const segs = [];
  const run = (list, pos) => { for (const b of list || []) pos = one(b, pos); return pos; };
  function one(b, pos) {
    switch (b.type) {
      case 'goto': { const pts = pathPts(pos, { x: b.x, y: b.y, via: b.via }); segs.push(pts); return { x: b.x, y: b.y, h: num(b.headingDeg, pos.h) }; }
      case 'checkHive': { const a = run(b.ifUp, pos); run(b.ifTipped, pos); return a; }
      case 'ifFlag': { const a = run(b.ifNotSet, pos); run(b.ifSet, pos); return a; }
      case 'parallel': { let np = pos; for (const k of b.blocks || []) { const r = one(k, pos); if (np === pos && (r.x !== pos.x || r.y !== pos.y)) np = r; } return np; }
      case 'sequence': case 'path': return run(b.blocks, pos);
    }
    return pos;
  }
  const sp = plan.startPose || { x: 0, y: 0 };
  run(plan.blocks, { x: sp.x, y: sp.y, h: num(sp.headingDeg, 0) });
  return segs;
}

// ---------- the block interpreter ----------
// Each node: start(t) then update(t) every tick until it returns true (done).  Zero-time blocks finish in the tick
// they start, and a sequence moves straight on to the next child in the same tick.
function makeRobot(idx, name, plan, delayS, shots, hive, emit, yard) {   // yard: { spots, taken: Map spot name -> robot, unlimited }
  const sp = plan.startPose || { x: 0, y: 0 };
  const R = { idx, name, pose: { x: sp.x, y: sp.y, h: num(sp.headingDeg, 0) }, balls: CAPACITY, flags: new Set(), active: new Set(), driven: [], volleys: [], done: false, endT: null };
  const say = (t, kind, text, key, extra) => emit(Object.assign({ t, robot: idx, kind, text, key }, extra || {}));
  const timed = (key, dur, onEnd) => {
    let t0 = 0;
    return { start(t) { t0 = t; R.active.add(key); }, update(t) { if (t - t0 >= dur - 1e-9) { R.active.delete(key); if (onEnd) onEnd(t); return true; } return false; } };
  };
  const instant = fn => ({ start(t) { fn(t); }, update() { return true; } });
  function seq(list, key) {
    const kids = (list || []).map((b, i) => node(b, `${key}[${i}]`));
    let i = 0;
    return {
      start(t) { i = 0; if (kids.length) kids[0].start(t); },
      update(t) {
        while (i < kids.length) {
          if (!kids[i].update(t)) return false;
          if (++i < kids.length) kids[i].start(t);
        }
        return true;
      },
    };
  }
  // A goto ends on a drive-in spot (Alliance / Corner preload): the intake took the balls on the way in.
  const driveIn = (t, b, key) => {
    const s = yard.spots.find(q => q.driveIn && Math.hypot(q.x - b.x, q.y - b.y) <= DRIVE_IN_RADIUS);
    if (!s) return;
    if (yard.taken.has(s.name)) say(t, 'harvest', `harvest ${s.name}: nothing, ${yard.taken.get(s.name) === idx ? 'this robot' : 'the other robot'} already took it`, key, { got: 0, spot: s.name });
    else if (R.balls >= CAPACITY) say(t, 'harvest', `harvest ${s.name}: already full`, key, { got: 0, spot: s.name });
    else { const got = CAPACITY - R.balls; R.balls = CAPACITY; yard.taken.set(s.name, idx); say(t, 'harvest', `harvest ${s.name}: +${got} balls (driven in)`, key, { got, spot: s.name }); }
  };
  const legDur = new Map();   // goto -> its share of its path block's time
  function node(b, key) {
    switch (b.type) {
      case 'goto': {
        let t0 = 0, pts, dur, h0, h1;
        return {
          start(t) {
            t0 = t; h0 = R.pose.h; h1 = num(b.headingDeg, h0);
            pts = pathPts(R.pose, { x: b.x, y: b.y, via: b.via }); dur = legDur.get(b) ?? gotoTime(b, plen(pts));
            R.active.add(key); R.driven.push({ pts, key, t0: t, t1: t + dur });
          },
          update(t) {
            const f = dur > 0 ? (t - t0) / dur : 1;
            if (f >= 1 - 1e-9) { R.pose = { x: b.x, y: b.y, h: h1 }; R.active.delete(key); driveIn(t, b, key); return true; }
            R.pose = poseAlong(pts, f, h0, h1); return false;
          },
        };
      }
      case 'path': {
        const run = seq(b.blocks, `${key}.blocks`);
        return {
          start(t) {   // one move: time the legs together, from where the robot is now
            let from = R.pose;
            const legs = (b.blocks || []).filter(k => k.type === 'goto');
            const lens = legs.map(k => { const len = plen(pathPts(from, { x: k.x, y: k.y, via: k.via })); from = k; return len; });
            pathTimes(legs, lens).forEach((d, i) => legDur.set(legs[i], d));
            run.start(t);
          },
          update: run.update,
        };
      }
      case 'sequence': return seq(b.blocks, `${key}.blocks`);
      case 'shoot': {
        const good = (shots && shots[key]) !== 'miss';
        const dur = Math.max(SHOOT_S, (b.minShootTimeMs || 0) / 1000);
        let loaded = 0;   // balls on board when the volley starts
        const volley = timed(key, dur, t => {
          const v = loaded > 0 ? hive.volley(t, atGarden(R.pose), good) : { result: 'empty', text: 'shoot: NO BALLS' };
          if (!yard.unlimited) R.balls = 0;
          say(t, 'volley', v.text, key, { result: v.result, at: { x: R.pose.x, y: R.pose.y } });
        });
        // R.volleys: when each volley ran, for the page's animation
        return { start(t) { loaded = R.balls; R.volleys.push({ key, t0: t, t1: t + dur, good, balls: loaded }); volley.start(t); }, update: volley.update };
      }
      case 'collect': {
        let spot = null, mine = false;
        const c = timed(key, (b.timeoutMs || 0) / 1000, t => {
          if (!spot) { say(t, 'harvest', 'collect: no balls here', key, { got: 0 }); return; }
          if (mine) { const got = CAPACITY - R.balls; R.balls = CAPACITY; say(t, 'harvest', `harvest ${spot.name}: +${got} balls`, key, { got, spot: spot.name }); }
          else if (yard.taken.has(spot.name)) say(t, 'harvest', `harvest ${spot.name}: nothing, ${yard.taken.get(spot.name) === idx ? 'this robot' : 'the other robot'} already took it`, key, { got: 0, spot: spot.name });
          else say(t, 'harvest', `harvest ${spot.name}: already full`, key, { got: 0, spot: spot.name });
        });
        return {
          start(t) {   // the first robot to start collecting there gets the spot
            spot = yard.spots.find(s => Math.hypot(s.x - R.pose.x, s.y - R.pose.y) <= SPOT_RADIUS) || null;
            mine = !!spot && !yard.taken.has(spot.name) && R.balls < CAPACITY;
            if (mine) yard.taken.set(spot.name, idx);
            c.start(t);
          },
          update: c.update,
        };
      }
      case 'prune': return timed(key, 2 * (b.ms || 0) / 1000);
      case 'jiggle': return timed(key, (b.ms || 0) / 1000);
      case 'wait': return timed(key, (b.ms || 0) / 1000);
      case 'flower': return timed(key, 0.2);
      case 'setFlag': return instant(t => { const f = String(b.flag || '').trim(); if (f) { R.flags.add(f); say(t, 'flag', `flag '${f}' set`, key); } });
      case 'checkHive': {
        const up = seq(b.ifUp, `${key}.ifUp`), tipped = seq(b.ifTipped, `${key}.ifTipped`); let kid = null;
        return {
          start(t) {
            const g = atGarden(R.pose), isUp = hive.isUp(t, g), fl = String(b.remember || '').trim();
            if (!isUp && fl) R.flags.add(fl);
            say(t, 'check', `check hive (${sideName(g)} end): ${isUp ? 'UP → if up' : 'DOWN → if down'}${!isUp && fl ? `, flag '${fl}' set` : ''}`, key, { up: isUp });
            kid = isUp ? up : tipped; kid.start(t);
          },
          update(t) { return kid.update(t); },
        };
      }
      case 'ifFlag': {
        const yes = seq(b.ifSet, `${key}.ifSet`), no = seq(b.ifNotSet, `${key}.ifNotSet`); let kid = null;
        return {
          start(t) {
            const f = String(b.flag || '').trim(), set = R.flags.has(f);
            say(t, 'ifFlag', `if flag '${f}': ${set ? 'SET → if set' : 'not set → if not set'}`, key);
            kid = set ? yes : no; kid.start(t);
          },
          update(t) { return kid.update(t); },
        };
      }
      case 'waitHiveUp': {
        let t0 = 0; const lim = (b.timeoutMs || 0) / 1000;
        return {
          start(t) { t0 = t; R.active.add(key); },
          update(t) {
            const g = atGarden(R.pose);
            if (hive.isUp(t, g)) { R.active.delete(key); say(t, 'waitDone', `wait for up (${sideName(g)} end): UP after ${(t - t0).toFixed(1)} s`, key); return true; }
            if (lim > 0 && t - t0 >= lim - 1e-9) { R.active.delete(key); say(t, 'waitTimeout', `wait for up (${sideName(g)} end): timed out after ${lim.toFixed(1)} s`, key); return true; }
            return false;
          },
        };
      }
      case 'parallel': {
        const kids = (b.blocks || []).map((k, i) => node(k, `${key}.blocks[${i}]`)); let done = [];
        return {
          start(t) { done = kids.map(() => false); kids.forEach(k => k.start(t)); },
          update(t) { kids.forEach((k, i) => { if (!done[i]) done[i] = k.update(t); }); return done.every(Boolean); },
        };
      }
    }
    return instant(() => {});   // an unknown block: nothing (the robot would refuse the plan)
  }
  const main = seq(plan.blocks, 'blocks');
  const delay = Math.max(0, delayS || 0);
  let started = false;
  R.update = t => {
    if (R.done) return;
    if (!started) { if (t < delay - 1e-9) return; started = true; say(t, 'start', delay > 0 ? `starts after a ${delay} s delay` : 'starts'); main.start(t); }
    if (main.update(t)) { R.done = true; R.endT = t; R.active.clear(); say(t, 'end', `plan done at ${t.toFixed(1)} s`); }
  };
  return R;
}

// ---------- the run ----------
// robots: [{ name, plan, delayS, shots: { key: 'good' | 'miss' } }]; points: the named points (points.js);
// hive: { volleysToTip, startVolleys, tipTime, seenInterval }; robot: the footprint (field.js DEFAULT_ROBOT).
function run(opts) {
  const hiveOpt = Object.assign({}, DEFAULTS, opts.hive || {});
  const dt = opts.dt || 0.02, maxT = opts.maxTime || 45, size = opts.robot || FK.DEFAULT_ROBOT;
  const events = [], warnings = [], frames = [];
  const emit = e => events.push(e);
  const hive = makeHive(hiveOpt);
  const yard = { spots: spotsFrom(opts.points), taken: new Map(), unlimited: !!opts.unlimitedBalls };
  const robots = (opts.robots || []).filter(r => r && r.plan).map((r, i) => {
    const ap = applyPoints(r.plan, opts.points);
    if (ap.missing.length) warnings.push({ robot: i, text: `${r.name}: linked point(s) not in points.js: ${[...new Set(ap.missing)].join(', ')} (the robot would refuse the plan; the plan's own numbers are used)` });
    return makeRobot(i, r.name, ap.plan, r.delayS, r.shots, hive, emit, yard);
  });
  let collide = null;
  let t = 0;
  for (; ; t = Math.round((t + dt) * 1e6) / 1e6) {
    hive.update(t, e => emit(Object.assign({ t, robot: -1 }, e)));
    for (const R of robots) R.update(t);
    if (robots.length === 2) {
      const hit = robotsOverlap(robots[0].pose, robots[1].pose, size);
      if (hit && !collide) { collide = { t0: t }; emit({ t, robot: -1, kind: 'collision', text: 'ROBOTS COLLIDE' }); }
      if (!hit && collide) { emit({ t, robot: -1, kind: 'collisionEnd', text: `robots apart again (touching ${(t - collide.t0).toFixed(1)} s)` }); warnings.push({ robot: -1, t: collide.t0, text: `the robots collide at ${collide.t0.toFixed(1)} s for ${(t - collide.t0).toFixed(1)} s` }); collide = null; }
    }
    frames.push({ t, poses: robots.map(R => ({ ...R.pose })), active: robots.map(R => [...R.active]), done: robots.map(R => R.done), balls: robots.map(R => R.balls), taken: [...yard.taken.keys()], hive: hive.snapshot(t) });
    if ((robots.every(R => R.done) && !hive.tip) || t >= maxT) break;   // a tip under way is shown to its end
  }
  if (collide) warnings.push({ robot: -1, t: collide.t0, text: `the robots collide at ${collide.t0.toFixed(1)} s and are still touching at the end` });
  for (const R of robots) {
    if (!R.done) warnings.push({ robot: R.idx, text: `${R.name}: still running at ${maxT} s (a wait for up with no timeout?)` });
    else if (R.endT > BUDGET_S) warnings.push({ robot: R.idx, text: `${R.name}: ends at ${R.endT.toFixed(1)} s, after the ${BUDGET_S} s auto` });
    if (R.pose.x > FIELD_W) warnings.push({ robot: R.idx, text: `${R.name}: ends past the centre line` });
  }
  return { dt, end: t, frames, events, warnings, hive: hiveOpt, spots: yard.spots,
    robots: robots.map(R => ({ name: R.name, endT: R.endT, done: R.done, flags: [...R.flags], driven: R.driven, volleys: R.volleys })) };
}
// The frame at time t (frames are dt apart from 0).
function frameAt(res, t) { const i = Math.max(0, Math.min(res.frames.length - 1, Math.round(t / res.dt))); return res.frames[i]; }

const HS = { DEFAULTS, CAPACITY, run, frameAt, listShoots, staticSegs, applyPoints, makeHive };
if (typeof module !== 'undefined' && module.exports) module.exports = HS; else root.HIVESIM = HS;
})(typeof window !== 'undefined' ? window : this);
