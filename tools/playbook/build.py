#!/usr/bin/env python3
"""Build auto plans from playbook moves (tools/playbook/PLAYBOOK.md).

    python tools/playbook/build.py                # write every recipe below to tools/plans/<name>.json
    python tools/playbook/build.py --out DIR      # write them somewhere else (e.g. to compare)
    python tools/playbook/build.py NAME [NAME..]  # only these
    --force: overwrite a plan that has a `moves` list (2026-12-07: the plans are now made from moves in
    Stinger's Playbook tab, tools/planner/moves.js, which rebuilds these 8 block for block; this script
    is kept only until that has been used for a while)

Each recipe in recipes/<name>.md is mirrored by a function here (RECIPES at the bottom), written in
the same moves.  Change the recipe first, then this function, then rebuild and run check.py.

Timeouts are not hand-set: finish() walks the plan and gives every goto one from the planner's
expected time (rules T1 / T2): max(1.4 x expected, expected + 0.6 s) (rounded up to 100 ms), for
every goto: a goto ending against a wall or a flower has untilStopped, so it ends once stopped there
and its timeout is only a backstop (until 2026-12-07 it got a tight expected + 0.45 s).  The expected time is the planner's rough estimate, so these
need checking on the robot; to keep a tuned value, pass t=<ms> to G() and say so in the recipe.
"""
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from check import bezier, plen, POINTS, drive_time, top_speed, TOOLS  # noqa: E402

BY_NAME = {p['name']: pid for pid, p in POINTS.items()}
CHECK_WAIT_MS = 750          # a tip check right after a shot waits this long: the last ball is still in flight


# ---------------------------------------------------------------- blocks
def G(pt, h, via=(), mx=0, solid=False, t=None):
    """goto a named point (or an (x, y) tuple), heading h, optional via points, speed cap mx.  solid = it ends
    against a wall or flower (untilStopped: it ends once stopped there).  t = a fixed timeout in ms instead of the computed one."""
    b = {'type': 'goto', 'label': ''}
    if isinstance(pt, str):
        pid = BY_NAME[pt]
        b.update(point=pt, pointId=pid, x=POINTS[pid]['x'], y=POINTS[pid]['y'])
    else:
        b.update(x=pt[0], y=pt[1])
    b.update(headingDeg=h, maxSpeed=mx, via=[{'x': a, 'y': c} for a, c in via], timeoutMs=t or 0)
    if solid:
        b['untilStopped'] = True   # also ends once stopped against the wall / flower (GoToCommand), as moves.js
    b['_solid'] = solid
    b['_fixed'] = t is not None
    return b


def shoot(min_ms=0): return {'type': 'shoot', 'minShootTimeMs': min_ms, 'transferOnly': False}
def flower(pos): return {'type': 'flower', 'position': pos}
FLOWER_JIGGLE_MS = 0     # as tools/planner/moves.js (new Flower Tool, 2026-12-24; was 1000)


def collect(t, jiggle=0): return {'type': 'collect', 'timeoutMs': t, 'jiggleMs': jiggle}
def prune(power=0.4, ms=250): return {'type': 'prune', 'power': power, 'ms': ms}
def wait(ms): return {'type': 'wait', 'ms': ms}
def wait_hive_up(ms): return {'type': 'waitHiveUp', 'timeoutMs': ms}
def par(*b): return {'type': 'parallel', 'blocks': list(b)}
def seq(*b): return {'type': 'sequence', 'blocks': list(b)}
def path(*legs): return {'type': 'path', 'blocks': list(legs)}
def check(up, tipped, remember=''): return {'type': 'checkHive', 'remember': remember, 'ifUp': list(up), 'ifTipped': list(tipped)}
def if_flag(flag, if_set, if_not): return {'type': 'ifFlag', 'flag': flag, 'ifSet': list(if_set), 'ifNotSet': list(if_not)}


# ---------------------------------------------------------------- moves (PLAYBOOK.md)
START = {'garden': ('Garden start 1', -90), 'loading': ('Loading start 1', 90),
         'corner': ('Corner', 180), 'allianceWall': ('Alliance Wall', 180)}

LEFT_STAGE = (23, 48)        # 7.5 in out from the Left flower contact pose: the last leg is straight and square


def preload_garden_close():
    return [G('Garden close', 270, [(23.5, 14), (19, 13.5)], 40), shoot()]


def preload_loading_shot1(wait_ms):
    """Second tipper: wait for the partner's first tip (at most wait_ms), then shoot (fallback: shoot anyway)."""
    return [G('Loading shot 1', 90, (), 55), flower('down'), wait_hive_up(wait_ms), shoot()]


def harvest_garden_corner(frm):
    if frm == 'gardenClose':
        return [G('Garden corner', -90, (), 40, solid=True), collect(1500, 0)]
    return [G('Garden corner', -90, [(8.5, 15)], 40, solid=True), collect(2000, 0)]   # from Tilt check


def harvest_left_flower(frm):
    """Flower down first, then a path whose last leg runs straight and square into the flower; collect; prune."""
    lead = {'tiltCheck': G(LEFT_STAGE, 180, [(24, 48)], 40),
            'gardenLane': G(LEFT_STAGE, 180, [(30, 48)], 40),
            'betterShot': G(LEFT_STAGE, 180, [(23, 40), (26, 48)], 40)}[frm]
    return [flower('down'), path(lead, G('Left flower', 180, (), 30, solid=True)), collect(1000, FLOWER_JIGGLE_MS), prune()]


def tilt_check_from_corner():
    return [G('Tilt check', 100, [(19, 13.5)], 40)]


def tip_check_after_shot(up=(), tipped=()):
    """A tip check right after a first-tip shot (rule H1, optional): wait for the last ball to land, then check."""
    return [wait(CHECK_WAIT_MS), check(up, tipped)]


def after_garden_shot(check_it=True, retry_src='gardenCorner', up_then=(), tipped=()):
    """What follows a first-tip (garden-side) shot; both parts are the recipe's choice (H1 is optional).
    check_it False: nothing (no check, no retry).  Otherwise a tip check; while still up, retry once with pollen
    from retry_src ('gardenCorner', 'leftFlower', or None for no retry), then up_then.  Each location is
    harvested at most once a run (H2), so a recipe never retries from a place it already used."""
    if not check_it:
        return []
    return tip_check_after_shot(up=(retry(retry_src) if retry_src else []) + list(up_then), tipped=tipped)


def shoot_at_tilt_check(frm, flower_up=False):
    g = {'leftFlower': G('Tilt check', -90, [(18.5, 40.5)], 40),   # facing -90: the retry to Garden corner needs no turn (R1)
         'gardenCorner': G('Tilt check', 100, [(19.5, 14)], 40)}[frm]
    return [g] + ([flower('up')] if flower_up else []) + [shoot()]


def retry(source):
    """Failed first tip: collect from source (once: H2), shoot at Tilt check again, check again (only logged)."""
    if source == 'gardenCorner':
        return harvest_garden_corner('tiltCheck') + shoot_at_tilt_check('gardenCorner') + tip_check_after_shot()
    if source == 'leftFlower':
        return harvest_left_flower('tiltCheck') + shoot_at_tilt_check('leftFlower') + tip_check_after_shot()
    raise ValueError(f"unknown retry source {source!r}")


def cross_to_loading(frm):
    if frm == 'leftFlower':
        legs = path(G('Garden lane', 90, [(28, 48.5), (31.0172, 52)], 30), G('Flower lane', 90, (), 55),
                    G('Top flower Shot', 90, [(35.5, 122.5), (49.5, 111.5)], 40))
    elif frm == 'gardenCorner':   # from the corner: swing out east into the lane first
        legs = path(G('Flower lane', 90, [(34, 20)], 55), G('Top flower Shot', 90, [(35.5, 123.5), (49.5, 110.5)], 40))
    else:   # from Tilt check
        legs = path(G('Flower lane', 90, [(34, 45)], 55), G('Top flower Shot', 90, [(35.5, 123.5), (49.5, 110.5)], 40))
    # 2026-12-15: no bump position any more; the flower goes down at the start of the drive, which is at least 1 s
    # before the path ends (the planner's cross move times it later when the drive is long)
    return [par(legs, flower('down'))]


def cross_to_garden():
    return [G('Garden lane', -180, [(33.5, 118), (32.5, 101)], 50)]


def to_loading_shot(h):
    return [par(G('Flower lane', h, (), 55), seq(wait(500), flower('up'))), shoot()]


def top_flower_cycle(frm):
    """At Top flower Shot (or Loading shot 1, already shot) with the flower down.  No shoot while creeping in (S1):
    shoot first, then in, collect, back out to Top flower Shot and stop (F4), shoot what came in."""
    if frm == 'topFlowerShot':
        head = [shoot(), G('Top flower', 90, (), 40, solid=True), collect(1000, FLOWER_JIGGLE_MS)]
    else:
        head = [G('Top flower', 90, [(48, 119.5)], 40, solid=True), collect(2000, FLOWER_JIGGLE_MS)]
    return head + [G('Top flower Shot', 90, (), 50), shoot(1500), flower('up')]


# ---------------------------------------------------------------- timeouts
TIMEOUT_MARGIN_S = 1.5   # as tools/planner/moves.js: a timeout is the drive estimate plus this, only a backstop


def timeout_ms(s): return int(math.ceil(s * 10)) * 100


def finish(blocks, pose):
    """Give every goto its timeout, walking the plan from pose; returns the end pose (of the first branch)."""
    for b in blocks:
        t = b['type']
        if t == 'goto':
            e = drive_time(plen(bezier(pose, (b['x'], b['y']), b.get('via'))), top_speed(b))
            if not b.pop('_fixed'):
                b['timeoutMs'] = timeout_ms(e + TIMEOUT_MARGIN_S)
            b.pop('_solid')
            pose = (b['x'], b['y'])
        elif t == 'path':
            legs = b['blocks']
            lens = []
            for leg in legs:
                lens.append(plen(bezier(pose, (leg['x'], leg['y']), leg.get('via'))))
                pose = (leg['x'], leg['y'])
            total = sum(lens)
            whole = drive_time(total, total / sum(n / top_speed(g) for n, g in zip(lens, legs))) if total >= 0.5 else 0
            for n, leg in zip(lens, legs):   # one move: its time and one margin shared between the legs
                if not leg.pop('_fixed'):
                    leg['timeoutMs'] = timeout_ms((whole * n / total if total else 0) + TIMEOUT_MARGIN_S / len(legs))
                leg.pop('_solid')
        elif t in ('parallel', 'sequence'):
            p = pose
            for k in b['blocks']:
                q = finish([k], p)
                if q != p:
                    pose = q
        elif t == 'checkHive':
            a = finish(b['ifUp'], pose)
            finish(b['ifTipped'], pose)
            pose = a
        elif t == 'ifFlag':
            a = finish(b['ifSet'], pose)
            finish(b['ifNotSet'], pose)
            pose = a
    return pose


def plan(name, note, start, blocks):
    pt, h = START[start]
    pid = BY_NAME[pt]
    sp = {'point': pt, 'pointId': pid, 'x': POINTS[pid]['x'], 'y': POINTS[pid]['y'], 'headingDeg': h}
    finish(blocks, (sp['x'], sp['y']))
    return {'name': name, 'version': 1, 'note': note, 'startPose': sp, 'keepOut': [], 'blocks': blocks}


# ---------------------------------------------------------------- recipes (recipes/<name>.md)
def park(at, h, via=()):
    return G(at, h, via, 40)


def gdn1_solo(park_at):
    """Q-GDN1-Solo-PkL / PkR (was Garden-ParkLeft / Garden-SLOW / Garden-Solo)."""
    P = {'Park left': {'tilt': park('Park left', 90, [(30, 60), (30, 112)]),
                       'lane': park('Park left', 90, [(24, 116)]),
                       'tfs': park('Park left', 180, [(40, 124), (28, 120)])},
         'Park right': {'tilt': park('Park right', 90, [(30, 60), (24, 92)]),
                        'lane': park('Park right', 90, [(27.5, 95)]),
                        'tfs': park('Park right', 180, [(49, 118.5), (32.5, 99.5)])}}[park_at]
    return (preload_garden_close() + harvest_garden_corner('gardenClose') + tilt_check_from_corner() + [
        check(up=[shoot()] + tip_check_after_shot(
                  up=retry('leftFlower') + cross_to_loading('tiltCheck'),
                  tipped=harvest_left_flower('tiltCheck') + cross_to_loading('leftFlower')),
              tipped=cross_to_loading('tiltCheck'),
              remember='Flower Full')]
        + top_flower_cycle('topFlowerShot') + [
        if_flag('Flower Full',
                cross_to_garden() + harvest_left_flower('gardenLane') + [
                    check(up=shoot_at_tilt_check('leftFlower', flower_up=True) + tip_check_after_shot() + [P['tilt']],
                          tipped=to_loading_shot(90) + [P['lane']])],
                [P['tfs']])])


def gdn1_noret():
    """Q-GDN1-NoRet-PkL (was Garden-NoReturn)."""
    return ([G('better shot', 180, [(28.5, 14)], 40), shoot()] + harvest_left_flower('betterShot')
            + [G('Tilt check', -90, [(18.5, 40.5)], 40),
               check(up=[shoot()] + after_garden_shot(retry_src='gardenCorner'), tipped=[])]
            + cross_to_loading('tiltCheck') + top_flower_cycle('topFlowerShot')
            + [park('Park left', 180, [(40, 124), (28, 120)])])


def gdn1_wait5():
    """P-GDN1-Wait5-NoPk (was Garden-Wait_Playoff).  Playoff: no park needed, never end carrying pollen."""
    return ([G('Tilt check', -90, (), 55), wait(5000),
             # one check: not tipped -> shoot the preload, then straight to the garden for more (no check after it).
             # The crossing is in each branch (V1): its vias are fitted to where that branch leaves the robot.
             check(up=[shoot()] + after_garden_shot(check_it=False) + harvest_garden_corner('tiltCheck')
                      + cross_to_loading('gardenCorner'),
                   tipped=cross_to_loading('tiltCheck'))]
            + top_flower_cycle('topFlowerShot')
            + cross_to_garden() + harvest_left_flower('gardenLane')
            + [check(up=shoot_at_tilt_check('leftFlower', flower_up=True) + tip_check_after_shot(),
                     tipped=to_loading_shot(90))])


def lod2_both():
    """Q-LOD2-Both-PkR (was Loading-Solo / Loading-Xtra)."""
    return (preload_loading_shot1(6000) + top_flower_cycle('loadingShot1') + cross_to_garden()
            + harvest_left_flower('gardenLane')
            + [check(up=shoot_at_tilt_check('leftFlower', flower_up=True)
                        + after_garden_shot(retry_src='gardenCorner')
                        + [park('Park right', 90, [(30, 60), (24, 92)])],
                     tipped=to_loading_shot(-180) + [park('Park right', -180, [(26.5, 94)])])])


def lod2_half():
    """Q-LOD2-Half-PkL (was Loading-half)."""
    return (preload_loading_shot1(6000) + top_flower_cycle('loadingShot1')
            + [G('Park left', -180, [(32.5, 124), (31.5, 119.5)], 50)])


def mary(start_check, up_shot, park_up, park_tipped, check_it=True, retry_src='gardenCorner'):
    """check_it / retry_src: what follows the first-tip shot (after_garden_shot)."""
    return [start_check, check(up=up_shot + [park_up],
                               tipped=[G('Tilt check', -90, *TILT_FROM[start_check['point']])] + [shoot()]
                                      + after_garden_shot(check_it, retry_src) + [park_tipped])]


TILT_FROM = {'Flower lane': ([(37, 90.5), (39, 30)],), 'Park right': ([(24, 76.5)],)}


def corm_pre():
    """Q-CORM-Pre-PkL (was my_LeftMary)."""
    return mary(G('Flower lane', -180, (), 0), [shoot()], G('Park left', 180, [(30, 121)]),
                G('Park left', -175, [(41.5, 48), (39.5, 126.5)]))


def walm_pre():
    """Q-WALM-Pre-PkR (was my_RightMary)."""
    return mary(G('Park right', -180, (), 0), [G('Top flower Shot', 180, [(42, 95.5), (32.5, 120)]), shoot()],
                G('Park right', 180, [(37.5, 119.5), (38, 96)]), G('Park right', 90, [(30, 60), (24, 92)]))


RECIPES = {
    'Q-GDN1-Solo-PkL': ('garden', lambda: gdn1_solo('Park left'), 'Playbook recipe Q-GDN1-Solo-PkL (built by tools/playbook/build.py)'),
    'Q-GDN1-Solo-PkR': ('garden', lambda: gdn1_solo('Park right'), 'Playbook recipe Q-GDN1-Solo-PkR (built by tools/playbook/build.py)'),
    'Q-GDN1-NoRet-PkL': ('garden', gdn1_noret, 'Playbook recipe Q-GDN1-NoRet-PkL (built by tools/playbook/build.py)'),
    'P-GDN1-Wait5-NoPk': ('garden', gdn1_wait5, 'Playbook recipe P-GDN1-Wait5-NoPk (built by tools/playbook/build.py)'),
    'Q-LOD2-Both-PkR': ('loading', lod2_both, 'Playbook recipe Q-LOD2-Both-PkR (built by tools/playbook/build.py)'),
    'Q-LOD2-Half-PkL': ('loading', lod2_half, 'Playbook recipe Q-LOD2-Half-PkL (built by tools/playbook/build.py)'),
    'Q-CORM-Pre-PkL': ('corner', corm_pre, 'Playbook recipe Q-CORM-Pre-PkL (built by tools/playbook/build.py)'),
    'Q-WALM-Pre-PkR': ('allianceWall', walm_pre, 'Playbook recipe Q-WALM-Pre-PkR (built by tools/playbook/build.py)'),
}


def main(argv):
    out = os.path.join(TOOLS, 'plans')
    if '--out' in argv:
        i = argv.index('--out')
        out = argv[i + 1]
        argv = argv[:i] + argv[i + 2:]
    force = '--force' in argv
    argv = [a for a in argv if a != '--force']
    names = argv or list(RECIPES)
    os.makedirs(out, exist_ok=True)
    for n in names:
        start, fn, note = RECIPES[n]
        p = plan(n, note, start, fn())
        dest = os.path.join(out, n + '.json')
        if os.path.exists(dest) and not force:
            with open(dest, encoding='utf-8') as f:
                if 'moves' in json.load(f):
                    print(f"skipped {dest}: it has moves (made in Stinger's Playbook tab, which owns it now); --force overwrites")
                    continue
        with open(dest, 'w', newline='\n') as f:
            json.dump(p, f, indent=2)
            f.write('\n')
        print(f"wrote {dest}")


if __name__ == '__main__':
    main(sys.argv[1:])
