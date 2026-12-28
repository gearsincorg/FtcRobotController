#!/usr/bin/env python3
"""Check auto plans against the playbook rules (tools/playbook/PLAYBOOK.md, "Rules").

    python tools/playbook/check.py                 # every tools/plans/*.json
    python tools/playbook/check.py FILE [FILE...]  # just these
    python tools/playbook/check.py --brief         # one line per break, no branch lists

Read-only: never changes a plan.  Every possible run through a plan (each checkHive up / tipped, flags
followed) is walked separately, so a break is reported with the branches it happens on, e.g.
"check#1 up, check#2 tipped".  Geometry follows tools/planner/index.html (Bezier paths through the via
points, the robot footprint from settings.json, the expected-time estimate), so numbers agree with the editor.

Rule ids (as in PLAYBOOK.md):
  F1 flower down before a flower approach      F2 square approach (last 6 in straight, heading square)
  F3 (note) a jiggle at a flower               F4 back out and stop after a flower collect
  K1 all parks of a plan at one point          K2 a plan that parks on one half of the loading zone never
                                                   crosses the other half (K2_ALLOWED: drives where it is meant)
  T1 goto ending against something solid: untilStopped   T2 every goto: timeout long enough to arrive
  H1 (optional: shown as a note, never a break) a first-tip (garden-side) shot is followed by a tip
     check before leaving the garden end; whether to check, and where retry pollen comes from, is
     the recipe's choice
  H2 each pollen location (Garden corner, Left flower, Top flower) is collected from at most once a run
  H3 a plan that starts at the loading end never collects a P/L (the partner shoots its preload first)
  W1 (note) a wait for up has no timeout       B1 every ball collected is shot
  S1 shoot in a parallel with a goto (the robot may be pinned)
  (N1, the old Q-GDN1-... naming code, was retired 2026-12-27, Mr Phil)
  T3 every run fits in 30 s (expected time, as the planner estimates it; worst case = every goto
     taking its full timeout is listed too)
  O1 no goto's footprint touches the hive legs (as the planner's obstacle check)
  O2 no goto's footprint (with its clearance) crosses the centre line onto the blue half; a via may lie past
     it, only the robot's frame along the path counts (2026-12-27, Mr Phil; the planner checks the same)
  S2 a shoot with a minimum shoot time (minShootTimeMs > 0) only at Top flower or straight after collecting there
     (pollen released from the flower arrives with gaps that would end the volley early); else a plain shoot
  R1 no goto turns the robot so far that the turret must flip (not shooting: past +-210 deg, the
     ShooterSubsystem flip point) or hits its soft limit (shooting: +-260 deg); R1_ALLOWED lists the drives
     where Mr Phil accepts the flip (Top flower / Top flower Shot -> Garden corner); a goto that drives under
     the hive is not checked either (Mr Phil, 2026-12-27: the turret flips there whatever the route)
  V1 a goto with via points always starts from the same place: the robot builds the path from where it
     is, so vias shaped for one start bend the path differently from another (a goto straight after a
     checkHive / ifFlag whose branches end in different places); put a goto in each branch instead
"""
import glob
import json
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.dirname(HERE)

# ---- field and robot (Pedro inches; red half x 0..72; garden wall y = 0, loading wall y = 144) ----
FIELD_W, FIELD = 72.0, 144.0
def _measured():
    """tools/planner/measured.js (python tools/shotlog.py --times --write): block times measured on the robot."""
    import json
    try:
        text = open(os.path.join(TOOLS, 'planner', 'measured.js'), encoding='utf-8').read()
        return json.loads(text[text.index('const M = ') + 10:text.index('};') + 1]) or {}
    except (OSError, ValueError):
        return {}


MEASURED = _measured()                             # a measured value replaces the built-in one (as field.js)
HIVE_SEE_WAIT_S = 0.3   # field.js: a check hive waits up to this long for a hive it can't see (worst case only)
HIVE_FAR_WAIT_S = 2.0   # field.js: a far check that sees no movement keeps looking, at most about this long (worst case only)
HIVE_RISE_WAIT_S = 2.5  # field.js: after a check that saw the hive coming up, the next shoot waits up to this long (worst case, up branch only)
SPINUP_S = MEASURED.get('spinupS') or 2.0          # field.js: no shot before the flywheel is up to speed (from START)
SHOOT_S = MEASURED.get('shootS') or 1.5            # field.js: one volley


def collect_time(b):                               # field.js collectTime()
    t = (b.get('timeoutMs') or 0) / 1000
    if not MEASURED.get('collectFullS'):
        return t
    r = MEASURED.get('collectFullRate')
    r = 1 if r is None else r
    return min(t, r * MEASURED['collectFullS'] + (1 - r) * t)


MAX_PATH_SPEED = 65.0                             # as the planner's time estimate (tools/planner/field.js):
DRIVE_ACCEL, DRIVE_DECEL, SETTLE_S = 40.0, 90.0, 0.1
LOADING = {'x1': 0, 'x2': 11, 'y1': 96, 'y2': 120}
LOADING_MID_Y = 108.0                              # halves: "right" y 96..108 (Park right), "left" y 108..120 (Park left)
FLOWERS = [                                        # flower housing centre and the heading that faces it squarely
    {'name': 'Left flower', 'x': 3.0, 'y': 48.0, 'square': 180.0},
    {'name': 'Top flower', 'x': 48.0, 'y': 141.0, 'square': 90.0},
]
TOOL_AHEAD_IN = 5.2        # the flower tool sticks out this far ahead of the frame (6.0 until 2026-12-24; the new tool is 20 mm shorter)
FLOWER_CONTACT_IN = 4.0    # a goto whose tool tip ends this close to a flower housing is a flower approach
SQUARE_TOL_DEG = 5.0       # F2: heading and last-stretch direction within this of square
SQUARE_STRETCH_IN = 2.0    # F2: the last this-many inches must be straight and square ("the last inch or so")
BACKOUT_MAX_IN = 15.0      # F4: a back-out goto is at most this long ...
BACKOUT_TOL_DEG = 30.0     # ... and heads within this of straight away from the flower
SOLID_GAP_IN = 1.0         # T1: frame or tool within this of a wall = the goto ends against something solid
OPEN_MARGIN_S = 0.3        # T2: an open goto's timeout should be at least expected + this
FIELD_HALF_X = 72.0       # the centre line (the red half is x 0..72)
BLUE_HALF = {'x1': FIELD_HALF_X, 'x2': FIELD_HALF_X + 1000, 'y1': -1000, 'y2': 1000}   # O2: past the centre line
GARDEN_MAX_Y = 72.0      # a pose below this is at the garden end (shots go into the garden-end goal)
HIVE_LEGS = {'x1': 47.27, 'x2': 47.27 + 2.4, 'y1': 52.5, 'y2': 91.5}   # planner OBSTACLES
GOALS = [(59.375, 55.5), (59.375, 88.5)]         # RED_GOAL_AUDIENCE / RED_GOAL_FAR (ShooterSubsystem); the nearer is aimed at
TURRET_ZERO_DEG = 180.0                            # at turret 0 the shooter faces straight backwards
TURRET_FLIP_DEG = 210.0                            # not shooting: flips once the aim is past 180 + TURRET_FLIP_MARGIN (30)
VIA_START_TOL_IN = 3.0                             # V1: starts this far apart count as different
TURRET_LIMIT_DEG = 260.0                           # shooting: soft limit (TURRET_MIN/MAX_RAD); past it the chassis must turn
NOTE_RULES = {'F3', 'H1', 'W1'}                              # reported for information only, never counted as a break
PARK_NAMES = re.compile(r'^(Park\b|Alliance Wall$|Corner$)')
# R1: drives where the turret flip is accepted (Mr Phil, 2026-12-25: it doesn't hurt there; keep the h -90 routes):
# (start point id, end point id).  The start is matched by position, within VIA_START_TOL_IN of the point.
R1_ALLOWED = [('p8', 'p4'), ('p19', 'p4')]   # Top flower -> Garden corner, Top flower Shot -> Garden corner
# K2: drives that may cross the other half of the loading zone on purpose (Mr Phil, 2026-12-27), same form
K2_ALLOWED = [('p22', 'p9')]   # PR (alliance wall) -> Park left, along the wall


def load_settings():
    s = {'robotLengthIn': 15, 'robotWidthIn': 12, 'robotClearanceIn': 1, 'robotCenterAheadIn': 1.5}
    try:
        with open(os.path.join(TOOLS, 'planner', 'settings.json')) as f:
            s.update(json.load(f))
    except OSError:
        pass
    return {'L': s['robotLengthIn'], 'W': s['robotWidthIn'], 'C': s['robotClearanceIn'], 'O': s['robotCenterAheadIn']}


def load_points():
    with open(os.path.join(TOOLS, 'planner', 'points.js')) as f:
        txt = f.read()
    txt = txt[txt.index('{'):txt.rindex('}') + 1]
    return {p['id']: p for p in json.loads(txt)['points']}


ROBOT = load_settings()
POINTS = load_points()


# ---- geometry (same as the planner) ----
def bezier(p0, end, via):
    P = [p0] + [(v['x'], v['y']) for v in (via or [])[:2]] + [end]
    pts = []
    for i in range(31):
        t = i / 30
        u = 1 - t
        if len(P) == 2:
            c = [u, t]
        elif len(P) == 3:
            c = [u * u, 2 * u * t, t * t]
        else:
            c = [u ** 3, 3 * u * u * t, 3 * u * t * t, t ** 3]
        pts.append((sum(k * q[0] for k, q in zip(c, P)), sum(k * q[1] for k, q in zip(c, P))))
    return pts


def top_speed(b):
    return min(b['maxSpeed'] if b.get('maxSpeed', 0) > 0 else MAX_PATH_SPEED, MAX_PATH_SPEED)


def drive_time(length, v):
    """field.js driveTime(): seconds for length inches from rest to rest at no more than v in/s."""
    if length < 0.5:
        return 0.0
    up, down = v * v / (2 * DRIVE_ACCEL), v * v / (2 * DRIVE_DECEL)
    if up + down <= length:
        return v / DRIVE_ACCEL + v / DRIVE_DECEL + (length - up - down) / v + SETTLE_S
    peak = math.sqrt(2 * length * DRIVE_ACCEL * DRIVE_DECEL / (DRIVE_ACCEL + DRIVE_DECEL))
    return peak / DRIVE_ACCEL + peak / DRIVE_DECEL + SETTLE_S


def plen(pts):
    return sum(math.dist(pts[i - 1], pts[i]) for i in range(1, len(pts)))


def wrap(d):
    return (d + 180) % 360 - 180


def robot_hits(x, y, h_rad, k, clearance=True):
    """Separating-axis test of the robot footprint against axis-aligned rectangle k (planner's robotHits)."""
    C = ROBOT['C'] if clearance else 0
    a, b = ROBOT['L'] / 2 + C, ROBOT['W'] / 2 + C
    c, s = math.cos(h_rad), math.sin(h_rad)
    x += ROBOT['O'] * c
    y += ROBOT['O'] * s
    hx, hy = (k['x2'] - k['x1']) / 2, (k['y2'] - k['y1']) / 2
    dx, dy = x - (k['x1'] + k['x2']) / 2, y - (k['y1'] + k['y2']) / 2
    if abs(dx) >= hx + a * abs(c) + b * abs(s): return False
    if abs(dy) >= hy + a * abs(s) + b * abs(c): return False
    if abs(dx * c + dy * s) >= a + hx * abs(c) + hy * abs(s): return False
    if abs(-dx * s + dy * c) >= b + hx * abs(s) + hy * abs(c): return False
    return True


def path_hits(pts, h0, h1, k):
    dh = wrap(h1 - h0)
    for i in range(1, len(pts)):
        (ax, ay), (bx, by) = pts[i - 1], pts[i]
        n = max(1, math.ceil(math.dist(pts[i - 1], pts[i])))
        for j in range(0 if i == 1 else 1, n + 1):
            f = j / n
            t = ((i - 1) + f) / (len(pts) - 1)
            if robot_hits(ax + (bx - ax) * f, ay + (by - ay) * f, math.radians(h0 + dh * t), k):
                return True
    return False


def ahead(x, y, h, d):
    return x + d * math.cos(math.radians(h)), y + d * math.sin(math.radians(h))


def tool_tip(x, y, h):
    return ahead(x, y, h, ROBOT['O'] + ROBOT['L'] / 2 + TOOL_AHEAD_IN)


def corners(x, y, h, tool):
    """Frame corners (no clearance), and the tool tip when the tool is down."""
    c, s = math.cos(math.radians(h)), math.sin(math.radians(h))
    out = []
    for f in (ROBOT['O'] + ROBOT['L'] / 2, ROBOT['O'] - ROBOT['L'] / 2):
        for sd in (ROBOT['W'] / 2, -ROBOT['W'] / 2):
            out.append((x + f * c - sd * s, y + f * s + sd * c))
    if tool:
        out.append(tool_tip(x, y, h))
    return out


def against_wall(x, y, h, tool):
    """Does the frame (or the tool, if down) end within SOLID_GAP_IN of a perimeter wall (x = 0, y = 0, y = 144)
    or a flower?"""
    for px, py in corners(x, y, h, tool):
        if px <= SOLID_GAP_IN or py <= SOLID_GAP_IN or py >= FIELD - SOLID_GAP_IN:
            return True
    return tool and flower_at(x, y, h) is not None


def turret_want(x, y, h):
    """Turret angle (deg, -180..180) that aims at the nearer goal from pose x, y, h."""
    gx, gy = min(GOALS, key=lambda g: math.dist(g, (x, y)))
    return wrap(math.degrees(math.atan2(gy - y, gx - x)) - h - TURRET_ZERO_DEG)


def flower_at(x, y, h):
    tx, ty = tool_tip(x, y, h)
    for fl in FLOWERS:
        if math.dist((tx, ty), (fl['x'], fl['y'])) <= FLOWER_CONTACT_IN:
            return fl
    return None


def last_stretch_dir(pts, stretch):
    """Direction (deg) from the point `stretch` inches back along the path to the end, and whether that stretch
    is straight (every sample within 0.5 in of the chord)."""
    acc, i = 0.0, len(pts) - 1
    while i > 0 and acc < stretch:
        acc += math.dist(pts[i - 1], pts[i])
        i -= 1
    seg = pts[i:]
    (x0, y0), (x1, y1) = seg[0], seg[-1]
    L = math.dist(seg[0], seg[-1])
    if L < 1e-6:
        return None, True, acc
    straight = all(abs((x1 - x0) * (y0 - py) - (x0 - px) * (y1 - y0)) / L <= 0.5 for px, py in seg)
    return math.degrees(math.atan2(y1 - y0, x1 - x0)), straight, acc


# ---- walking every run through a plan ----
def r1_allowed(x0, y0, b, allowed=None):
    """R1_ALLOWED (or another list of the same form): this goto, from (x0, y0), is a drive where the break is accepted."""
    for start, end in (R1_ALLOWED if allowed is None else allowed):
        p = POINTS.get(start)
        if p and b.get('pointId') == end and math.dist((x0, y0), (p['x'], p['y'])) <= VIA_START_TOL_IN:
            return True
    return False


def under_hive(pts):
    """The path (its centre line) goes under the hive: between the hive legs and the centre line, along the hive.
    R1 skips these gotos (Mr Phil, 2026-12-27: the turret flips there whatever the route)."""
    return any(HIVE_LEGS['x1'] < px <= FIELD_HALF_X and HIVE_LEGS['y1'] < py < HIVE_LEGS['y2'] for px, py in pts)


def pname(b):
    if b.get('pointId') in POINTS:
        return POINTS[b['pointId']]['name']
    return b.get('point') or f"({b.get('x')}, {b.get('y')})"


def here_name(x, y):
    """The named point at (x, y) (within 3 in), else the numbers."""
    p = min(POINTS.values(), key=lambda q: math.dist((q['x'], q['y']), (x, y)))
    return p['name'] if math.dist((p['x'], p['y']), (x, y)) < 3 else f"({x:g}, {y:g})"


def flatten_runs(blocks):
    """Every run through the plan: a list of (labels, events).  Events: ('goto', block, in_parallel_with_shoot),
    ('shoot', block, in_parallel_with_goto), ('collect', b), ('prune', b), ('flower', b), ('check', n),
    ('waitHiveUp', b).  A parallel's children are walked in order (motion and its sequences happen together)."""
    counter = [0]

    def walk(lst, state):
        # state: list of (labels, events, flags); returns the same after the list
        for b in lst:
            state = one(b, state)
        return state

    def has(b, t):
        if b.get('type') == t:
            return True
        return any(has(c, t) for k in ('blocks', 'ifUp', 'ifTipped', 'ifSet', 'ifNotSet') for c in b.get(k, []))

    def one(b, state, par_shoot=False, par_goto=False, leg=None):
        t = b['type']
        if t == 'goto':
            return [(l, ev + [('goto', b, par_shoot, leg)], f) for l, ev, f in state]
        if t == 'path':   # legs of one continuous path: leg = (path id, index, count), timeouts judged together
            legs = b.get('blocks', [])
            for i, k in enumerate(legs):
                state = one(k, state, par_shoot, par_goto, (id(b), i, len(legs)))
            return state
        if t == 'shoot':
            return [(l, ev + [('shoot', b, par_goto)], f) for l, ev, f in state]
        if t in ('collect', 'prune', 'flower', 'waitHiveUp', 'waitHiveDown', 'jiggle', 'wait'):
            return [(l, ev + [(t, b)], f) for l, ev, f in state]
        if t == 'setFlag':
            return [(l, ev, f | {b.get('flag', '').strip()}) for l, ev, f in state]
        if t == 'sequence':
            return walk(b.get('blocks', []), state)
        if t == 'parallel':
            kids = b.get('blocks', [])
            ps = any(has(k, 'shoot') for k in kids)
            pg = any(has(k, 'goto') for k in kids)
            for i, k in enumerate(kids):
                state = [(l, ev + [('par', 'start' if i == 0 else 'next')], f) for l, ev, f in state]
                if k['type'] == 'sequence':
                    sub = state
                    for kk in k.get('blocks', []):
                        sub = one(kk, sub, ps and not has(k, 'shoot'), pg and not has(k, 'goto'))
                    state = sub
                else:
                    state = one(k, state, ps and k['type'] in ('goto', 'path'), pg and k['type'] == 'shoot')
            return [(l, ev + [('par', 'end')], f) for l, ev, f in state] if kids else state
        if t == 'checkHive':
            counter[0] += 1
            n = counter[0]
            rem = (b.get('remember') or '').strip()
            partner = b.get('notSeen') == 'up'   # after a wait for the partner's tip: tipped, the next shoot waits for the other side
            wait = 0.0 if b.get('notSeen') == 'up' else HIVE_FAR_WAIT_S if b.get('far') else HIVE_SEE_WAIT_S
            out = []
            for l, ev, f in state:
                out += walk(b.get('ifUp', []), [(l + [f'check#{n} up'], ev + [('check', n, wait + (0.0 if partner else HIVE_RISE_WAIT_S))], f)])
                out += walk(b.get('ifTipped', []), [(l + [f'check#{n} tipped'], ev + [('check', n, wait + (HIVE_RISE_WAIT_S if partner else 0.0))], f | ({rem} if rem else set()))])
            return out
        if t == 'ifFlag':
            fl = (b.get('flag') or '').strip()
            out = []
            for l, ev, f in state:
                out += walk(b.get('ifSet' if fl in f else 'ifNotSet', []), [(l, ev, f)])
            return out
        return state

    return [(l, ev) for l, ev, _ in walk(blocks, [([], [], frozenset())])]


def check_plan(path):
    with open(path) as f:
        plan = json.load(f)
    name = plan.get('name') or os.path.splitext(os.path.basename(path))[0]
    breaks = {}   # (rule, message) -> set of branch labels

    def add(rule, msg, labels):
        breaks.setdefault((rule, msg), set()).add(', '.join(labels) or 'main')

    playoff = name.startswith('P-') or 'playoff' in name.lower()

    times = []                # (expected, worst, labels) per run
    sp = plan['startPose']
    runs = flatten_runs(plan['blocks'])
    parks_all = {}
    via_starts = {}           # V1: id(goto with vias) -> (block, [(x, y, labels)])
    for labels, events in runs:
        x, y, h = sp['x'], sp['y'], sp.get('headingDeg', 0)
        flower = 'up'             # every opmode inits the flower UP
        harvested = {}            # H2: pollen location -> times collected this run
        tur = turret_want(x, y, h)
        t_exp = t_worst = 0.0
        par_stack = []            # [t0, w0, max t, max w] for each open parallel   # turret angle, continuous like ShooterSubsystem.updateTurretTarget()
        gotos = []                # (block, pts, x0, y0, h0)
        path_acc = {}             # path id -> [expected s, timeout s] so far
        path_len = {}             # path id -> the estimate's running totals
        collected_unshot = False
        last_collect = None       # S2: where the last collect since the last shoot was
        garden_shot_unchecked = None
        pending_flower = None     # after a flower approach: {'fl', 'heading', 'jiggled', 'collected', 'done'}
        for ev in events:
            kind = ev[0]
            b0 = ev[1] if len(ev) > 1 and isinstance(ev[1], dict) else {}
            if kind == 'par':
                if ev[1] == 'start':
                    par_stack.append([t_exp, t_worst, t_exp, t_worst])
                else:
                    top = par_stack[-1]
                    top[2], top[3] = max(top[2], t_exp), max(top[3], t_worst)
                    if ev[1] == 'next':
                        t_exp, t_worst = top[0], top[1]
                    else:
                        t_exp, t_worst = top[2], top[3]
                        par_stack.pop()
                continue
            dur = {'shoot': lambda: max(SHOOT_S, (b0.get('minShootTimeMs') or 0) / 1000),
                   'collect': lambda: collect_time(b0),
                   'prune': lambda: (b0.get('ms') or 0) / 1000,
                   'jiggle': lambda: (b0.get('ms') or 0) / 1000,
                   'wait': lambda: (b0.get('ms') or 0) / 1000,
                   'waitHiveUp': lambda: (b0.get('timeoutMs') or 0) / 1000,
                   'waitHiveDown': lambda: (b0.get('timeoutMs') or 0) / 1000,
                   'flower': lambda: 0.2}.get(kind)
            if dur:
                d = dur()
                if kind == 'shoot':
                    d += max(0.0, SPINUP_S - t_exp)
                t_exp += d
                t_worst += d
            if kind == 'check':
                t_worst += ev[2]
            if kind == 'goto':
                b = ev[1]
                nx, ny, nh = b.get('x', x), b.get('y', y), b.get('headingDeg', h)
                pts = bezier((x, y), (nx, ny), b.get('via'))
                L = plen(pts)
                if ev[3]:   # a path is one move: this leg adds what it makes the whole move longer
                    run = path_len.setdefault(ev[3][0], [0.0, 0.0, 0.0])   # length, length / speed, time so far
                    run[0] += L
                    run[1] += L / top_speed(b)
                    so_far = drive_time(run[0], run[0] / run[1]) if run[1] else 0.0
                    exp_s, run[2] = so_far - run[2], so_far
                else:
                    exp_s = drive_time(L, top_speed(b))
                to_s = (b.get('timeoutMs') or 0) / 1000
                t_exp += min(exp_s, to_s) if to_s > 0 else exp_s
                t_worst += max(exp_s, to_s)
                gn = pname(b)
                # F4: the first motion after a flower collect
                if pending_flower and pending_flower['collected'] and not pending_flower['done']:
                    away = (pending_flower['heading'] + 180) % 360
                    d = math.degrees(math.atan2(ny - y, nx - x))
                    if not (L <= BACKOUT_MAX_IN and abs(wrap(d - away)) <= BACKOUT_TOL_DEG and not b.get('via')):
                        add('F4', f"after collecting at {pending_flower['fl']['name']} the robot drives {L:.0f} in to {gn} "
                                  f"without first backing out and stopping (prune, or a short straight goto away)", labels)
                    pending_flower['done'] = True
                # F1 / F2: a flower approach
                fl = flower_at(nx, ny, nh)
                if fl:
                    if flower != 'down':
                        add('F1', f"goto {gn} reaches {fl['name']} with the flower tool {flower or 'not set'} (put it down before the approach)", labels)
                    hd = abs(wrap(nh - fl['square']))
                    d, straight, got = last_stretch_dir(pts, SQUARE_STRETCH_IN)
                    if hd > SQUARE_TOL_DEG:
                        add('F2', f"goto {gn}: ends {hd:.0f} deg off square to the wall at {fl['name']}", labels)
                    if got < SQUARE_STRETCH_IN - 0.5:
                        add('F2', f"goto {gn}: only {got:.1f} in of travel into {fl['name']} (want a straight last {SQUARE_STRETCH_IN:.0f} in)", labels)
                    elif d is not None and (not straight or abs(wrap(d - fl['square'])) > SQUARE_TOL_DEG):
                        add('F2', f"goto {gn}: last {SQUARE_STRETCH_IN:.0f} in into {fl['name']} is "
                                  f"{'curved' if not straight else 'straight'}, {abs(wrap(d - fl['square'])):.0f} deg off square", labels)
                    pending_flower = {'fl': fl, 'heading': fl['square'], 'jiggled': False, 'collected': False, 'done': False}
                # T1 / T2: timeouts (a path's legs are judged together, by where the last leg ends)
                leg = ev[3]
                what = f"goto {gn}"
                if leg:
                    acc = path_acc.setdefault(leg[0], [0.0, 0.0])
                    acc[0] += exp_s
                    acc[1] += to_s
                    exp_s, to_s = acc
                    what = f"path ending at {gn} ({leg[2]} legs)"
                if not leg or leg[1] == leg[2] - 1:
                    if against_wall(nx, ny, nh, flower == 'down') and not b.get('untilStopped'):
                        add('T1', f"{what} ends against a wall or flower but has no untilStopped (it would run to its timeout)", labels)
                    if to_s < exp_s + OPEN_MARGIN_S - 0.05:
                        add('T2', f"{what}: timeout {to_s:.1f} s is short for about {exp_s:.1f} s expected", labels)
                if path_hits(pts, h, nh, HIVE_LEGS):
                    add('O1', f"goto {gn}: the robot footprint touches the hive legs", labels)
                if path_hits(pts, h, nh, BLUE_HALF):
                    add('O2', f"goto {gn}: the robot footprint crosses the centre line onto the blue half", labels)
                # R1: follow the turret along the goto (heading turning the short way, as Pedro's linear)
                dh = wrap(nh - h)
                peak, limit = tur, (TURRET_LIMIT_DEG if ev[2] else TURRET_FLIP_DEG)
                for i, (sx, sy) in enumerate(pts):
                    want = turret_want(sx, sy, h + dh * i / (len(pts) - 1))
                    tur = tur + wrap(want - tur)          # the copy nearest the last target
                    if abs(tur) > abs(peak):
                        peak = tur
                    if abs(tur) > limit:
                        if ev[2]:
                            tur = math.copysign(limit, tur)
                        else:
                            tur = want                    # the flip: the same aim from within +-180
                if abs(peak) > limit and not r1_allowed(x, y, b) and not under_hive(pts):
                    turn = 'CCW (+)' if dh > 0 else 'CW (-)'
                    add('R1', f"goto {gn}: the turret reaches {peak:+.0f} deg ({'soft limit' if ev[2] else 'flip'} at +-{limit:.0f}) "
                              f"while the robot turns {abs(dh):.0f} deg {turn} from h{h:g} to h{nh:g}: turn the other way "
                              f"(split it into path legs with an in-between heading)", labels)
                # S1
                if ev[2]:
                    add('S1', f"goto {gn} runs in a parallel with a shoot: the shoot's aim hold may pin the robot until the volley ends (CLAUDE.md open idea)", labels)
                # H1: leaving the garden end after an unchecked garden-end shot
                if garden_shot_unchecked and ny >= GARDEN_MAX_Y:
                    add('H1', f"first-tip shot at {garden_shot_unchecked} is not followed by a tip check before driving to {gn}", labels)
                    garden_shot_unchecked = None
                if b.get('via'):
                    via_starts.setdefault(id(b), (b, []))[1].append((x, y, ', '.join(labels) or 'main'))
                gotos.append((b, pts, x, y, h))
                x, y, h = nx, ny, nh
            elif kind == 'shoot':
                min_ms = ev[1].get('minShootTimeMs') or 0
                # (2026-12-15: the first shot AT the Top flower, before its collect, has the minimum time: it gives the flower
                # time to dump into the intake, which only runs once a ball has been shot)
                if min_ms > 0 and last_collect != 'Top flower' and math.dist((x, y), (48.0, 129.8)) > 12:
                    add('S2', f"shoot at {here_name(x, y)} has minShootTimeMs {min_ms:g} but doesn't follow a Top flower collect (use a plain shoot)", labels)
                # F4 exception (2026-12-26, Mr Phil): the Top flower double shoot has no prune, its second volley is fired
                # at the flower straight after the collect
                if last_collect == 'Top flower' and pending_flower and pending_flower['collected'] and math.dist((x, y), (48.0, 129.8)) < 3:
                    pending_flower['done'] = True
                last_collect = None
                if y < GARDEN_MAX_Y:
                    garden_shot_unchecked = f"({x:g}, {y:g})"
                    for pid, p in POINTS.items():
                        if abs(p['x'] - x) < 0.01 and abs(p['y'] - y) < 0.01:
                            garden_shot_unchecked = p['name']
                collected_unshot = False
            elif kind == 'check':
                garden_shot_unchecked = None
            elif kind == 'flower':
                flower = ev[1].get('position')
            elif kind == 'collect':
                collected_unshot = True
                here = min(POINTS.values(), key=lambda p: math.dist((p['x'], p['y']), (x, y)))
                loc = here['name'] if math.dist((here['x'], here['y']), (x, y)) < 3 else f"({x:g}, {y:g})"
                harvested[loc] = harvested.get(loc, 0) + 1
                last_collect = loc
                if sp['y'] > 96 and any(math.dist((POINTS[i]['x'], POINTS[i]['y']), (x, y)) < 3 for i in ('p32', 'p34', 'p36') if i in POINTS):
                    add('H3', f"collects at {loc} on a loading-end start (the partner shoots its preload at the garden side first)", labels)
                if harvested[loc] == 2:
                    add('H2', f"collects at {loc} a second time (each location only once a run)", labels)
                if pending_flower and not pending_flower['collected']:
                    pending_flower['collected'] = True
                    if (ev[1].get('jiggleMs') or 0) > 0:
                        add('F3', f"collect at {pending_flower['fl']['name']} still has a jiggle ({ev[1]['jiggleMs']} ms): the new flower tool shouldn't need it", labels)
            elif kind == 'prune':
                if pending_flower and pending_flower['collected']:
                    pending_flower['done'] = True
            elif kind in ('waitHiveUp', 'waitHiveDown'):
                if not (ev[1].get('timeoutMs') or 0) > 0:
                    add('W1', f"wait for {'up' if kind == 'waitHiveUp' else 'down'} has no timeout: if the partner never tips, the auto stops here", labels)
        times.append((t_exp, t_worst, labels))
        if t_exp > 30:
            add('T3', f"expected {t_exp:.1f} s: over the 30 s auto", labels)
        if garden_shot_unchecked:
            add('H1', f"first-tip shot at {garden_shot_unchecked} is never followed by a tip check", labels)
        if collected_unshot:
            add('B1', f"ends carrying pollen (collected after the last shot){' - a bug in a playoff auto' if playoff else ' (acceptable in a qualifier only if time ran out)'}", labels)
        # parks
        last = gotos[-1][0] if gotos else None
        lname = pname(last) if last else None
        if last is not None and PARK_NAMES.match(lname or ''):
            parks_all.setdefault(lname, set()).add(', '.join(labels) or 'main')
            # K2: the half of the loading zone this run parks in, and the other half
            px, py, ph = last.get('x'), last.get('y'), last.get('headingDeg', 0)
            lo = dict(LOADING, y2=LOADING_MID_Y)
            hi = dict(LOADING, y1=LOADING_MID_Y)
            in_lo = robot_hits(px, py, math.radians(ph), lo, clearance=False)
            in_hi = robot_hits(px, py, math.radians(ph), hi, clearance=False)
            near = robot_hits(px, py, math.radians(ph), dict(LOADING, x2=LOADING['x2'] + 6), clearance=False)
            if near and in_lo and in_hi:
                add('K2', f"park at {lname} straddles both halves of the loading zone", labels)
            elif near:
                other = hi if py < LOADING_MID_Y else lo
                oname = 'left (y 108-120)' if other is hi else 'right (y 96-108)'
                for b, pts, x0, y0, h0 in gotos:
                    if path_hits(pts, h0, b.get('headingDeg', h0), other) and not r1_allowed(x0, y0, b, K2_ALLOWED):
                        add('K2', f"parks at {lname} but goto {pname(b)} crosses the other ({oname}) half of the loading zone", labels)
        elif not playoff:   # a qualifier parks on every run (Swarm ranking point); a playoff needn't
            add('K1', f"no park on this run (ends at {lname or 'the start'})", labels)
    for b, starts in via_starts.values():
        groups = []           # distinct start places: [x, y, set of labels]
        for x0, y0, lab in starts:
            g = next((g for g in groups if math.dist((g[0], g[1]), (x0, y0)) <= VIA_START_TOL_IN), None)
            if g:
                g[2].add(lab)
            else:
                groups.append([x0, y0, {lab}])
        if len(groups) > 1:
            add('V1', f"goto {pname(b)} has via points but starts from {len(groups)} places ("
                      + '; '.join(f"{here_name(g[0], g[1])} on [{' | '.join(sorted(g[2]))}]" for g in groups)
                      + "): the vias shape the path differently from each; put a goto in each branch", [])
    if len(parks_all) > 1:
        add('K1', "parks at different points: " + '; '.join(f"{k} on [{' | '.join(sorted(v))}]" for k, v in parks_all.items()), [])
    return name, len(runs), breaks, times


def main(argv):
    brief = '--brief' in argv
    files = [a for a in argv if not a.startswith('--')] or sorted(glob.glob(os.path.join(TOOLS, 'plans', '*.json')))
    total = 0
    for f in files:
        name, nruns, breaks, times = check_plan(f)
        te = [t for t, _, _ in times]
        tw = [w for _, w, _ in times]
        print(f"== {name}  ({nruns} run{'s' if nruns != 1 else ''}; expected {min(te):.1f}-{max(te):.1f} s, worst {max(tw):.1f} s)")
        if '--times' in argv:
            for t, w, l in times:
                print(f"   {t:5.1f} s (worst {w:5.1f})  {', '.join(l) or 'main'}")
        real = {k: v for k, v in breaks.items() if k[0] not in NOTE_RULES}
        notes = {k: v for k, v in breaks.items() if k[0] in NOTE_RULES}
        if not real:
            print("   ok")
        shown = sorted(real.items()) + ([] if '--no-notes' in argv else sorted(notes.items()))
        for (rule, msg), labels in shown:
            total += rule not in NOTE_RULES
            if rule in NOTE_RULES:
                rule = f"{rule} (note)"
            if brief or labels == {'main'}:
                print(f"   {rule} {msg}")
            else:
                print(f"   {rule} {msg}\n        on: {' / '.join(sorted(labels))}")
    print(f"\n{total} break(s) in {len(files)} plan(s)  (notes are not breaks; --no-notes hides them)")


if __name__ == '__main__':
    main(sys.argv[1:])
