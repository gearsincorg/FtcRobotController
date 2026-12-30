#!/usr/bin/env python3
"""Shooter calibration from side-on slow-motion video: ball flights -> physics model -> starting SHOT_TABLE.

A session is a folder BiobuzzLogs/shot_video/<name>/ holding session.json (what was filmed) and what the steps
below write.  The clips themselves stay where they are (they are big; don't commit them).

  1. python tools/shotvideo.py new NAME --clips FOLDER [--cal-from "2026-12-30 14:00"] [--goal AUDIENCE]
        Makes session.json: every clip in FOLDER in name order.  --cal-from pairs them, in order, with the
        shots saved in tools/shooter_cal.csv from that time on (best AND comp rows: wheel speed, hood, volts, pose), and
        refuses if the counts differ.  Without it, type speed / hood into session.json by hand.
  2. python tools/shotvideo.py mark NAME [--clip N]
        Click the landmarks in the picture (left click = this one, S = can't see it, U = undo, Esc = stop
        without saving), then it solves where the camera was.  One marking serves every clip while the tripod
        doesn't move; if it moved before clip N, --clip N marks again from that clip on.
  3. python tools/shotvideo.py track NAME      finds the ball in every clip -> tracks.csv, track_<clip>.jpg (LOOK
                                               at these: the dots must be on the ball's flight and nothing else)
  4. python tools/shotvideo.py fit NAME        fits the flights and the shooter -> shots.csv, model.json, fit.png
  5. python tools/shotvideo.py table NAME [--like OLD]
        Works out wheel speed, hood and flight time for each distance and compares them with the current SHOT_TABLE.
        --like OLD (the session of the shooter the current table was tuned on): copy that shooter's flights, so
        the field-tested table carries over.  Prints only; nothing in the robot code is changed.
     python tools/shotvideo.py selftest        checks all of the maths on made-up video with known answers

Landmarks (session.json "landmarks") are things in the picture whose position is known, as [x, y, z] in inches:
at least 4, not all in one line, spread over the picture.  `new` fills in field ones (Pedro x, y; z up from
the tiles).  Off the field use any axes with z up, e.g. a marked stick, and set "robot" and "goal" in the same axes.

Model: every ball has its own launch (position, speed, angle, direction).  Gravity is fixed; one air drag is
shared by all balls (it takes up most of what backspin does too; --spin fits a separate lift, but on the 8 balls of
2026-12-29 that came out backwards, so it is off by default).  Launch speed is then a straight line in wheel speed, launch angle one in hood angle.
Angles are degrees from HORIZONTAL, as the hood's are since 2026-12-30.  Units: inches, seconds, except the
flywheel: "wheel_mps" is the speed of the wheel's surface in m/s (not the ball's; launch speed is the ball's, in in/s).
A session.json from before that has "rpm" and "hood" (degrees from vertical); they are converted when read, for the
wheel in its "wheel_mm" (50 if missing).  A model.json from before that is refused: run fit again.
"""
import argparse
import csv
import json
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares

sys.path.insert(0, str(Path(__file__).resolve().parent))
import datarepo                                                     # noqa: E402
import shotcal                                                      # noqa: E402

G = 386.1                       # in/s^2
H = 1 / 240                     # integration step (s)
GOALS = {"AUDIENCE": [59.375, 55.5], "FAR": [59.375, 88.5]}         # RED_GOAL_* in ShooterSubsystem
# Hive opening, from the 2026-12-29 clips: lower lip height, and how far in front of the goal position it is
# (straight on).  The ball's centre must be above LIP_Z + its radius there.
LIP_Z, LIP_AHEAD = 53.0, 4.0
FIELD_LANDMARKS = [             # Pedro coordinates; mark the ones the camera sees
    ("wall corner x144 y0, top", [144, 0, 12]), ("wall corner x144 y0, tile", [144, 0, 0]),
    ("wall corner x0 y144, top", [0, 144, 12]), ("wall corner x0 y144, tile", [0, 144, 0]),
    ("wall corner x144 y144, top", [144, 144, 12]), ("wall corner x144 y144, tile", [144, 144, 0]),
    ("wall corner x0 y0, top", [0, 0, 12]), ("wall corner x0 y0, tile", [0, 0, 0]),
    ("hive foot x47 y91.5 (loading end), floor", [47.27, 91.5, 0]),
    ("hive foot x97 y91.5 (loading end), floor", [96.7, 91.5, 0]),
    ("hive foot x47 y52.5 (garden end), floor", [47.27, 52.5, 0]),
    ("hive foot x97 y52.5 (garden end), floor", [96.7, 52.5, 0]),
]
# Loose starting guesses, only felt when the clips can't settle a value: drag from the 2026-12-29 fit.
KD_GUESS, KD_SD, KL_SD = 1.9e-3, 1.0e-3, 0.5e-3
UNITS = "wheel m/s, deg from horizontal"              # in model.json, so an older model isn't misread


def fail(msg):
    sys.exit("shotvideo: " + msg)


# == Session file ==============================================================================================

def folder(name):
    return Path(name) if Path(name).is_dir() else datarepo.data_dir("shot_video") / name


def load(name):
    d = folder(name)
    f = d / "session.json"
    if not f.exists():
        fail(f"{f} not found (make it with: shotvideo.py new {name} --clips FOLDER)")
    s = json.loads(f.read_text(encoding="utf-8"))
    for c in s["clips"]:                        # old units -> new
        for shot in c["shots"]:
            rpm, hood = shot.pop("rpm", None), shot.pop("hood", None)
            if rpm is not None:
                shot.setdefault("wheel_mps", round(shotcal.rpm_to_mps(rpm, s.get("wheel_mm", 50)), 3))
            if hood is not None:
                shot.setdefault("hood_horiz", round(90 - hood, 2))
    return d, s


def save(d, s):
    (d / "session.json").write_text(json.dumps(s, indent=1), encoding="utf-8")


def setting(s, i, key, default=None):
    """A value for clip i: its own if it has one, else the session's."""
    v = s["clips"][i].get(key, s.get(key))
    return default if v is None else v


def cmd_new(a):
    clips = sorted(p for p in Path(a.clips).iterdir() if p.suffix.lower() in (".mov", ".mp4", ".avi", ".m4v"))
    if not clips:
        fail(f"no video clips in {a.clips}")
    d = datarepo.data_dir("shot_video") / a.name
    if (d / "session.json").exists():
        fail(f"{d / 'session.json'} is already there; pick another name")
    out = [{"file": str(c.resolve()), "shots": [{"wheel_mps": None, "hood_horiz": None, "result": ""}]} for c in clips]
    if a.cal_from:
        with open(a.cal_csv, newline="", encoding="utf-8") as f:
            rows = [r for r in csv.DictReader(f, fieldnames=shotcal.COLUMNS)
                    if r["time"] != "time" and r["time"] >= a.cal_from]
        if len(rows) != len(clips):
            fail(f"{len(clips)} clips but {len(rows)} saved shots from {a.cal_from} on: each clip needs its own "
                 "saved shot.  Take out the extra clip (or CSV copy row), or leave --cal-from off and type them in.")
        for c, r in zip(out, rows):
            c["robot"], c["goal"] = [float(r["x"]), float(r["y"])], GOALS[r["goal"].strip()]
            speed, hood, measured = shotcal.shot_units(r, a.cal_csv)
            c["shots"] = [{"wheel_mps": round(measured or speed, 3), "hood_horiz": hood,
                           "volts": float(r["volts"]) if r["volts"] else None, "saved": r["time"],
                           "result": "scored" if r["kind"] != "comp" else "comp"}]
            print(f"  {Path(c['file']).name}  <-  {r['time']}  {c['shots'][0]['wheel_mps']:.2f} m/s  hood {hood:.1f}")
    d.mkdir(parents=True, exist_ok=True)
    save(d, {"fps": None, "ball_d": 2.8, "release_z": 20.0, "robot": None, "goal": GOALS[a.goal],
             "camera": {"height": None, "focal_px": None},
             "landmarks": [{"name": n, "xyz": p} for n, p in FIELD_LANDMARKS], "clips": out})
    print(f"Wrote {d / 'session.json'} ({len(clips)} clips).  Next: shotvideo.py mark {a.name}")


# == Camera ====================================================================================================

def rmat(v):
    return cv2.Rodrigues(np.asarray(v, float).reshape(3, 1))[0]


def project(X, cam):
    q = (np.asarray(X, float) - cam["pos"]) @ rmat(cam["rot"]).T
    return np.c_[cam["cx"] + cam["f"] * q[:, 0] / q[:, 2], cam["cy"] + cam["f"] * q[:, 1] / q[:, 2]]


def solve_camera(xyz, px, size, height=None, focal=None):
    """Where the camera was and its focal length (pixels), from landmarks.  Returns (camera, pixel errors)."""
    xyz, px = np.asarray(xyz, float), np.asarray(px, float)
    if len(xyz) < 4:
        fail(f"only {len(xyz)} landmarks marked, need at least 4")
    cx, cy = size[0] / 2, size[1] / 2
    best = None

    def res(p):
        cam = {"f": np.exp(p[0]), "rot": p[1:4], "pos": p[4:7], "cx": cx, "cy": cy}
        r = [((project(xyz, cam) - px) / 3).ravel()]            # clicks are good to about 3 px
        r.append([(p[6] - height) / 0.7 if height else 0, (p[0] - np.log(focal)) / .01 if focal else 0])
        return np.concatenate(r)
    for f in ([focal] if focal else np.geomspace(.45, 2.5, 7) * size[0]):
        K = np.array([[f, 0, cx], [0, f, cy], [0, 0, 1.]])
        try:
            sols = cv2.solvePnPGeneric(xyz.reshape(-1, 1, 3), px.reshape(-1, 1, 2), K, None, flags=cv2.SOLVEPNP_SQPNP)
        except cv2.error:
            continue
        for rv, tv in zip(sols[1], sols[2]):
            p0 = np.r_[np.log(f), rv.ravel(), -rmat(rv).T @ tv.ravel()]
            q = least_squares(res, p0, loss="soft_l1", x_scale="jac", max_nfev=200)
            depth = (xyz - q.x[4:7]) @ rmat(q.x[1:4]).T
            if (depth[:, 2] > 0).all() and q.x[6] > 0 and (best is None or q.cost < best.cost):
                best = q
    if best is None:
        fail("could not work out the camera position from these landmarks: check their coordinates and clicks")
    p = best.x
    cam = {"f": float(np.exp(p[0])), "rot": p[1:4].tolist(), "pos": p[4:7].tolist(), "cx": cx, "cy": cy}
    return cam, project(xyz, cam) - px


def camera_for(s, i):
    """Camera for clip i: the last marking at or before it."""
    for j in range(i, -1, -1):
        m = s["clips"][j].get("marks")
        if m:
            seen = [(l["xyz"], m["px"][l["name"]]) for l in setting(s, j, "landmarks") if l["name"] in m["px"]]
            c = setting(s, j, "camera", {})
            return solve_camera([x for x, _ in seen], [u for _, u in seen], m["size"], c.get("height"),
                                c.get("focal_px")) + ([l for l in m["px"]], j)
    fail("no landmarks marked yet: run shotvideo.py mark")


def background(path, n=41):
    """(median picture without the ball, frames, fps, size)."""
    v = cv2.VideoCapture(str(path))
    total = int(v.get(cv2.CAP_PROP_FRAME_COUNT))
    if not v.isOpened() or total < 5:
        fail(f"can't read {path}")
    want, ims = set(np.linspace(0, total - 1, n).astype(int).tolist()), []
    for k in range(total):                      # sequential: seeking is slow and inexact in phone video
        if not v.grab():
            break
        if k in want:
            ims.append(v.retrieve()[1])
    return np.median(np.array(ims), axis=0).astype(np.uint8), total, v.get(cv2.CAP_PROP_FPS), ims[0].shape[1::-1]


def cmd_mark(a):
    d, s = load(a.name)
    i = a.clip - 1
    if not 0 <= i < len(s["clips"]):
        fail(f"--clip is 1 to {len(s['clips'])}")
    med, _, _, size = background(s["clips"][i]["file"])
    names = [l["name"] for l in setting(s, i, "landmarks")]
    scale = min(1.0, 1500 / size[0], 800 / size[1])
    px, k, mouse, click = {}, 0, [0, 0], []

    def on_mouse(ev, x, y, *_):
        mouse[:] = [x / scale, y / scale]
        if ev == cv2.EVENT_LBUTTONDOWN:
            click.append(list(mouse))
    cv2.namedWindow("mark")
    cv2.setMouseCallback("mark", on_mouse)
    while k < len(names):
        im = cv2.resize(med, None, fx=scale, fy=scale)
        for u in px.values():
            if u:
                cv2.drawMarker(im, tuple(int(q * scale) for q in u), (0, 0, 255), cv2.MARKER_CROSS, 16, 1)
        zoom = cv2.resize(cv2.getRectSubPix(med, (40, 40), tuple(mouse)), (240, 240), interpolation=cv2.INTER_NEAREST)
        cv2.drawMarker(zoom, (120, 120), (0, 0, 255), cv2.MARKER_CROSS, 240, 1)
        zx = 0 if mouse[0] > size[0] / 2 else im.shape[1] - 240
        im[-240:, zx:zx + 240] = zoom
        cv2.rectangle(im, (0, 0), (im.shape[1], 30), (0, 0, 0), -1)
        cv2.putText(im, f"{k + 1}/{len(names)}  {names[k]}   [click]  S = not seen  U = undo  Esc = quit", (8, 21),
                    0, .6, (0, 255, 255), 1, cv2.LINE_AA)
        cv2.imshow("mark", im)
        key = cv2.waitKey(20) & 0xFF
        if key == 27 or cv2.getWindowProperty("mark", cv2.WND_PROP_VISIBLE) < 1:
            fail("stopped, nothing saved")
        if key in (ord("s"), ord("S")):
            px[names[k]] = None
            k += 1
        elif key in (ord("u"), ord("U")) and k:
            k -= 1
            px.pop(names[k], None)
        elif click:
            px[names[k]] = click.pop()
            k += 1
        click.clear()
    cv2.destroyAllWindows()
    s["clips"][i]["marks"] = {"size": list(size), "px": {n: u for n, u in px.items() if u}}
    save(d, s)
    print_camera(s, i)


def print_camera(s, i):
    cam, err, names, j = camera_for(s, i)
    print(f"Camera at x {cam['pos'][0]:.1f}, y {cam['pos'][1]:.1f}, height {cam['pos'][2]:.1f} in "
          f"(marked on clip {j + 1}, focal length {cam['f']:.0f} px).  Check that against a tape measure.")
    for n, e in zip(names, err):
        print(f"   {n:<44} off by {np.hypot(*e):5.1f} px{'   <-- check this one' if np.hypot(*e) > 8 else ''}")


# == Tracking ==================================================================================================

def detections(path, med, hue=(14, 38)):
    """Yellow blobs that aren't in the background: rows of frame, x, y, area."""
    v, out, k = cv2.VideoCapture(str(path)), [], 0
    least = 25 * (med.shape[1] / 1280) ** 2
    kernel = np.ones((3, 3), np.uint8)
    while True:
        ok, im = v.read()
        if not ok:
            break
        b, g, r = cv2.split(cv2.absdiff(im, med))
        moved = cv2.threshold(cv2.max(cv2.max(b, g), r), 28, 255, cv2.THRESH_BINARY)[1]
        if cv2.countNonZero(moved):
            m = cv2.inRange(cv2.cvtColor(im, cv2.COLOR_BGR2HSV), (hue[0], 90, 90), (hue[1], 255, 255))
            m = cv2.morphologyEx(cv2.bitwise_and(m, moved), cv2.MORPH_CLOSE, kernel)
            n, _, st, ce = cv2.connectedComponentsWithStats(m)
            out += [(k, *ce[j], st[j, 4]) for j in range(1, n) if st[j, 4] >= least]
        k += 1
    return np.array(out, float).reshape(-1, 4)


def link(det, px=1.0):
    """Joins detections into tracks: each next point must be where the last ones are heading (px = pixel scale)."""
    tracks = []
    for k in np.unique(det[:, 0]):
        now = det[det[:, 0] == k]
        pairs = []
        for i, t in enumerate(tracks):
            gap = k - t[-1][0]
            if gap > 20:
                continue
            q = np.array(t[-14:])
            if len(q) >= 4:
                if len(q) < 10 and gap > 4:
                    continue
                deg = 2 if len(q) >= 10 else 1
                guess = [np.polyval(np.polyfit(q[:, 0] - k, q[:, j], deg), 0) for j in (1, 2)]
                lim = (7 + .6 * gap) * px
            else:
                if gap > 3:
                    continue
                guess, lim = q[-1, 1:3], 16 * px * gap
            e = np.hypot(now[:, 1] - guess[0], now[:, 2] - guess[1])
            pairs += [(e[j], i, j) for j in np.nonzero(e < lim)[0]]
        used_t, used_d = set(), set()
        for _, i, j in sorted(pairs):
            if i not in used_t and j not in used_d:
                used_t.add(i)
                used_d.add(j)
                tracks[i].append(now[j])
        tracks += [[o] for j, o in enumerate(now) if j not in used_d]
    return [np.array(t) for t in tracks if len(t) >= 12]


def free_flight(t, px=1.0):
    """The part of a track before the ball hits something: cut where it leaves its own smooth curve for good."""
    for n in range(24, len(t) - 4):
        q, tail = t[max(0, n - 40):n], t[n:n + 5]
        if tail[-1, 0] - q[-1, 0] > 8:          # hidden behind something for a while: can't tell from here
            continue
        e = [np.polyval(np.polyfit(q[:, 0] - t[n, 0], q[:, j], 2), tail[:, 0] - t[n, 0]) - tail[:, j] for j in (1, 2)]
        e = np.hypot(*e) / px
        if (e > 3.5).all() and e[-1] > 8:       # still going away: a bounce, not a shaky detection
            return t[:n]
    return t


def is_shot(t, height):
    """A launched ball: goes up the picture a good way, and curves down (image y grows)."""
    if len(t) < 16 or t[0, 2] - t[:, 2].min() < .08 * height:
        return False
    return np.polyfit(t[:, 0], t[:, 2], 2)[0] > 0


def cmd_track(a):
    d, s = load(a.name)
    rows, bad = [], 0

    def one(c):
        med, total, fps, size = background(c["file"])
        px = size[0] / 1280
        found = [free_flight(t, px) for t in link(detections(c["file"], med, tuple(s.get("hue", (14, 38)))), px)]
        return med, total, fps, px, sorted((t for t in found if is_shot(t, size[1])), key=lambda t: t[0, 0])
    with ThreadPoolExecutor(3) as pool:                 # OpenCV does its work outside Python's lock
        done = pool.map(one, s["clips"])
    for i, (c, (med, total, fps, px, found)) in enumerate(zip(s["clips"], done)):
        fps = float(setting(s, i, "fps", fps))
        for b, t in enumerate(found):
            col = [(0, 0, 255), (255, 0, 255), (255, 128, 0), (0, 200, 0)][b % 4]
            for o in t:
                cv2.circle(med, (int(o[1]), int(o[2])), max(2, round(2 * px)), col, -1)
            if b < len(c["shots"]):
                rows += [(i + 1, b + 1, int(o[0]), f"{o[0] / fps:.5f}", f"{o[1]:.2f}", f"{o[2]:.2f}") for o in t]
        cv2.imwrite(str(d / f"track_{i + 1:02d}.jpg"), med)
        ok = len(found) == len(c["shots"])
        bad += not ok
        print(f"clip {i + 1:2d} {Path(c['file']).name:<18} {total} frames at {fps:.0f} fps, balls: "
              f"{', '.join(f'{len(t)} points' for t in found) or 'none'}"
              + ("" if ok else f"   <-- expected {len(c['shots'])}; look at track_{i + 1:02d}.jpg"))
        if fps < 100:
            print("        (under 100 fps: if the phone filmed in slow motion, set \"fps\" in session.json to the "
                  "real rate, e.g. 240)")
    with open(d / "tracks.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["clip", "ball", "frame", "t_s", "x_px", "y_px"])
        w.writerows(rows)
    print(f"Wrote {d / 'tracks.csv'}" + (f"; {bad} clips need a look" if bad else ""))


# == Flight model ==============================================================================================

def accel(v, kd, kl, g=G):
    """Gravity, drag, and backspin lift (square to the velocity, in the vertical plane of flight, upward)."""
    sp = np.sqrt((v * v).sum(-1, keepdims=True))
    vh = np.maximum(np.sqrt((v[..., :2] ** 2).sum(-1, keepdims=True)), 1e-6)
    up = np.concatenate([-v[..., :2] / vh * v[..., 2:], vh], -1)
    return np.array([0, 0, -g]) - kd * sp * v + kl * sp * up


def fly(X0, V0, T, kd, kl, h=H, g=G):
    """Flights of all balls at once (rows of X0, V0) for T seconds.  Returns times, positions, velocities."""
    x, v = np.array(X0, float), np.array(V0, float)
    xs, vs = [x], [v]
    for _ in range(int(np.ceil(T / abs(h)))):
        a1 = accel(v, kd, kl, g)
        vm = v + a1 * h / 2
        x, v = x + vm * h, v + accel(vm, kd, kl, g) * h
        xs.append(x)
        vs.append(v)
    return np.arange(len(xs)) * h, np.array(xs), np.array(vs)


def axes(robot, goal):
    a = np.asarray(goal, float) - robot
    a = a / np.hypot(*a)
    return np.array([a[0], a[1], 0]), np.array([-a[1], a[0], 0]), np.array([0, 0, 1.])


def launch_velocity(speed, angle, turn, ax):
    """Speed, degrees from horizontal, degrees left of the goal line -> velocity vector."""
    a, t = np.radians(angle), np.radians(turn)
    return speed * (np.cos(a) * (np.cos(t) * ax[0] + np.sin(t) * ax[1]) + np.sin(a) * ax[2])


def fit_flights(balls, spin=False, free_g=False):
    """balls: dicts with t (s), px (n x 2), cam, robot, goal.  Returns the shared drag, lift, g and each launch."""
    N, P = len(balls), 6
    AX = [axes(b["robot"], b["goal"]) for b in balls]
    T = max(b["t"][-1] - b["t"][0] for b in balls) + 2 * H
    p0 = [KD_GUESS / 1e-3, 0.0, 1.0]
    for b, ax in zip(balls, AX):                # start: put the pixels on the vertical plane robot -> goal
        c = b["cam"]
        ray = np.c_[(b["px"] - [c["cx"], c["cy"]]) / c["f"], np.ones(len(b["px"]))] @ rmat(c["rot"])
        r0 = np.r_[b["robot"], 0.]
        X = c["pos"] + ray * (((r0 - c["pos"]) @ ax[1]) / (ray @ ax[1]))[:, None]
        t = b["t"] - b["t"][0]
        s, z = np.polyfit(t, (X - r0) @ ax[0], 2), np.polyfit(t, X[:, 2], 2)
        p0 += [s[2], 0.0, z[2], np.hypot(s[1], z[1]), np.degrees(np.arctan2(z[1], s[1])), 0.0]
    p0 = np.array(p0, float)

    def unpack(p):
        q = p[3:].reshape(N, P)
        X0 = np.array([np.r_[b["robot"], 0.] + u[0] * ax[0] + u[1] * ax[1] + u[2] * ax[2]
                       for b, ax, u in zip(balls, AX, q)])
        return q, X0, np.array([launch_velocity(*u[3:], ax) for ax, u in zip(AX, q)])

    def pixel_errors(p):
        _, X0, V0 = unpack(p)
        tt, xs, _ = fly(X0, V0, T, p[0] * 1e-3, p[1] * 1e-3, g=G * p[2])
        return [project(np.c_[[np.interp(b["t"] - b["t"][0], tt, xs[:, i, j]) for j in range(3)]].T, b["cam"]) - b["px"]
                for i, b in enumerate(balls)]

    def res(p):
        q = p[3:].reshape(N, P)
        o = [(e / 3).ravel() for e in pixel_errors(p)]                  # neighbours err together: counted down
        # From side on, "off to one side" and "faster" look alike, so hold each ball loosely near the goal line.
        o.append(np.c_[q[:, 1] / 1.5, q[:, 5] / 3].ravel())
        o.append([(p[0] - KD_GUESS / 1e-3) / (KD_SD / 1e-3), p[1] / (KL_SD / 1e-3 if spin else 1e-6),
                  (p[2] - 1) / (.5 if free_g else 1e-6)])
        return np.concatenate(o)

    n = [2 * len(b["t"]) for b in balls]
    S = np.zeros((sum(n) + 2 * N + 3, len(p0)), int)                    # which numbers affect which errors
    S[:sum(n), :3], S[-3:, :3] = 1, 1
    row = np.cumsum([0] + n)
    for i in range(N):
        S[row[i]:row[i + 1], 3 + P * i:3 + P * (i + 1)] = 1
        S[sum(n) + 2 * i:sum(n) + 2 * i + 2, 3 + P * i:3 + P * (i + 1)] = 1
    low = np.r_[0, -4, .02, np.tile([-60., -30, -20, 40, 1, -40], N)]
    high = np.r_[8, 4, 30, np.tile([150., 30, 150, 700, 120, 40], N)]
    p0 = np.clip(p0, low + 1e-3, high - 1e-3)
    r = least_squares(res, p0, loss="soft_l1", x_scale="jac", jac_sparsity=S, max_nfev=60, bounds=(low, high))
    q, X0, V0 = unpack(r.x)
    return {"kd": r.x[0] * 1e-3, "kl": r.x[1] * 1e-3, "g": G * r.x[2], "launch": q, "X0": X0, "V0": V0, "axes": AX,
            "rms": [float(np.sqrt((e ** 2).sum(1).mean())) for e in pixel_errors(r.x)]}


def at_release(fit, i, z):
    """Ball i when its centre is at height z on the way up (run back or on from where it was first seen).

    Returns speed, angle from horizontal, distance along the shot, seconds after it was first seen."""
    h = H / 4 * (1 if fit["X0"][i][2] < z else -1)
    tt, xs, vs = fly(fit["X0"][i:i + 1], fit["V0"][i:i + 1], .3, fit["kd"], fit["kl"], h)
    zs = xs[:, 0, 2]
    k = int(np.argmax(zs >= z if h > 0 else zs <= z))
    if (zs[k] < z) if h > 0 else (zs[k] > z):
        return None
    v = vs[k, 0]
    return (float(np.linalg.norm(v)), float(np.degrees(np.arctan2(v[2], np.hypot(*v[:2])))),
            float((xs[k, 0] - fit["X0"][i]) @ fit["axes"][i][0] + fit["launch"][i][0]), float(tt[k]))


# == Shooter model =============================================================================================

def line_fit(x, y, spread, slope=None):
    """y = a + b x; with too little spread in x, b is held (slope), or the line goes through 0 (slope None)."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    if len(x) >= 3 and np.ptp(x) >= spread:
        for _ in range(8):                      # a freak shot shouldn't tilt the line: weigh it down
            r = y - np.polyval(c, x) if _ else np.zeros(len(x))
            w = 1 / np.sqrt(1 + (r / max(1.5 * np.median(np.abs(r)), 1e-6)) ** 2)
            c = np.polyfit(x, y, 1, w=np.sqrt(w))
        return float(c[1]), float(c[0]), True
    if slope is None:
        return 0.0, float(np.median(y / x)), False
    return float(np.median(y - slope * x)), slope, False


def shooter_model(shots, kd, kl, release_z, ball_d):
    """Launch speed from wheel speed and launch angle from hood, out of the fitted shots."""
    wheel, hood, v, ang = (np.array([s[k] for s in shots], float) for k in ("wheel_mps", "hood_horiz", "speed", "angle"))
    v0, v1, wheel_ok = line_fit(wheel, v, 1.0)
    a0, a1, hood_ok = line_fit(hood, ang, 5, 1.0)
    return {"units": UNITS, "kd": kd, "kl": kl, "release_z": release_z, "ball_d": ball_d,
            "release_x": float(np.median([s["release_x"] for s in shots])),
            "speed": [v0, v1], "angle": [a0, a1], "wheel_line_measured": wheel_ok, "hood_line_measured": hood_ok,
            "wheel_range": [float(wheel.min()), float(wheel.max())], "hood_range": [float(hood.min()), float(hood.max())],
            "speed_sd": float(np.std(v - v0 - v1 * wheel)), "angle_sd": float(np.std(ang - a0 - a1 * hood)),
            "shots": len(shots)}


def height_at(m, speed, angle, x_lip):
    """Each ball's height, time and velocity when it gets to x_lip in from the turret (nan if it never does)."""
    speed, a = np.broadcast_arrays(np.atleast_1d(np.asarray(speed, float)), np.radians(angle))
    n = len(a)
    X0 = np.tile([m["release_x"], 0, m["release_z"]], (n, 1))
    tt, xs, vs = fly(X0, np.c_[speed * np.cos(a), np.zeros(n), speed * np.sin(a)], 1.6, m["kd"], m["kl"], 1 / 120)
    x = xs[:, :, 0]
    k = np.argmax(x >= x_lip, axis=0)
    i = np.arange(n)
    w = (x_lip - x[k - 1, i]) / (x[k, i] - x[k - 1, i])
    at = np.c_[xs[k - 1, i, 2] + w * (xs[k, i, 2] - xs[k - 1, i, 2]), tt[k - 1] + w * (tt[k] - tt[k - 1]),
               vs[k - 1, i] + w[:, None] * (vs[k, i] - vs[k - 1, i])]
    at[k == 0] = np.nan
    return at[:, 0], at[:, 1], at[:, 2:]


def speed_for(m, angle, x_lip, z):
    """Launch speeds that put the ball at height z at x_lip for these angles (nan where there is none)."""
    angle = np.asarray(angle, float)
    lo, hi = np.full(len(angle), 60.0), np.full(len(angle), 420.0)
    never = ~(height_at(m, hi, angle, x_lip)[0] >= z)
    for _ in range(15):
        mid = (lo + hi) / 2
        over = height_at(m, mid, angle, x_lip)[0] >= z
        lo, hi = np.where(over, lo, mid), np.where(over, mid, hi)
    return np.where(never, np.nan, hi)


def solve(m, dist, clear, like=None, table=None, hood_lim=(65, 90)):
    """(wheel speed m/s, hood, flight time, note) for one distance, None if it can't be done."""
    x_lip = dist - LIP_AHEAD
    lo, hi = sorted(m["angle"][0] + m["angle"][1] * h for h in hood_lim)
    z = LIP_Z + m["ball_d"] / 2 + clear
    if like:                                    # the height and slope the old shooter's ball has at the lip
        old = [np.interp(dist, table[:, 0], table[:, j]) for j in (1, 2)]
        z, _, vel = height_at(like, like["speed"][0] + like["speed"][1] * old[0],
                              like["angle"][0] + like["angle"][1] * old[1], x_lip)
        z, slope = z[0], vel[0, 2] / vel[0, 0]
        if np.isnan(z):
            return None
    for _ in range(2):                          # coarse, then fine
        A = np.linspace(lo, hi, 31)
        sp = speed_for(m, A, x_lip, z)
        if like:
            vel = height_at(m, np.nan_to_num(sp, nan=60.0), A, x_lip)[2]
            cost = np.where(np.isnan(sp), np.nan, np.abs(vel[:, 2] / vel[:, 0] - slope))
        else:                                   # the angle that needs the least speed: angle errors matter least
            cost = sp
        if np.isnan(cost).all():
            return None
        k = int(np.nanargmin(cost))
        lo, hi, ang, sp = A[max(k - 1, 0)], A[min(k + 1, 30)], A[k], sp[k]
    wheel, hood = (sp - m["speed"][0]) / m["speed"][1], (ang - m["angle"][0]) / m["angle"][1]
    note = []
    if not m["wheel_range"][0] - .25 <= wheel <= m["wheel_range"][1] + .25:
        note.append("speed outside the filmed range")
    if min(abs(hood - h) for h in hood_lim) < .1:
        note.append("hood at its limit")
    elif not m["hood_range"][0] - 2 <= hood <= m["hood_range"][1] + 2:
        note.append("hood outside the filmed range")
    return float(wheel), float(hood), float(height_at(m, sp, ang, x_lip)[1][0]), ", ".join(note)


# == fit / table commands ======================================================================================

def cmd_fit(a):
    d, s = load(a.name)
    if not (d / "tracks.csv").exists():
        fail("no tracks.csv yet: run shotvideo.py track")
    groups = {}
    with open(d / "tracks.csv", newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            groups.setdefault((int(r["clip"]), int(r["ball"])), []).append([float(r[k]) for k in ("t_s", "x_px", "y_px")])
    balls, cams = [], {}
    for (c, b), g in sorted(groups.items()):
        shot = s["clips"][c - 1]["shots"][b - 1]
        if shot.get("skip"):
            continue
        if setting(s, c - 1, "robot") is None:
            fail(f"clip {c}: set \"robot\" (x, y of the turret) in session.json")
        cam = camera_for(s, c - 1)
        cams.setdefault(cam[3], cam)
        g = np.array(g)
        balls.append({"t": g[:, 0], "px": g[:, 1:], "cam": cams[cam[3]][0], "robot": setting(s, c - 1, "robot"),
                      "goal": setting(s, c - 1, "goal"), "clip": c, "ball": b, "shot": shot})
    if not balls:
        fail("no balls to fit")
    for j in sorted(cams):
        print_camera(s, j)
    fit = fit_flights(balls, spin=a.spin)
    # Gravity left free: a wrong frame rate, scale or landmark shows up here.
    g = fit_flights(balls, spin=False, free_g=True)["g"]
    print(f"\nDrag {fit['kd']:.2e} /in, backspin lift {fit['kl']:.2e} /in.  Gravity measured from the video: "
          f"{g:.0f} in/s^2 (should be 386)" + ("" if .85 < g / G < 1.15 else
          f"   <-- WRONG by x{g / G:.2f}: check fps (error is squared) and the landmark positions"))
    z, shots = float(s.get("release_z", 20)), []
    print(f"\nclip ball  wheel m/s  hood | at {z:.0f} in up: speed  angle  time | miss px")
    for i, b in enumerate(balls):
        r = at_release(fit, i, z)
        if r is None:
            print(f"{b['clip']:4d} {b['ball']:4d}   never at {z:.0f} in on the way up: left out")
            continue
        sh = b["shot"]
        shots.append({"clip": b["clip"], "ball": b["ball"], "wheel_mps": sh.get("wheel_mps"), "hood_horiz": sh.get("hood_horiz"),
                      "speed": r[0], "angle": r[1], "release_x": r[2], "t_release": b["t"][0] + r[3],
                      "rms_px": fit["rms"][i], "result": sh.get("result", "")})
        print(f"{b['clip']:4d} {b['ball']:4d}  {sh.get('wheel_mps') or 0:9.2f} {sh.get('hood_horiz') or 0:5.1f} |"
              f"             {r[0]:6.1f}  {r[1]:5.1f} {b['t'][0] + r[3]:5.2f} | {fit['rms'][i]:4.1f}"
              + ("   <-- poor fit, look at its track picture" if fit["rms"][i] > 4 else ""))
    with open(d / "shots.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, list(shots[0]))
        w.writeheader()
        w.writerows({k: round(v, 4) if isinstance(v, float) else v for k, v in q.items()} for q in shots)
    known = [q for q in shots if q["wheel_mps"] and q["hood_horiz"] is not None and q["rms_px"] <= 4]
    if len(known) < 3:
        fail("need at least 3 good shots with wheel_mps and hood_horiz in session.json to model the shooter")
    m = shooter_model(known, fit["kd"], fit["kl"], z, s.get("ball_d", 2.8))
    (d / "model.json").write_text(json.dumps(m, indent=1), encoding="utf-8")
    print_model(m)
    plot(d / "fit.png", balls, fit, known, m)
    print(f"Wrote shots.csv, model.json and fit.png in {d}")


def print_model(m):
    print(f"\nShooter model from {m['shots']} shots:")
    print(f"   launch speed = {m['speed'][0]:.1f} + {m['speed'][1]:.3f} x wheel m/s   (ball, in/s; shots vary +-{m['speed_sd']:.1f})"
          + ("" if m["wheel_line_measured"] else "   speeds filmed are within 1 m/s: taken as proportional"))
    print(f"   launch angle = {m['angle'][0]:.1f} + {m['angle'][1]:.2f} x hood  (deg from horizontal; shots vary +-{m['angle_sd']:.1f})"
          + ("" if m["hood_line_measured"] else "   hoods filmed are within 5 deg: taken as 1 deg per deg"))


def plot(path, balls, fit, shots, m):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 3, figsize=(17, 5), dpi=110, gridspec_kw={"width_ratios": [2, 1, 1]})
    for i, b in enumerate(balls):
        T = b["t"][-1] - b["t"][0]
        _, xs, _ = fly(fit["X0"][i:i + 1], fit["V0"][i:i + 1], T, fit["kd"], fit["kl"])
        ax[0].plot((xs[:, 0] - np.r_[b["robot"], 0]) @ fit["axes"][i][0], xs[:, 0, 2], color="#257de0", lw=1.2)
    ax[0].axhline(LIP_Z, color="#8a1c1c", lw=1)
    ax[0].text(0, LIP_Z + .7, "hive lower lip", color="#8a1c1c")
    ax[0].set(aspect="equal", xlabel="Distance from the turret (in)", ylabel="Height (in)", title="Fitted flights")
    for k, x, y, c, xl, yl in ((1, "wheel_mps", "speed", m["speed"], "Wheel speed (m/s)", "Launch speed (in/s)"),
                               (2, "hood_horiz", "angle", m["angle"], "Hood (deg from horizontal)", "Launch angle from horizontal (deg)")):
        X = np.array([s[x] for s in shots], float)
        ax[k].plot(X, [s[y] for s in shots], "o", color="#257de0")
        ax[k].plot(np.sort(X), c[0] + c[1] * np.sort(X), color="#f47230")
        ax[k].set(xlabel=xl, ylabel=yl, title=yl.split(" (")[0])
    for q in ax:
        q.grid(color="#e6e6e6")
        q.set_axisbelow(True)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def cmd_table(a):
    d, _ = load(a.name)

    def model(p):
        if not (p / "model.json").exists():
            fail(f"no model.json in {p}: run shotvideo.py fit")
        m = json.loads((p / "model.json").read_text(encoding="utf-8"))
        if m.get("units") != UNITS:
            fail(f"{p / 'model.json'} is in the old units (RPM, degrees from vertical): run shotvideo.py fit {p.name} again")
        return m
    m, like = model(d), model(folder(a.like)) if a.like else None
    text = shotcal.SHOOTER.read_text(encoding="utf-8")
    table = np.array(shotcal.read_current_table(text))
    hood_lim = [shotcal.java_const(text, "HOOD_ANGLE_A_DEG"), shotcal.java_const(text, "HOOD_ANGLE_B_DEG")]
    if a.hood:
        hood_lim = a.hood
    print_model(m)
    print("\nAim: " + (f"the same flight as {a.like} with the current SHOT_TABLE" if like else
                       f"{a.clear:.0f} in of air under the ball over the {LIP_Z:.0f} in lip, at the angle needing least speed"))
    print("\n              this model             current SHOT_TABLE      this shooter, fired with the current table")
    print("  dist     m/s  hood  flight       m/s  hood  flight      air under the ball at the lip")
    need, rows = LIP_Z + m["ball_d"] / 2, []
    for x in np.arange(24, 97, 6.0):
        r = solve(m, x, a.clear, like, table, hood_lim)
        old = [np.interp(x, table[:, 0], table[:, j]) for j in (1, 2, 3)]
        z = height_at(m, m["speed"][0] + m["speed"][1] * old[0], m["angle"][0] + m["angle"][1] * old[1], x - LIP_AHEAD)[0][0]
        air = f"{z - need:+5.1f} in" if np.isfinite(z) else "falls short"
        if r is None:
            print(f"  {x:4.0f}     can't get there within the hood's range{'':8}{old[0]:5.2f} {old[1]:5.1f}   {old[2]:.3f}      {air}")
            continue
        rows.append([x, r[0], r[1], r[2]])
        print(f"  {x:4.0f}   {r[0]:5.2f} {r[1]:5.1f}   {r[2]:.3f}     {old[0]:5.2f} {old[1]:5.1f}   {old[2]:.3f}      {air:<14}{r[3]}")
    with open(d / "table.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["dist", "speed_mps", "hood_horiz_deg", "tof_s"])
        w.writerows([[f"{x:.0f}", f"{r:.3f}", f"{h:.1f}", f"{t:.3f}"] for x, r, h, t in rows])
    print(f"\nWrote {d / 'table.csv'}.  The robot code is not changed.  Check it with real shots before trusting it.")


# == Self test =================================================================================================

def selftest(a):
    """Films a made-up shooter (drag, lift, scatter, blur, a moving distraction) and must get its numbers back."""
    rng = np.random.default_rng(4)
    true = {"kd": 1.7e-3, "kl": 0.3e-3, "speed": [30.0, 14.5], "angle": [-10.5, 1.05]}
    size, f, pos = (1280, 720), 690.0, np.array([85., -54, 21])
    look = np.array([88., 60, 42]) - pos
    zc = look / np.linalg.norm(look)
    xc = np.cross(zc, [0, 0, 1])
    xc /= np.linalg.norm(xc)
    cam = {"f": f, "rot": cv2.Rodrigues(np.array([xc, np.cross(zc, xc), zc]))[0].ravel(), "pos": pos, "cx": 640, "cy": 360}
    robot, goal = [120., 20.5], GOALS["AUDIENCE"]
    ax = axes(robot, goal)
    ok = []

    def check(what, got, want, tol):
        good = abs(got - want) <= tol
        ok.append(good)
        print(f"   {'ok  ' if good else 'FAIL'} {what:<34} {got:9.4g}   true {want:9.4g}   allowed +-{tol:g}")

    with tempfile.TemporaryDirectory() as tmp:
        d = Path(tmp)
        bg = cv2.GaussianBlur(rng.integers(60, 150, (720, 1280, 3), dtype=np.uint8), (0, 0), 7)
        marks = {n: (project([p], cam)[0] + rng.normal(0, 1, 2)).tolist() for n, p in FIELD_LANDMARKS}
        marks = {n: u for n, u in marks.items() if 0 < u[0] < 1280 and 0 < u[1] < 720}
        clips, truth = [], []
        for wheel in (10.2, 11.25, 12.3):
            for hood in (66, 73, 80):
                sp = true["speed"][0] + true["speed"][1] * wheel + rng.normal(0, 1)
                an = true["angle"][0] + true["angle"][1] * hood + rng.normal(0, .7)
                X0 = np.r_[robot, 0] + 2 * ax[0] + 20 * ax[2]
                tt, xs, _ = fly([X0], [launch_velocity(sp, an, rng.normal(0, 1), ax)], .9, true["kd"], true["kl"], 1 / 960)
                hit = np.argmax((xs[:, 0] - X0) @ ax[0] > 62) or len(tt)
                file = d / f"c{len(clips)}.avi"
                w = cv2.VideoWriter(str(file), cv2.VideoWriter_fourcc(*"MJPG"), 240, size)
                for k in range(190):
                    im, j = bg.copy(), (k - 20) * 4
                    cv2.circle(im, (100 + 2 * k, 650), 9, (40, 190, 220), -1)       # a ball rolling on the floor
                    if 0 <= j < len(tt):
                        P = xs[min(j, hit - 1), 0] - (j >= hit) * np.array([0, 0, (j - hit) * .12])     # hits, drops
                        q = project([P], cam)[0]
                        cv2.circle(im, tuple(np.round(q * 16).astype(int).tolist()),
                                   int(16 * 1.4 * f / np.linalg.norm(P - pos)), (30, 210, 235), -1, cv2.LINE_AA, 4)
                    w.write(cv2.GaussianBlur(im, (3, 3), 0))
                w.release()
                clips.append({"file": str(file), "shots": [{"wheel_mps": wheel, "hood_horiz": hood, "result": ""}]})
                truth.append((sp, an))
        clips[0]["marks"] = {"size": list(size), "px": marks}
        s = {"fps": None, "ball_d": 2.8, "release_z": 20, "robot": robot, "goal": goal, "camera": {"height": 21},
             "landmarks": [{"name": n, "xyz": p} for n, p in FIELD_LANDMARKS], "clips": clips}
        save(d, s)
        cmd_track(argparse.Namespace(name=str(d)))
        cmd_fit(argparse.Namespace(name=str(d), spin=a.spin))
        m = json.loads((d / "model.json").read_text())
        rows = list(csv.DictReader(open(d / "shots.csv")))
        print("\nSelf test:")
        check("balls found", len(rows), 9, 0)
        c = camera_for(s, 0)[0]
        check("camera position error (in)", float(np.linalg.norm(np.array(c["pos"]) - pos)), 0, 3)
        es = [float(r["speed"]) / t[0] - 1 for r, t in zip(rows, truth)]
        ea = [float(r["angle"]) - t[1] for r, t in zip(rows, truth)]
        check("worst launch speed error (%)", max(es, key=abs) * 100, 0, 4)
        check("worst launch angle error (deg)", max(ea, key=abs), 0, 2)
        check("model speed at 11.25 m/s", m["speed"][0] + m["speed"][1] * 11.25, 30 + 14.5 * 11.25, 5)
        check("model angle at hood 73", m["angle"][0] + m["angle"][1] * 73, -10.5 + 1.05 * 73, 1.5)
        exact = dict(m, kd=true["kd"], kl=true["kl"], speed=true["speed"], angle=true["angle"], release_x=2.0)
        for dist in (36, 60, 78):
            r = solve(m, dist, 4)
            z = height_at(exact, 30 + 14.5 * r[0], -10.5 + 1.05 * r[1], dist - LIP_AHEAD)[0][0]
            check(f"height at the lip from {dist} in", z, LIP_Z + 1.4 + 4, 3)
        # Same shooter as "old": the solver must hand its own table back.
        tab = np.array([[24, 10.73, 82, 0], [96, 12.83, 68, 0]], float)
        r = solve(exact, 60, 4, exact, tab)
        check("--like gives the old speed back", r[0], 11.78, .07)
        check("--like gives the old hood back", r[1], 75, .5)
    print("All good" if all(ok) else "FAILED")
    sys.exit(not all(ok))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    q = sub.add_parser("new")
    q.add_argument("name")
    q.add_argument("--clips", required=True)
    q.add_argument("--cal-from", help="pair clips with shots saved from this time on, 'yyyy-MM-dd HH:mm'")
    q.add_argument("--cal-csv", type=Path, default=shotcal.LOCAL_CSV)
    q.add_argument("--goal", choices=list(GOALS), default="AUDIENCE")
    q.set_defaults(run=cmd_new)
    q = sub.add_parser("mark")
    q.add_argument("name")
    q.add_argument("--clip", type=int, default=1)
    q.set_defaults(run=cmd_mark)
    q = sub.add_parser("track")
    q.add_argument("name")
    q.set_defaults(run=cmd_track)
    q = sub.add_parser("fit")
    q.add_argument("name")
    q.add_argument("--spin", action="store_true", help="also fit backspin lift (needs many clean flights; see the notes)")
    q.set_defaults(run=cmd_fit)
    q = sub.add_parser("table")
    q.add_argument("name")
    q.add_argument("--like", metavar="OLD")
    q.add_argument("--clear", type=float, default=4.0, help="inches of air under the ball at the lip (default 4)")
    q.add_argument("--hood", type=float, nargs=2, metavar=("MIN", "MAX"), help="hood range, if not the code's")
    q.set_defaults(run=cmd_table)
    q = sub.add_parser("selftest")
    q.add_argument("--spin", action="store_true")
    q.set_defaults(run=selftest)
    a = p.parse_args()
    a.run(a)


if __name__ == "__main__":
    main()
