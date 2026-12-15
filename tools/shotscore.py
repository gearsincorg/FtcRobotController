"""Pull the practice shot scores from the robot and build Stinger's shot map.

On the robot a scorer presses gamepad 2 once per ball: L1 miss, R1 hit, Share undoes the last press
(util/ShotScorer, in teleop, auto and Shooter Calibration).  Each press is a row in
/sdcard/FIRST/shot_scores/<OpMode>_<stamp>.csv with where the robot was when that ball left.

    python tools/shotscore.py            pull new files into BiobuzzLogs/shot_scores/ (commit them), rebuild
                                         tools/planner/shotmap.js (commit it) and print hit rates
    python tools/shotscore.py --no-pull  only rebuild and print, from the files already here

Stinger's Field tab "Shot map" shows the shots, and the goal planner's "work out shot spots" (rule SH2) uses them:
a spot with at least 3 standing shots within 9 in counts as good when 60 % or more went in
(tools/planner/field.js SHOT).
"""
import argparse
import csv
import json
import math
import subprocess
import sys
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from shotcal import find_adb  # noqa: E402  (same ADB lookup as shotcal.py)

ROOT = Path(__file__).resolve().parent.parent
from datarepo import data_dir  # noqa: E402  (the BiobuzzLogs repo, next to this one)
LOCAL = data_dir("shot_scores")
MAP_JS = ROOT / "tools" / "planner" / "shotmap.js"
HUB_DIR = "/sdcard/FIRST/shot_scores"
GOALS = {"garden": (59.375, 55.5, -1), "loading": (59.375, 88.5, 1)}   # field.js GOALS, and the way each goal faces
STILL_IN_S = 10   # field.js SHOT.STILL_IN_S: slower than this counts as a standing shot


def pull():
    exe = find_adb()
    if not exe:
        print("adb not found (set sdk.dir in local.properties or ANDROID_HOME); using the files already here")
        return
    r = subprocess.run([exe, "shell", "ls", HUB_DIR], capture_output=True, text=True, timeout=15)
    names = [n.strip() for n in r.stdout.split() if n.strip().endswith(".csv")]
    if r.returncode != 0 or not names:
        print("no shot score files on the hub" if r.returncode == 0 else "hub not reachable: using the files already here")
        return
    LOCAL.mkdir(parents=True, exist_ok=True)
    for n in names:   # pulled again every time: a file still being written (teleop running) grows
        dest = LOCAL / n
        before = dest.stat().st_size if dest.exists() else -1
        subprocess.run([exe, "pull", HUB_DIR + "/" + n, str(dest)], capture_output=True, text=True, timeout=60)
        if dest.exists() and dest.stat().st_size != before:
            print(f"pulled {n}")


def read_all():
    shots, files = [], sorted(LOCAL.glob("*.csv"))
    for path in files:
        with open(path, newline="", encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
        void = {r["matched"] for r in rows if r["result"] == "undo"}
        for r in rows:
            if r["result"] not in ("hit", "miss") or r["id"] in void:
                continue
            try:
                x, y = float(r["x"]), float(r["y"])
            except ValueError:
                continue
            g = r["goal"] or ("garden" if y < 72 else "loading")
            gx, gy, fy = GOALS[g]
            d = math.hypot(x - gx, y - gy) or 1e-9
            shots.append({"x": round(x, 1), "y": round(y, 1), "g": g, "hit": 1 if r["result"] == "hit" else 0,
                          "v": round(float(r["speed"] or 0), 1), "d": round(d, 1),
                          "a": round(math.degrees(math.acos(max(-1, min(1, (y - gy) * fy / d)))), 1),
                          "m": int(r["matched"] or 0), "f": path.name})
    return shots, files


def write_map(shots, files):
    data = {"updated": datetime.now().strftime("%Y-%m-%d %H:%M"), "files": len(files),
            "shots": [{k: s[k] for k in ("x", "y", "g", "hit", "v", "d")} for s in shots]}
    MAP_JS.write_text(
        "// Scored practice shots for Stinger's shot map, written by `python tools/shotscore.py` from the robot's\n"
        "// /sdcard/FIRST/shot_scores/ (gamepad 2: L1 miss, R1 hit).  Don't edit by hand; commit it.\n"
        "(function (root) {\nconst M = " + json.dumps(data) + ";\n"
        "if (typeof module !== 'undefined' && module.exports) module.exports = M; else root.SHOT_MAP = M;\n"
        "})(typeof window !== 'undefined' ? window : this);\n", encoding="utf-8")
    print(f"Wrote {MAP_JS.relative_to(ROOT)} ({len(shots)} shots from {len(files)} file(s))")


def table(title, shots, key, bands):
    print(title)
    for lo, hi in bands:
        sel = [s for s in shots if lo <= key(s) < hi]
        if sel:
            h = sum(s["hit"] for s in sel)
            print(f"  {lo:4.0f}-{hi:<4.0f} {len(sel):4d} shots  {100 * h / len(sel):5.1f} % in")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--no-pull", action="store_true", help="don't use ADB: rebuild from BiobuzzLogs/shot_scores only")
    args = ap.parse_args()
    if not args.no_pull:
        pull()
    shots, files = read_all()
    write_map(shots, files)
    if not shots:
        return
    still = [s for s in shots if s["v"] <= STILL_IN_S]
    moving = [s for s in shots if s["v"] > STILL_IN_S]
    h = sum(s["hit"] for s in shots)
    print(f"{len(shots)} shots, {100 * h / len(shots):.1f} % in  ({len(still)} standing, {len(moving)} moving; "
          f"{sum(1 for s in shots if not s['m'])} with no ball seen by the sensors)")
    for g in ("garden", "loading"):
        sel = [s for s in still if s["g"] == g]
        if sel:
            table(f"{g} goal, standing, by distance (in):", sel, lambda s: s["d"], [(d, d + 12) for d in range(12, 108, 12)])
            table(f"{g} goal, standing, by angle off the goal's front (deg):", sel, lambda s: s["a"], [(a, a + 15) for a in range(0, 180, 15)])
    if moving:
        table("moving, by speed (in/s):", moving, lambda s: s["v"], [(v, v + 10) for v in range(10, 80, 10)])


if __name__ == "__main__":
    main()
