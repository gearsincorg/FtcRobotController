#!/usr/bin/env python3
"""Move autonomous plans between the PC (tools/plans/*.json) and the Control Hub
(/sdcard/FIRST/auto_plans/*.json) over ADB.  Plans are made in tools/planner/index.html.

  python tools/plan_push.py push [FILE ...]   copy plans to the hub (default: every tools/plans/*.json) and the
                                              named points (see push-points), unless --no-points;
                                              an existing plan on the hub is kept as NAME.json.bak.
                                              Poses linked to a named point (tools/planner/points.js)
                                              get the point's current numbers in the pushed copy as a
                                              cache (the file in tools/plans is not changed).
                                              --prune (default push only, not with FILEs) also retires
                                              every plan on the hub that is no longer in tools/plans:
                                              it is renamed NAME.json.bak, so it leaves the Path menu
                                              but can be got back.  The deploy's pushPlans uses it
  python tools/plan_push.py push-points       copy ONLY the named points to the hub
                                              (/sdcard/FIRST/auto_points.json, old one kept as .bak).  The
                                              robot looks every linked start pose and goto up there when it
                                              loads a plan at init, so this moves them in every plan
  python tools/plan_push.py usage             which plans use which named points, and any link to a point
                                              that is not in points.js (the robot refuses such a plan)
  python tools/plan_push.py pull              copy every plan on the hub into tools/plans/
  python tools/plan_push.py list              list the plans on the hub
  python tools/plan_push.py delete NAME       remove a plan from the hub (NAME without .json)

The PC must be on the hub's Wi-Fi.  After a push, the plan shows up in the auto menu's Path item
(go to the item and press left/right: the list is re-read then).
"""
import json
import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from shotcal import find_adb  # noqa: E402  (same adb lookup as the other tools)

ROOT = Path(__file__).resolve().parent.parent
LOCAL = ROOT / "tools" / "plans"
HUB_DIR = "/sdcard/FIRST/auto_plans"
POINTS_JS = ROOT / "tools" / "planner" / "points.js"


def fail(msg):
    print("plan_push: " + msg, file=sys.stderr)
    sys.exit(1)


def adb_path():
    adb = find_adb()
    if not adb:
        fail("adb not found (set sdk.dir in local.properties or ANDROID_HOME)")
    subprocess.run([adb, "connect", "192.168.43.1:5555"], capture_output=True, timeout=15)
    return adb


def run(adb, *args, check=True):
    r = subprocess.run([adb, *args], capture_output=True, text=True, timeout=30)
    if check and r.returncode != 0:
        fail("adb " + " ".join(args) + " failed (on the hub's Wi-Fi?):\n" + (r.stderr or r.stdout).strip())
    return r


def check_blocks(blocks, where):
    """Rules the robot enforces that a typo could break: every goto needs a timeout above 0, a path holds gotos only."""
    for i, b in enumerate(blocks):
        at = f"{where}[{i + 1}] {b.get('type')}"
        if b.get("type") == "goto" and not float(b.get("timeoutMs", 0)) > 0:
            raise ValueError(f"{at} '{b.get('label', '')}': needs a timeout (timeoutMs above 0)")
        if b.get("type") == "goto" and not isinstance(b.get("headingDeg"), (int, float)):
            raise ValueError(f"{at} '{b.get('label', '')}': has no headingDeg (a named point only sets x and y)")
        if b.get("type") == "path":
            if not b["blocks"] or any(k.get("type") != "goto" for k in b["blocks"]):
                raise ValueError(f"{at}: a path needs at least one goto and holds only gotos")
        if b.get("type") in ("setFlag", "ifFlag") and not str(b.get("flag", "")).strip():
            raise ValueError(f"{at}: needs a flag name")
        for k in ("ifUp", "ifTipped", "ifSet", "ifNotSet", "blocks"):
            if isinstance(b.get(k), list):
                check_blocks(b[k], at)


def check_plan(path):
    """The same required fields the robot checks, so a typo is caught here and not at init."""
    try:
        plan = json.loads(path.read_text(encoding="utf-8"))
        sp = plan["startPose"]
        for k in ("x", "y", "headingDeg"):
            float(sp[k])
        if not isinstance(plan["blocks"], list):
            raise ValueError("blocks is not a list")
        check_blocks(plan["blocks"], "blocks")
    except Exception as e:  # noqa: BLE001
        fail(f"{path.name} is not a valid plan: {e}")


def load_points():
    """The named points in tools/planner/points.js (`window.PLAN_POINTS = {...};`): ({id: point}, {name: point})."""
    if not POINTS_JS.exists():
        return {}, {}
    text = POINTS_JS.read_text(encoding="utf-8").strip()
    body = text.split("=", 1)[1].strip().rstrip(";")
    pts = json.loads(body)["points"]
    return {p["id"]: p for p in pts if "id" in p}, {p["name"]: p for p in pts}


def resolve_points(node, points, name, notes):
    """Copy each linked pose's numbers from its named point (a dict with a "pointId" and an "x"): the editor
    links a start pose or goto to a point by its permanent id, and the point may have been edited or renamed
    since the plan was saved.  `points` is what load_points() returns.  A plan linked only by name (older)
    is matched by name."""
    by_id, by_name = points
    if isinstance(node, dict):
        pid = node.get("pointId")
        ref = node.get("point")
        if "x" in node and (isinstance(pid, str) or isinstance(ref, str)):
            pt = by_id.get(pid) if isinstance(pid, str) else by_name.get(ref)
            label = ref if isinstance(ref, str) else pid
            if pt is None:
                notes.append(f"{name}: point '{label}' ({pid or 'no id'}) not in points.js (deleted?), keeping the saved numbers")
            else:
                new = (pt["x"], pt["y"])   # position only: the heading is the pose's own
                if (node["x"], node["y"]) != new:
                    notes.append(f"{name}: '{pt['name']}' moved to ({new[0]}, {new[1]})")
                node["x"], node["y"] = new
                node["point"] = pt["name"]
                node["pointId"] = pt["id"]
        for v in node.values():
            resolve_points(v, points, name, notes)
    elif isinstance(node, list):
        for v in node:
            resolve_points(v, points, name, notes)


HUB_POINTS = "/sdcard/FIRST/auto_points.json"


def points_json():
    """points.js as the JSON the robot reads: {"nextId": N, "points": [{id, name, x, y}]}."""
    if not POINTS_JS.exists():
        fail(f"{POINTS_JS.relative_to(ROOT)} not found")
    text = POINTS_JS.read_text(encoding="utf-8").strip()
    d = json.loads(text.split("=", 1)[1].strip().rstrip(";"))
    pts = d["points"]
    for p in pts:
        p.pop("headingDeg", None)   # an older points.js had one; a point is only a position
    ids = [p.get("id") for p in pts]
    if None in ids or len(set(ids)) != len(ids):
        fail("points.js: every point needs a unique id (open the planner and save the points file)")
    return d


def push_points(adb=None):
    d = points_json()
    adb = adb or adb_path()
    with tempfile.TemporaryDirectory() as tmp:
        staged = Path(tmp) / "auto_points.json"
        staged.write_text(json.dumps(d, indent=2) + "\n", encoding="utf-8")
        run(adb, "shell", "cp", HUB_POINTS, HUB_POINTS + ".bak", check=False)
        run(adb, "push", str(staged), HUB_POINTS)
    print(f"Pushed {len(d['points'])} named points -> {HUB_POINTS}")


def point_links(node, found, path=""):
    """Every (pointId, label, where) linked pose in a plan."""
    if isinstance(node, dict):
        if "x" in node and isinstance(node.get("pointId"), str):
            where = path + (f" '{node['label']}'" if node.get("label") else "")
            found.append((node["pointId"], node.get("point", ""), where))
        for k, v in node.items():
            point_links(v, found, f"{path}.{k}" if path else k)
    elif isinstance(node, list):
        for i, v in enumerate(node):
            point_links(v, found, f"{path}[{i + 1}]")


def usage():
    d = points_json()
    by_id = {p["id"]: p for p in d["points"]}
    uses = {pid: [] for pid in by_id}
    dead = []
    for f in sorted(LOCAL.glob("*.json")):
        found = []
        point_links(json.loads(f.read_text(encoding="utf-8")), found)
        for pid, label, where in found:
            (uses[pid] if pid in by_id else dead).append((f.stem, pid, label, where))
    for pid, p in by_id.items():
        n = uses[pid]
        plans = sorted({u[0] for u in n})
        print(f"{pid:>4}  {p['name']:<20} {len(n)} use(s)" + (" in " + ", ".join(plans) if plans else "  (unused)"))
    for plan, pid, label, where in dead:
        print(f"MISSING {pid} '{label}' used by {plan}: {where}")
    return dead


def push(files):
    no_points = "--no-points" in files
    prune = "--prune" in files
    files = [f for f in files if f not in ("--no-points", "--prune")]
    if prune and files:
        fail("--prune only works when pushing every plan (no FILE arguments)")
    paths = [Path(f) for f in files] or sorted(LOCAL.glob("*.json"))
    if not paths:
        fail(f"no plans to push (looked in {LOCAL.relative_to(ROOT)})")
    for p in paths:
        if not p.exists():
            fail(f"{p} not found")
        check_plan(p)
    points = load_points()
    adb = adb_path()
    dead = 0
    run(adb, "shell", "mkdir", "-p", HUB_DIR)
    with tempfile.TemporaryDirectory() as tmp:
        for p in paths:
            plan = json.loads(p.read_text(encoding="utf-8"))
            notes = []
            resolve_points(plan, points, p.name, notes)
            for n in notes:
                print("  " + n)
                dead += "not in points.js" in n
            staged = Path(tmp) / p.name   # the pushed copy has the points applied; the file in tools/plans is untouched
            staged.write_text(json.dumps(plan, indent=2) + "\n", encoding="utf-8")
            dest = f"{HUB_DIR}/{p.name}"
            run(adb, "shell", "cp", dest, dest + ".bak", check=False)
            run(adb, "push", str(staged), dest)
            print(f"Pushed {p.name} -> {dest}")
    if prune:
        # Only after every plan above was pushed.  A plan that is on the hub but not in tools/plans (deleted or
        # renamed on the PC) is moved to NAME.json.bak, so it stops showing in the Path menu but is not lost.
        keep = {p.name for p in paths}
        for n in hub_names(adb):
            if n not in keep:
                run(adb, "shell", "mv", "-f", f"{HUB_DIR}/{n}", f"{HUB_DIR}/{n}.bak")
                print(f"Retired {n} (not in tools/plans) -> {n}.bak")
    if not no_points:
        push_points(adb)
    if dead:
        print(f"WARNING: {dead} link(s) to points that are not in points.js; the robot refuses those plans at init.")


def hub_names(adb):
    r = run(adb, "shell", "ls", HUB_DIR, check=False)
    return sorted(n.strip() for n in r.stdout.splitlines() if n.strip().endswith(".json"))


def pull():
    adb = adb_path()
    names = hub_names(adb)
    if not names:
        print("No plans on the hub.")
        return
    LOCAL.mkdir(parents=True, exist_ok=True)
    for n in names:
        run(adb, "pull", f"{HUB_DIR}/{n}", str(LOCAL / n))
        print(f"Pulled {n} -> {(LOCAL / n).relative_to(ROOT)}")


def list_plans():
    names = hub_names(adb_path())
    print("\n".join(names) if names else "No plans on the hub.")


def delete(name):
    adb = adb_path()
    name = name[:-5] if name.endswith(".json") else name
    run(adb, "shell", "rm", f"{HUB_DIR}/{name}.json")
    print(f"Deleted {name}.json from the hub")


def main():
    args = sys.argv[1:]
    if not args or args[0] in ("-h", "--help"):
        print(__doc__)
    elif args[0] == "push":
        push(args[1:])
    elif args[0] == "push-points":
        push_points()
    elif args[0] == "usage":
        usage()
    elif args[0] == "pull":
        pull()
    elif args[0] == "list":
        list_plans()
    elif args[0] == "delete" and len(args) == 2:
        delete(args[1])
    else:
        fail("unknown command; run with --help")


if __name__ == "__main__":
    main()
