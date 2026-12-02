#!/usr/bin/env python3
"""Move autonomous plans between the PC (tools/plans/*.json) and the Control Hub
(/sdcard/FIRST/auto_plans/*.json) over ADB.  Plans are made in tools/planner/index.html.

  python tools/plan_push.py push [FILE ...]   copy plans to the hub (default: every tools/plans/*.json);
                                              an existing plan on the hub is kept as NAME.json.bak
  python tools/plan_push.py pull              copy every plan on the hub into tools/plans/
  python tools/plan_push.py list              list the plans on the hub
  python tools/plan_push.py delete NAME       remove a plan from the hub (NAME without .json)

The PC must be on the hub's Wi-Fi.  After a push, the plan shows up in the auto menu's Path item
(go to the item and press left/right: the list is re-read then).
"""
import json
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from shotcal import find_adb  # noqa: E402  (same adb lookup as the other tools)

ROOT = Path(__file__).resolve().parent.parent
LOCAL = ROOT / "tools" / "plans"
HUB_DIR = "/sdcard/FIRST/auto_plans"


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


def check_plan(path):
    """The same required fields the robot checks, so a typo is caught here and not at init."""
    try:
        plan = json.loads(path.read_text(encoding="utf-8"))
        sp = plan["startPose"]
        for k in ("x", "y", "headingDeg"):
            float(sp[k])
        if not isinstance(plan["blocks"], list):
            raise ValueError("blocks is not a list")
    except Exception as e:  # noqa: BLE001
        fail(f"{path.name} is not a valid plan: {e}")


def push(files):
    paths = [Path(f) for f in files] or sorted(LOCAL.glob("*.json"))
    if not paths:
        fail(f"no plans to push (looked in {LOCAL.relative_to(ROOT)})")
    for p in paths:
        if not p.exists():
            fail(f"{p} not found")
        check_plan(p)
    adb = adb_path()
    run(adb, "shell", "mkdir", "-p", HUB_DIR)
    for p in paths:
        dest = f"{HUB_DIR}/{p.name}"
        run(adb, "shell", "cp", dest, dest + ".bak", check=False)
        run(adb, "push", str(p), dest)
        print(f"Pushed {p.name} -> {dest}")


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
