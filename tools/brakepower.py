#!/usr/bin/env python3
"""Pull and summarise a "Brake Power Test" run (util/BrakePowerTestOpMode).

  python tools/brakepower.py              pull the newest run from the hub and summarise it
  python tools/brakepower.py --csv FILE   summarise a local file

Runs are kept in BiobuzzLogs/brake_runs/ (CSVs git-ignored).
"""
import argparse
import csv
import subprocess
import sys
from pathlib import Path

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parent))
from shotcal import find_adb  # noqa: E402

from datarepo import data_dir  # noqa: E402  (the BiobuzzLogs repo, next to this one)
RUNS = data_dir("brake_runs")
HUB_DIR = "/sdcard/FIRST/brake_test"
SKIP_S = 0.03       # as the opmode: the command takes a moment to act
MIN_SPEED = 25.0    # as the opmode: deceleration is measured down to this speed (in/s)


def fail(msg):
    print("brakepower: " + msg, file=sys.stderr)
    sys.exit(1)


def pull():
    exe = find_adb()
    if not exe:
        fail("adb not found, or use --csv FILE")
    subprocess.run([exe, "connect", "192.168.43.1:5555"], capture_output=True, timeout=15)
    r = subprocess.run([exe, "shell", "ls", HUB_DIR], capture_output=True, text=True, timeout=15)
    names = sorted(n for n in r.stdout.split() if n.endswith(".csv"))
    if r.returncode != 0 or not names:
        fail("no runs in " + HUB_DIR + " (on the hub's Wi-Fi? has the test been run?)")
    RUNS.mkdir(exist_ok=True)
    dest = RUNS / names[-1]
    r = subprocess.run([exe, "pull", HUB_DIR + "/" + names[-1], str(dest)], capture_output=True, text=True, timeout=60)
    if r.returncode != 0:
        fail("adb pull failed: " + (r.stderr or r.stdout).strip())
    print(f"Pulled {names[-1]}")
    return dest


def slope(samples):
    """Deceleration (in/s^2, + = slowing): least-squares slope of speed against time."""
    pts = [(t, v) for t, v in samples if t >= SKIP_S and v >= MIN_SPEED]
    n = len(pts)
    if n < 3:
        return None
    mt = sum(t for t, _ in pts) / n
    mv = sum(v for _, v in pts) / n
    var = sum((t - mt) ** 2 for t, _ in pts)
    return -sum((t - mt) * (v - mv) for t, v in pts) / var if var else None


def summarise(path):
    trials = {}
    with open(path, newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            if row.get("phase") == "test" and row.get("volts"):
                trials.setdefault(int(row["trial"]), []).append(row)
    if not trials:
        fail(f"{path} has no test rows")
    table = {}
    print(f"\n{'setting':<15} {'dir':<5} {'from':>5} {'to':>5} {'time':>5} {'dist':>5} {'decel':>6} {'volts':>5}")
    print(f"{'':<15} {'':<5} {'in/s':>5} {'in/s':>5} {'s':>5} {'in':>5} {'in/s2':>6}")
    for _, rows in sorted(trials.items()):
        t0 = float(rows[0]["t_s"])
        samples = [(float(r["t_s"]) - t0, float(r["speed"])) for r in rows]
        d = slope(samples)
        name, way = rows[0]["setting"], "fwd" if int(rows[0]["dir"]) > 0 else "back"
        table.setdefault(name, {})[way] = d
        dist = abs(float(rows[-1]["x"]) - float(rows[0]["x"]))
        print(f"{name:<15} {way:<5} {samples[0][1]:>5.1f} {samples[-1][1]:>5.1f} {samples[-1][0]:>5.2f} {dist:>5.1f} "
              f"{'-' if d is None else format(d, '.0f'):>6} {float(rows[0]['volts']):>5.1f}")
    print(f"\n{'setting':<15} {'fwd':>6} {'back':>6}   (deceleration, in/s2)")
    for name, ways in table.items():
        cells = ["-" if ways.get(w) is None else format(ways[w], ".0f") for w in ("fwd", "back")]
        print(f"{name:<15} {cells[0]:>6} {cells[1]:>6}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--csv", type=Path, help="summarise a local file instead of pulling from the hub")
    args = ap.parse_args()
    if args.csv and not args.csv.exists():
        fail(f"{args.csv} not found")
    summarise(args.csv or pull())


if __name__ == "__main__":
    main()
