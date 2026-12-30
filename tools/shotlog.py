#!/usr/bin/env python3
"""Pull and plot the per-loop shooter log (util/ShooterLog.java).

Every opmode run that uses BiobuzzRobot writes one CSV row per loop to
/sdcard/FIRST/shooter_log/<OpMode>_<yyyyMMdd-HHmmss>.csv on the Control Hub (newest 10 kept).
This tool pulls one into BiobuzzLogs/logs/ (raw data; the CSV is git-ignored) and writes BiobuzzLogs/web/<name>.html
(generated pages, committed): flywheel
target, commanded and actual RPM over time, with gate-open periods shaded, boost and ramp periods
marked, and the ball count.  Hover for every value in that loop, including why a shot was blocked.
It also prints a summary: loop time, and for each ball fired, how far the flywheel dipped and how
long it took to get back within tolerance.

Every run also rewrites BiobuzzLogs/web/index.html: a list of every log page in BiobuzzLogs/web/ (newest
first) with its opmode, date, time, duration and loop count, each linking to its page.  A CSV in
BiobuzzLogs/logs/ with no page yet gets its page made first.

Usage:
  python tools/shotlog.py              pull every hub log not yet in BiobuzzLogs/logs (and the newest again,
                                       in case it was still being written), plot them, summarise the
                                       newest, update the index
  python tools/shotlog.py --list       list the logs on the hub
  python tools/shotlog.py --file NAME  pull and plot that log, update the index
  python tools/shotlog.py --csv FILE   plot a local CSV (no ADB), update the index
  python tools/shotlog.py --index      only make missing pages and rewrite the index (no ADB)
  python tools/shotlog.py --stops PLAN also print each stop against the plan's gotos (top speed, where
                                       braking started, overshoot, where it came to rest; FULL_LOG only),
                                       e.g. --stops TEST-BrakeStops; works with --csv and --file too
  python tools/shotlog.py --rebuild    remake every page that has its CSV (after a plot change), then
                                       the index (no ADB)
"""

import argparse
import csv
import html
import json
import re
import subprocess
from datetime import datetime
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from shotcal import find_adb  # noqa: E402  (same ADB lookup as shotcal.py)

ROOT = Path(__file__).resolve().parent.parent
from datarepo import REPO, data_dir  # noqa: E402  (the BiobuzzLogs repo, next to this one)
LOGS = data_dir("logs")   # raw data: CSVs, summaries, events/
WEB = data_dir("web")     # generated pages: one per log, and the index
HUB_DIR = "/sdcard/FIRST/shooter_log"
INDEX = WEB / "index.html"


def page_path(src):
    """The page for a log CSV: web/<name>.html."""
    return WEB / (Path(src).stem + ".html")


def is_shooter_log(path):
    """True if the CSV has the shooter log header (not empty, not e.g. a calibration CSV left in logs/)."""
    with open(path, newline="") as f:
        return "shooter_mode" in f.readline()
RPM_TOLERANCE = 200          # ShooterSubsystem.RPM_TOLERANCE (isAtSpeed)
NUMERIC = ["t_s", "dt_ms", "target_rpm", "command_rpm", "actual_rpm", "rpm_err", "ramping", "boosting",
           "at_speed", "ready", "gate_pos", "gate_open", "balls", "shoot_held", "dist_in", "hood_horiz_deg",
           "aim_err_deg", "volts", "power", "ff_power", "i_power"]
# Turret, odometry and timing columns: only in a FULL_LOG file (ShooterLog.Mode, 2026-11-30); a TINY_LOG file or an
# older log without them gets no turret panel.
TURRET = ["tur_target", "tur_actual", "tur_want", "tur_power", "tur_p", "tur_i", "tur_d", "tur_ks", "tur_ff",
          "tur_rate_trans", "tur_rate_rot", "tur_flip", "x", "y", "heading_deg", "vx", "vy", "omega",
          "pose_age_ms", "pose_update_ms", "log_ms",
          "hive_tilt_deg", "hive_up", "hive_seen", "hive_check", "hive_checks",
          "drive_limit", "drive_target", "drive_braking", "hive_roll", "hive_mirrored",
          "sched_ms", "drive_ms", "shooter_ms", "intake_ms", "vision_ms", "tel_ms", "sh_read_ms", "sh_out_ms", "in_read_ms", "in_out_ms", "cpu_c", "cpu_mhz", "gc_n", "gc_ms",
          "cam_fps"]
# Intake and transfer motor columns (2026-12-09, looking for nectar jams): older logs lack them and get no intake panel.
INTAKE = ["intake_power", "intake_tps", "intake_amps", "transfer_power", "transfer_tps",
          "auto_eject"]   # auto_eject since 2026-12-09; older logs lack it


def fail(msg):
    print("shotlog: " + msg, file=sys.stderr)
    sys.exit(1)


def adb():
    exe = find_adb()
    if not exe:
        fail("adb not found (set sdk.dir in local.properties or ANDROID_HOME), or use --csv FILE")
    subprocess.run([exe, "connect", "192.168.43.1:5555"], capture_output=True, timeout=15)
    return exe


def hub_files(exe):
    r = subprocess.run([exe, "shell", "ls", HUB_DIR], capture_output=True, text=True, timeout=15)
    if r.returncode != 0:
        fail("can't list " + HUB_DIR + " (on the hub's Wi-Fi? any opmode run yet?):\n"
             + (r.stderr or r.stdout).strip())
    names = [n.strip() for n in r.stdout.split() if n.strip().endswith(".csv")]
    # Names end in _yyyyMMdd-HHmmss.csv, so sort by that stamp across opmodes.
    return sorted(names, key=lambda n: n.rsplit("_", 1)[-1])


def hub_summaries(exe):
    """Loop summary files (util/LoopSummary, written at the end of a run, also with the log OFF), oldest first."""
    r = subprocess.run([exe, "shell", "ls", HUB_DIR], capture_output=True, text=True, timeout=15)
    names = [n.strip() for n in r.stdout.split() if n.strip().endswith(".summary.txt")]
    return sorted(names, key=lambda n: n.rsplit("_", 1)[-1])


def read_summary(path):
    d = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        if " = " in line:
            k, v = line.split(" = ", 1)
            d[k.strip()] = v.strip()
    return d


def print_summary(name, d):
    f = lambda k: float(d.get(k, -1))
    print(f"{name}: {d.get('opmode', '?')}, {d.get('loops', '?')} loops over {d.get('duration_s', '?')} s")
    print("  loop: mean %.1f  median %.0f  p90 %.0f  p99 %.0f  worst %.0f ms;  over 40 / 60 / 100 ms: %s / %s / %s"
          % (f("loop_mean_ms"), f("loop_p50_ms"), f("loop_p90_ms"), f("loop_p99_ms"), f("loop_worst_ms"),
             d.get("loops_over_40ms"), d.get("loops_over_60ms"), d.get("loops_over_100ms")))
    print("  split (mean ms): scheduler %.1f (shooter %.1f [reads %.1f, writes %.1f], intake %.1f [reads %.1f, writes %.1f], vision %.1f) + drive %.1f + telemetry %.1f"
          % (f("sched_ms"), f("shooter_ms"), f("sh_read_ms"), f("sh_out_ms"), f("intake_ms"), f("in_read_ms"),
             f("in_out_ms"), f("vision_ms"), f("drive_ms"), f("tel_ms")))
    print("  hub: cpu %.1f -> %.1f C (max %.1f), lowest clock %.0f MHz, garbage collections %s (%s ms), camera %.1f fps"
          % (f("cpu_c_start"), f("cpu_c_end"), f("cpu_c_max"), f("cpu_mhz_min"), d.get("gc_count"), d.get("gc_ms"), f("cam_fps_mean")))


EVENTS_HUB_DIR = "/sdcard/FIRST/auto_events"
BLOCK_EVENTS = ("shoot", "collect", "jiggle", "prune", "waithive", "waithivedown", "hiverise")
MEASURED_JS = ROOT / "tools" / "planner" / "measured.js"


def drive_time(length, v=65.0, accel=40.0, decel=90.0, settle=0.1):
    """Stinger's drive-time estimate (tools/planner/field.js gotoTime; check.py has the same copy)."""
    import math
    if length < 0.5:
        return 0.0
    up, down = v * v / (2 * accel), v * v / (2 * decel)
    if up + down <= length:
        return v / accel + v / decel + (length - up - down) / v + settle
    peak = math.sqrt(2 * length * accel * decel / (accel + decel))
    return peak / accel + peak / decel + settle


def median(xs):
    xs = sorted(xs)
    n = len(xs)
    return None if not n else xs[n // 2] if n % 2 else (xs[n // 2 - 1] + xs[n // 2]) / 2


def times(write=False):
    """Step 3 (2026-12-14): measured block times from every auto event log in BiobuzzLogs/logs/events, against Stinger's
    estimate.  --write stores them in tools/planner/measured.js, which Stinger, The Hive and check.py then use in place
    of their built-in SHOOT_S / SPINUP_S / collect times."""
    import csv
    files = sorted((LOGS / "events").glob("*.events.csv"))
    spin, shoot, feed, coll_full, coll_n, gotos = [], [], [], [], 0, []
    for path in files:
        with open(path, newline="", encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
        spin_s, prev = None, None
        for r in rows:
            ev, ms = r.get("event"), r.get("ms") or ""
            ms = float(ms) / 1000 if ms.replace(".", "").isdigit() else None
            t = float(r["t_s"] or 0)
            if ev == "spinup" and ms is not None:
                spin.append(ms)
                spin_s = ms
            elif ev == "shoot" and ms is not None:
                note = r.get("note", "")
                m = re.search(r"balls (\d+)>", note)
                if m and int(m.group(1)) > 0 and (spin_s is None or t - ms >= spin_s):   # after spin-up: the volley alone
                    shoot.append(ms)
                    fm = re.search(r"feed (\d+)", note)
                    if fm:
                        feed.append(int(fm.group(1)) / 1000)
            elif ev == "collect" and ms is not None:
                coll_n += 1
                if r["how"] == "full":
                    coll_full.append(ms)
            elif ev == "goto" and ms is not None and prev is not None and r.get("tx"):
                import math
                d = math.hypot(float(r["tx"]) - prev[0], float(r["ty"]) - prev[1])
                if r["how"] in ("arrived", "stopped"):
                    gotos.append((d, ms, drive_time(d)))
            if r.get("x"):
                prev = (float(r["x"]), float(r["y"]))
    print(f"{len(files)} auto event log(s) in BiobuzzLogs/logs/events")
    def line(name, xs, now):
        if xs:
            print(f"  {name:28s} n {len(xs):3d}  median {median(xs):5.2f} s  (min {min(xs):.2f}, max {max(xs):.2f})"
                  f"   Stinger now {now}")
        else:
            print(f"  {name:28s} no data yet   Stinger now {now}")
    line("spin-up (START -> at speed)", spin, "2.0 s (SPINUP_S)")
    line("volley (shoot block)", shoot, "1.5 s (SHOOT_S) + spin-up wait")
    line("  of which aim + first feed", feed, "-")
    line("collect that filled", coll_full, "its full timeout")
    if coll_n:
        print(f"  collects that filled: {len(coll_full)} of {coll_n}")
    if gotos:
        err = [ms - est for _, ms, est in gotos]
        print(f"  gotos (straight-line estimate): n {len(gotos)}, actual - estimate median {median(err):+.2f} s,"
              f" mean {sum(err) / len(err):+.2f} s  (curved routes read long: the log has no via points)")
    if not write:
        if spin or shoot or coll_full:
            print("  (--times --write stores these in tools/planner/measured.js for Stinger, The Hive and check.py)")
        return
    data = {"updated": datetime.now().strftime("%Y-%m-%d %H:%M"), "logs": len(files),
            "spinupS": round(median(spin), 2) if len(spin) >= 3 else None,
            "shootS": round(median(shoot), 2) if len(shoot) >= 3 else None,
            "collectFullS": round(median(coll_full), 2) if len(coll_full) >= 3 else None,
            "collectFullRate": round(len(coll_full) / coll_n, 2) if coll_n >= 3 else None,
            "n": {"spinup": len(spin), "shoot": len(shoot), "collect": coll_n, "goto": len(gotos)}}
    write_measured(data)
    print(f"Wrote {MEASURED_JS} (a value needs 3 samples or more, else null = Stinger's built-in time)")


def write_measured(data):
    MEASURED_JS.write_text(
        "// Block times measured on the robot (auto event logs), written by `python tools/shotlog.py --times --write`.\n"
        "// null = not enough data: Stinger, The Hive (field.js) and check.py use their built-in times.  Commit it.\n"
        "(function (root) {\nconst M = " + json.dumps(data, indent=1) + ";\n"
        "if (typeof module !== 'undefined' && module.exports) module.exports = M; else root.MEASURED_TIMES = M;\n"
        "})(typeof window !== 'undefined' ? window : this);\n", encoding="utf-8")


def print_events(path):
    """One auto event log (util/AutoEventLog): one line per goto / hive check, flagging the ones to look at."""
    import csv
    print(f"{path.name}:")
    with open(path, newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            ev = r.get("event")
            if ev == "plan":
                print(f"  {float(r['t_s']):6.2f}  plan {r['label']} {r['how']}".rstrip())
            elif ev == "goto":
                err = float(r["err_in"] or 0)
                flag = ""
                if r["how"] == "timed out":
                    flag = "  <-- TIMED OUT"
                elif r["how"] == "stopped" and err > 1.5:
                    flag = "  <-- stopped short"
                print(f"  {float(r['t_s']):6.2f}  goto {r['label'][:22]:22s} {r['how']:13s} {int(r['ms'] or 0):5d} ms"
                      f"  at ({float(r['x']):5.1f},{float(r['y']):5.1f},{float(r['h']):4.0f})"
                      f"  target ({float(r['tx']):5.1f},{float(r['ty']):5.1f},{float(r['th']):4.0f})"
                      f"  off {err:4.1f} in {r['note']}{flag}".rstrip())
            elif ev == "hive":
                print(f"  {float(r['t_s']):6.2f}  hive check: {r['how']} ({r['note']})"
                      f" at ({float(r['x']):5.1f},{float(r['y']):5.1f})")
            elif ev == "spinup":
                print(f"  {float(r['t_s']):6.2f}  flywheel at speed {int(r['ms'] or 0)} ms after START ({r['note']})")
            elif ev in BLOCK_EVENTS:   # plan/LoggedCommand (2026-12-14)
                flag = "  <-- TIMED OUT" if r["how"] == "timed out" else ""
                print(f"  {float(r['t_s']):6.2f}  {ev:8s} {r['label'][:14]:14s} {r['how']:9s} {int(r['ms'] or 0):5d} ms"
                      f"  at ({float(r['x'] or 0):5.1f},{float(r['y'] or 0):5.1f})  {r['note']}{flag}".rstrip())


def pull_events(exe, show_all=False):
    """Pull the auto event logs we don't have yet into BiobuzzLogs/logs/events and print the new ones."""
    r = subprocess.run([exe, "shell", "ls", EVENTS_HUB_DIR], capture_output=True, text=True, timeout=15)
    names = sorted((n.strip() for n in r.stdout.split() if n.strip().endswith(".events.csv")),
                   key=lambda n: n.rsplit("_", 1)[-1])
    dest_dir = LOGS / "events"   # its own folder, so the shooter-log globs (*.csv) never see them
    dest_dir.mkdir(parents=True, exist_ok=True)
    new = []
    for n in names:
        dest = dest_dir / n
        if not dest.exists():
            r = subprocess.run([exe, "pull", EVENTS_HUB_DIR + "/" + n, str(dest)], capture_output=True, text=True,
                               timeout=60)
            if r.returncode == 0:
                new.append(n)
    shown = names if show_all else new
    for n in shown:
        print_events(dest_dir / n)
    if not shown:
        print("no new auto event logs" if names else "no auto event logs on the hub")


def pull_summaries(exe, show_all=False):
    """Pull the summaries we don't have yet into BiobuzzLogs/logs and print the new ones (all of them with show_all)."""
    names = hub_summaries(exe)
    LOGS.mkdir(parents=True, exist_ok=True)
    new = []
    for n in names:
        dest = LOGS / n
        if not dest.exists():
            r = subprocess.run([exe, "pull", HUB_DIR + "/" + n, str(dest)], capture_output=True, text=True, timeout=60)
            if r.returncode == 0:
                new.append(n)
    shown = names if show_all else new
    for n in shown:
        print_summary(n, read_summary(LOGS / n))
    if not shown:
        print("no new loop summaries" if names else "no loop summaries on the hub")
    return names


def pull(exe, name):
    LOGS.mkdir(parents=True, exist_ok=True)
    dest = LOGS / name
    r = subprocess.run([exe, "pull", HUB_DIR + "/" + name, str(dest)], capture_output=True, text=True, timeout=60)
    if r.returncode != 0:
        fail("adb pull failed:\n" + (r.stderr or r.stdout).strip())
    print(f"Pulled {name} -> {dest.relative_to(REPO.parent)}")
    return dest


def read_rows(path):
    """Rows as dicts; numeric columns as floats.  A short or bad row (the last one may be cut off) is skipped."""
    rows, skipped = [], 0
    with open(path, newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            try:
                if None in row.values() or None in row:
                    raise ValueError("short row")
                if "hood_deg" in row:       # before 2026-12-30: degrees from vertical
                    row["hood_horiz_deg"] = f"{90 - float(row.pop('hood_deg')):.1f}"
                for k in NUMERIC:
                    row[k] = float(row[k]) if k in row else 0.0   # older logs lack newer columns
                for k in TURRET + INTAKE:
                    if k in row:
                        row[k] = float(row[k])
                rows.append(row)
            except (KeyError, ValueError, TypeError):
                skipped += 1
    if skipped:
        print(f"  ({skipped} incomplete row(s) skipped)")
    return rows


def fit_feedforward(rows):
    """Fit volts = KS + KV * rpm from the steady stretches (ShooterSubsystem.FLYWHEEL_KS / KV).

    Steady: not boosting or ramping, gate closed, the speed within 64 RPM (one reading step) of
    where it is 0.3 s later.  There P and I have settled, so the volts applied (power x battery)
    are what that speed needs, whatever the gains.  Logs from before the power column was added
    have no data for it.
    """
    pts = []
    j = 0
    for i, r in enumerate(rows):
        # Skip full power: the motor can't give more, so it says nothing about what the speed needs.
        if (r["boosting"] or r["ramping"] or r["gate_open"] or r["power"] <= 0 or r["power"] >= 0.99
                or r["volts"] <= 0):
            continue
        while j < len(rows) and rows[j]["t_s"] < r["t_s"] + 0.3:
            j += 1
        if j >= len(rows):
            break
        later = rows[j]
        if later["boosting"] or later["gate_open"] or abs(later["actual_rpm"] - r["actual_rpm"]) > 64:
            continue
        pts.append((r["actual_rpm"], r["power"] * r["volts"]))
    if len(pts) < 50:
        print("Feedforward fit: not enough steady data" + ("" if any(r["power"] for r in rows)
                                                            else " (no power column in this log)"))
        return
    n = len(pts)
    mx = sum(x for x, _ in pts) / n
    my = sum(y for _, y in pts) / n
    sxx = sum((x - mx) ** 2 for x, _ in pts)
    # Separate KS and KV only from a real spread of targets (the speed reading alone wanders a few
    # hundred RPM around one target, which gives nonsense).  Otherwise keep the current KS and
    # give the KV that makes the feedforward right at this speed.
    targets = [r["command_rpm"] for r in rows if r["command_rpm"] > 0 and not r["ramping"]]
    spread = (max(targets) - min(targets)) if targets else 0
    if spread < 800:
        ks_now = current_ks(float(rows[0].get("wheel_mm") or 50) == 72)
        print(f"Feedforward ({n} steady rows near {mx:.0f} rpm, needs {my:.2f} V there; targets only "
              f"span {spread:.0f} rpm, too little to fit KS): with FLYWHEEL_KS = {ks_now:.2f} V, "
              f"FLYWHEEL_KV = {(my - ks_now) / mx:.5f} V/rpm")
        return
    kv = sum((x - mx) * (y - my) for x, y in pts) / sxx
    ks = my - kv * mx
    lo, hi = min(x for x, _ in pts), max(x for x, _ in pts)
    print(f"Feedforward fit ({n} steady rows, {lo:.0f}-{hi:.0f} rpm): FLYWHEEL_KS = {ks:.2f} V, "
          f"FLYWHEEL_KV = {kv:.5f} V/rpm")


SHOOTER_JAVA = ROOT / "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShooterSubsystem.java"


def current_ks(v2=False):
    """FLYWHEEL_KS as it is in ShooterSubsystem.java now (0.5 if it can't be read)."""
    try:
        m = re.search(r"FLYWHEEL_KS\s*=\s*byVersion\(\s*([-\d.]+)\s*,\s*([-\d.]+)\s*\)",
                      SHOOTER_JAVA.read_text(encoding="utf-8"))
        return float(m.group(2 if v2 else 1))
    except (OSError, AttributeError, ValueError):
        return 0.5

def summary(rows):
    if not rows:
        fail("no rows in the log (did the opmode get past START?)")
    dur = rows[-1]["t_s"] - rows[0]["t_s"]
    dts = [r["dt_ms"] for r in rows[1:] if r["dt_ms"] > 0]
    print(f"\n{len(rows)} rows over {dur:.1f} s;  loop {sum(dts) / len(dts):.1f} ms mean, "
          f"{max(dts):.0f} ms worst" if dts else f"\n{len(rows)} rows")
    ages = sorted(r["pose_age_ms"] for r in rows if r.get("pose_age_ms", 0) > 0)
    if ages:
        ups = [r["pose_update_ms"] for r in rows if "pose_update_ms" in r]
        med = ages[len(ages) // 2]
        print(f"Pose age at the turret: {med:.1f} ms median, {ages[int(0.95 * (len(ages) - 1))]:.1f} ms p95 "
              f"(drive update {sum(ups) / len(ups):.1f} ms mean);  TURRET_LATENCY_S ~ {med / 1000:.3f}")

    logs = sorted(r["log_ms"] for r in rows if r.get("log_ms", 0) > 0)
    if logs:
        print(f"Writing the log: {sum(logs) / len(logs):.2f} ms per loop mean, {logs[len(logs) // 2]:.2f} median, "
              f"{logs[-1]:.1f} worst")

    opens = sum(1 for a, b in zip(rows, rows[1:]) if b["gate_open"] and not a["gate_open"])
    print(f"Gate opened {opens} time(s)")
    if rows and "sched_ms" in rows[0]:
        # where the loop time goes (LoopProfiler): means, then what dt_ms leaves unaccounted for
        n = len(rows) - 1
        def mean(k): return sum(r[k] for r in rows[1:]) / n
        dts = [r["dt_ms"] for r in rows[1:]]
        known = {k: mean(k) for k in ("sched_ms", "drive_ms", "tel_ms")}
        logms = mean("log_ms") if "log_ms" in rows[0] else 0.0
        other = mean("dt_ms") - known["sched_ms"] - known["drive_ms"] - known["tel_ms"] - logms
        print("Loop time split (mean ms): loop %.1f = scheduler %.1f (shooter %.1f, intake %.1f, vision %.1f, the rest %.1f) + drive %.1f + telemetry %.1f + log %.1f + OUTSIDE OUR CODE %.1f"
              % (mean("dt_ms"), known["sched_ms"], mean("shooter_ms"), mean("intake_ms"), mean("vision_ms"),
                 known["sched_ms"] - mean("shooter_ms") - mean("intake_ms") - mean("vision_ms"),
                 known["drive_ms"], known["tel_ms"], logms, other))
        if "sh_read_ms" in rows[0]:
            print("  inside those: shooter reads (hub bulk read) %.1f, shooter writes %.1f, intake sensor reads %.1f, intake writes %.1f"
                  % (mean("sh_read_ms"), mean("sh_out_ms"), mean("in_read_ms"), mean("in_out_ms")))
        first, last = rows[1], rows[-1]
        print("Hub: cpu %.1f -> %.1f C, clock %.0f -> %.0f MHz, garbage collections %d (%.0f ms) during the run, camera %.1f fps"
              % (first["cpu_c"], last["cpu_c"], first["cpu_mhz"], min(r["cpu_mhz"] for r in rows[1:] if r["cpu_mhz"] > 0) if any(r["cpu_mhz"] > 0 for r in rows[1:]) else -1,
                 last["gc_n"] - first["gc_n"], last["gc_ms"] - first["gc_ms"], last["cam_fps"]))
        slow = sorted(rows[1:], key=lambda r: -r["dt_ms"])[:5]
        print("Slowest loops (dt / scheduler / shooter / intake / vision / drive / previous telemetry / outside):")
        for r in slow:
            out = r["dt_ms"] - r["sched_ms"] - r["drive_ms"] - r["tel_ms"] - r.get("log_ms", 0)
            print("  t %5.1f s: %5.0f / %5.1f / %4.1f / %4.1f / %4.1f / %4.1f / %4.1f / %5.1f"
                  % (r["t_s"], r["dt_ms"], r["sched_ms"], r["shooter_ms"], r["intake_ms"], r["vision_ms"], r["drive_ms"], r["tel_ms"], out))
    if rows and "hive_checks" in rows[0]:
        # each checkHive block that ran (the count went up): what it decided and what the camera saw then
        prev = rows[0]["hive_checks"]
        for r in rows[1:]:
            if r["hive_checks"] > prev:
                res = {1: "UP", 0: "TIPPED / not seen"}.get(int(r["hive_check"]), "?")
                print(f"checkHive at {r['t_s']:.1f} s: {res}  (tilt {r['hive_tilt_deg']:.1f} deg, cluster seen {int(r['hive_seen'])})")
            prev = r["hive_checks"]
        seen = sum(1 for r in rows if r["hive_seen"]) / len(rows)
        print(f"Hive cluster seen {seen:.0%} of the run; {int(rows[-1]['hive_checks'])} checkHive block(s) ran")
    if rows and "hive_side" in rows[0]:   # since 2026-12-26: which side of the hive the tilt came from, and its roll
        for side in ("AUDIENCE", "SCORING"):
            rolls = sorted(abs(r["hive_roll"]) for r in rows if r["hive_side"] == side)
            if rolls:
                print(f"Hive side {side}: {len(rolls) / len(rows):.0%} of the run, |roll| median {rolls[len(rolls) // 2]:.0f}"
                      f", p95 {rolls[int(len(rolls) * 0.95)]:.0f}, max {rolls[-1]:.0f} deg (90 is rejected)")
        prev = ""
        for r in rows:
            if r["hive_side"] and r["hive_side"] != prev:
                if prev:
                    print(f"  {r['t_s']:6.2f}  hive side now {r['hive_side']}, roll {r['hive_roll']:.0f}, tilt {r['hive_tilt_deg']:.1f}"
                          f", at ({r['x']:.0f},{r['y']:.0f})")
                prev = r["hive_side"]
        print(f"Mirrored tilt ignored in {sum(1 for r in rows if r['hive_mirrored']) / len(rows):.1%} of the loops")

    fit_feedforward(rows)

    # Balls fired: the count drops while shoot is held.  The count is debounced, so the drop is
    # usually seen after the gate has already closed again (SPINUP), not while SHOOTING.  Each drop is
    # timed from the gate opening that let the ball(s) out, the last one before the drop.
    shots = []
    for i in range(1, len(rows)):
        drop = rows[i - 1]["balls"] - rows[i]["balls"]
        if drop > 0 and rows[i]["shoot_held"]:
            j = i
            while j > 0 and not (rows[j]["gate_open"] and not rows[j - 1]["gate_open"]):
                j -= 1
            shots.append((j, drop))
    if not shots:
        print("No balls fired.")
        return
    print(f"\n{'shot':>4} {'balls':>5} {'gate t':>7} {'target':>7} {'lowest':>7} {'dip':>6} {'back in tol':>12}")
    for n, (i, drop) in enumerate(shots):
        t0 = rows[i]["t_s"]
        # Up to 1 s after the gate opened, but not into the next shot's dip.
        t_end = min(t0 + 1.0, rows[shots[n + 1][0]]["t_s"] if n + 1 < len(shots) else t0 + 1.0)
        window = [r for r in rows[i:] if r["t_s"] < t_end] or [rows[i]]
        low = min(window, key=lambda r: r["actual_rpm"])
        back = "-"
        left = False
        for r in rows[i:]:
            if r["t_s"] - t0 > 3.0:
                back = "> 3 s"
                break
            if abs(r["rpm_err"]) >= RPM_TOLERANCE:
                left = True
            elif left:
                back = f"{r['t_s'] - t0:.2f} s"
                break
        if not left:
            back = "stayed in"
        print(f"{n + 1:>4} {drop:>5.0f} {t0:>7.2f} {rows[i]['target_rpm']:>7.0f} {low['actual_rpm']:>7.0f} "
              f"{low['actual_rpm'] - rows[i]['target_rpm']:>+6.0f} {back:>12}")

PAGE = """<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Shooter Log</title>
<style>
  :root { --bg:#ffffff; --fg:#1f2328; --muted:#6b7280; --grid:#e5e7eb; --target:#9ca3af;
          --command:#2563eb; --actual:#dc2626; --balls:#7c3aed; --gate:rgba(22,163,74,.16);
          --boost:#f59e0b; --ramp:#8b5cf6; --volts:#0891b2; --tip:#111827; --tipfg:#f9fafb; }
  @media (prefers-color-scheme: dark) {
    :root:not([data-theme="light"]) { --bg:#0f1115; --fg:#e5e7eb; --muted:#9ca3af; --grid:#272b33;
      --target:#6b7280; --command:#60a5fa; --actual:#f87171; --balls:#a78bfa; --gate:rgba(74,222,128,.14);
      --boost:#fbbf24; --ramp:#a78bfa; --volts:#22d3ee; --tip:#f3f4f6; --tipfg:#111827; }
  }
  :root[data-theme="dark"] { --bg:#0f1115; --fg:#e5e7eb; --muted:#9ca3af; --grid:#272b33;
      --target:#6b7280; --command:#60a5fa; --actual:#f87171; --balls:#a78bfa; --gate:rgba(74,222,128,.14);
      --boost:#fbbf24; --ramp:#a78bfa; --volts:#22d3ee; --tip:#f3f4f6; --tipfg:#111827; }
  body { margin:0; padding:16px; background:var(--bg); color:var(--fg); font:14px system-ui,sans-serif; }
  h1 { font-size:18px; margin:0 0 4px; }  .sub { color:var(--muted); margin:0 0 12px; }
  .legend { display:flex; flex-wrap:wrap; gap:14px; margin:0 0 8px; color:var(--muted); }
  .legend i { display:inline-block; width:14px; height:3px; vertical-align:middle; margin-right:5px; }
  .legend b { display:inline-block; width:14px; height:10px; vertical-align:middle; margin-right:5px; }
  .frame { position:relative; border:1px solid var(--grid); border-radius:6px; overflow:hidden; }
  .wrap { overflow-x:auto; }
  .ax { position:absolute; top:0; pointer-events:none; }
  .ax.left { left:0; }  .ax.right { right:0; }
  svg text { fill:var(--muted); font-size:11px; }
  #tip { position:fixed; pointer-events:none; background:var(--tip); color:var(--tipfg); padding:6px 8px;
         border-radius:4px; font:12px ui-monospace,monospace; white-space:pre; display:none; z-index:2; }
  .ctl { margin:8px 0; color:var(--muted); }
</style></head><body>
<h1>Shooter log</h1>
<p class="sub">__NAME__ &middot; __ROWS__ loops over __DUR__ s. Scroll sideways; hover for the values in each loop.</p>
<div class="legend">
  <span><i style="background:var(--target)"></i>target m/s (wheel)</span>
  <span><i style="background:var(--command)"></i>commanded m/s</span>
  <span><i style="background:var(--actual)"></i>actual m/s</span>
  <span><i style="background:var(--balls)"></i>balls (right axis)</span>
  <span><b style="background:var(--gate)"></b>gate open</span>
  <span><b style="background:var(--boost)"></b>boost</span>
  <span><b style="background:var(--ramp)"></b>ramp</span>
  <span><i style="background:var(--volts)"></i>battery volts (lower panel)</span>
  <span><i style="background:var(--actual)"></i>intake speed, <i style="background:var(--command)"></i>intake power x max speed, <i style="background:var(--boost)"></i>intake amps (intake panel, newer logs)</span>
  <span><i style="background:var(--target)"></i>/<i style="background:var(--actual);margin-left:5px"></i>turret target / actual, <i style="background:var(--boost)"></i>error (bottom panels, newer logs)</span>
</div>
<div class="ctl">Zoom: <input id="zoom" type="range" min="20" max="400" value="80"> <span id="zl"></span> px per second</div>
<div class="frame">
  <div class="wrap" id="wrap"><svg id="plot"></svg></div>
  <svg id="axL" class="ax left"></svg>
  <svg id="axR" class="ax right"></svg>
</div>
<div id="tip"></div>
<script>
const R = __DATA__;
// Layout: RPM chart on top (balls on its right axis), battery volts panel below, one shared time axis.
// The value axes are drawn in two small SVGs pinned over the left and right edges of the scrolling
// chart, so they stay visible while scrolling sideways.
const M = {l:52, r:34, t:24};
const H1 = 400;                   // RPM chart bottom
const VT = H1 + 22, VB = VT + 90; // volts panel top / bottom
const R_TUR = R.length > 0 && 'tur_target' in R[0];
const TT = VB + 30, TB = TT + 150;  // turret angle panel
const ET = TB + 30, EB = ET + 100;  // turret error panel (+-10 deg, clipped)
const R_IN = R.length > 0 && 'intake_tps' in R[0];
const IT = (R_TUR ? EB : VB) + 30, IB = IT + 150;  // intake panel: speed (left axis), amps (right axis)
const BOT = R_IN ? IB : R_TUR ? EB : VB;            // bottom of the lowest panel
const H = BOT + 30;               // total (time labels below)
const svg = document.getElementById('plot'), tip = document.getElementById('tip');
const axL = document.getElementById('axL'), axR = document.getElementById('axR');
const t0 = R.length ? R[0].t_s : 0, tEnd = R.length ? R[R.length-1].t_s : 1;
let rpmMax = 1000;
for (const r of R) rpmMax = Math.max(rpmMax, r.target_rpm, r.command_rpm, r.actual_rpm);
rpmMax = Math.ceil(rpmMax * 1.08 / 500) * 500;
// The log is in flywheel RPM (as the speed loop is); the axis shows wheel speed, so V1 and V2 logs compare.
const MPS = Math.PI * __WHEEL__ / 60000;
// Volts: only the measured range (0 = not read yet), padded and rounded to 0.5 V.
const vs = R.map(r => r.volts).filter(v => v > 0);
let vMin = vs.length ? Math.min(...vs) : 11, vMax = vs.length ? Math.max(...vs) : 13;
vMin = Math.floor((vMin - 0.1) * 2) / 2; vMax = Math.ceil((vMax + 0.1) * 2) / 2;
if (vMax - vMin < 1) vMax = vMin + 1;
const vStep = vMax - vMin > 3 ? 1 : 0.5;
let tMin = 0, tMax = 1;
if (R_TUR) {
  for (const r of R) { r.tur_err = r.tur_target - r.tur_actual;
    tMin = Math.min(tMin, r.tur_target, r.tur_actual); tMax = Math.max(tMax, r.tur_target, r.tur_actual); }
  tMin = Math.floor(tMin / 45) * 45; tMax = Math.ceil(tMax / 45) * 45;
}
const YT = v => TT + (TB - TT) * (1 - (v - tMin) / (tMax - tMin));
// Intake panel: speed in ticks/s, symmetric about 0 (out is negative); the commanded power is drawn
// scaled to the fastest speed seen, so a jam shows as the red speed falling away from the blue power.
let inMax = 100, ampMax = 1;
if (R_IN) {
  for (const r of R) { inMax = Math.max(inMax, Math.abs(r.intake_tps)); ampMax = Math.max(ampMax, r.intake_amps); }
  inMax = Math.ceil(inMax * 1.1 / 500) * 500; ampMax = Math.ceil(ampMax);
  for (const r of R) r.intake_cmd = r.intake_power * inMax / 1.1;
}
const YI = v => IT + (IB - IT) * (0.5 - v / (2 * inMax));
const YA = v => IB - (IB - IT) * Math.max(0, v) / ampMax;
const YE = v => ET + (EB - ET) * (0.5 - Math.max(-10, Math.min(10, v)) / 20);
let pxs = 80, X;
const Y  = v => M.t + (H1 - M.t) * (1 - v / rpmMax);
const YB = v => M.t + (H1 - M.t) * (1 - v / 4.5);
const YV = v => VT + (VB - VT) * (1 - (v - vMin) / (vMax - vMin));
const NS = 'http://www.w3.org/2000/svg';
function el(n, a) { const e = document.createElementNS(NS, n); for (const k in a) e.setAttribute(k, a[k]); return e; }
function txt(parent, x, y, s, anchor, color) {
  const t = el('text', {x, y, 'text-anchor': anchor || 'start'});
  if (color) t.style.fill = color;
  t.textContent = s; parent.appendChild(t);
}
function bands(key, y, h, color) {
  let start = null;
  const out = [];
  R.forEach((r, i) => {
    const on = r[key] > 0;
    if (on && start === null) start = r.t_s;
    if ((!on || i === R.length - 1) && start !== null) { out.push([start, r.t_s]); start = null; }
  });
  for (const [a, b] of out) svg.appendChild(el('rect', {x: X(a), y, width: Math.max(1, X(b) - X(a)), height: h, fill: color}));
}
function line(key, color, w, yOf, step, skipZero) {
  let d = '';
  R.forEach(r => {
    if (skipZero && !(r[key] > 0)) return;
    const x = X(r.t_s).toFixed(1), y = yOf(r[key]).toFixed(1);
    if (!d) d = `M${x},${y}`;
    else d += step ? `H${x}V${y}` : `L${x},${y}`;
  });
  if (d) svg.appendChild(el('path', {d, fill: 'none', stroke: color, 'stroke-width': w, 'stroke-linejoin': 'round'}));
}
function draw() {
  const W = Math.max(document.getElementById('wrap').clientWidth - 2, M.l + M.r + (tEnd - t0) * pxs);
  X = t => M.l + (t - t0) * pxs;
  for (const s of [svg, axL, axR]) { s.setAttribute('height', H); s.replaceChildren(); }
  svg.setAttribute('width', W);
  axL.setAttribute('width', M.l); axR.setAttribute('width', M.r);
  const css = getComputedStyle(document.documentElement);
  const c = n => css.getPropertyValue(n).trim();
  // Background panels on the pinned axes, so the chart scrolls underneath them.
  axL.appendChild(el('rect', {x: 0, y: 0, width: M.l, height: H, fill: c('--bg')}));
  axR.appendChild(el('rect', {x: 0, y: 0, width: M.r, height: H, fill: c('--bg')}));

  // RPM chart
  bands('gate_open', M.t, H1 - M.t, c('--gate'));
  bands('boost_on', M.t - 10, 5, c('--boost'));
  bands('ramp_on', M.t - 18, 5, c('--ramp'));
  for (let v = 0; v <= rpmMax * MPS; v++) {
    svg.appendChild(el('line', {x1: 0, x2: W, y1: Y(v / MPS), y2: Y(v / MPS), stroke: c('--grid')}));
    txt(axL, M.l - 6, Y(v / MPS) + 4, v, 'end');
  }
  txt(axL, 4, M.t - 8, 'm/s');
  for (let b = 0; b <= 4; b++) txt(axR, 6, YB(b) + 4, b, 'start', c('--balls'));
  txt(axR, 2, M.t - 8, 'balls', 'start', c('--balls'));

  // Volts panel (measured range only)
  bands('gate_open', VT, VB - VT, c('--gate'));
  for (let v = vMin; v <= vMax + 1e-9; v += vStep) {
    svg.appendChild(el('line', {x1: 0, x2: W, y1: YV(v), y2: YV(v), stroke: c('--grid')}));
    txt(axL, M.l - 6, YV(v) + 4, v.toFixed(1), 'end');
  }
  txt(axL, 4, VT - 8, 'volts');

  // Turret panels
  if (R_TUR) {
    bands('shoot_held', TT, TB - TT, c('--gate'));
    bands('shoot_held', ET, EB - ET, c('--gate'));
    for (let v = tMin; v <= tMax; v += tMax - tMin > 270 ? 90 : 45) {
      svg.appendChild(el('line', {x1: 0, x2: W, y1: YT(v), y2: YT(v), stroke: c('--grid')}));
      txt(axL, M.l - 6, YT(v) + 4, v, 'end');
    }
    txt(axL, 4, TT - 8, 'turret');
    for (const v of [-10, -5, 0, 5, 10]) {
      svg.appendChild(el('line', {x1: 0, x2: W, y1: YE(v), y2: YE(v), stroke: c('--grid')}));
      txt(axL, M.l - 6, YE(v) + 4, v, 'end');
    }
    txt(axL, 4, ET - 8, 'error');
  }

  // Intake panel
  if (R_IN) {
    bands('gate_open', IT, IB - IT, c('--gate'));
    if ('auto_eject' in R[0]) bands('auto_eject', IT, IB - IT, 'rgba(220,38,38,.18)');   // auto eject runs
    for (const f of [-1, -0.5, 0, 0.5, 1]) {
      const v = f * inMax;
      svg.appendChild(el('line', {x1: 0, x2: W, y1: YI(v), y2: YI(v), stroke: c('--grid')}));
      txt(axL, M.l - 6, YI(v) + 4, v.toFixed(0), 'end');
    }
    txt(axL, 4, IT - 8, 'intake t/s');
    for (const f of [0, 0.5, 1]) txt(axR, 6, YA(f * ampMax) + 4, (f * ampMax).toFixed(1), 'start', c('--boost'));
    txt(axR, 2, IT - 8, 'amps', 'start', c('--boost'));
  }

  // Time axis
  const step = pxs >= 150 ? 0.5 : pxs >= 60 ? 1 : 5;
  for (let s = Math.ceil(t0 / step) * step; s <= tEnd; s += step) {
    svg.appendChild(el('line', {x1: X(s), x2: X(s), y1: BOT, y2: BOT + 4, stroke: c('--muted')}));
    txt(svg, X(s), BOT + 18, s.toFixed(step < 1 ? 1 : 0) + 's', 'middle');
  }

  line('balls', c('--balls'), 1.5, YB, true);
  line('target_rpm', c('--target'), 1.5, Y, false);
  line('command_rpm', c('--command'), 1.5, Y, false);
  line('actual_rpm', c('--actual'), 2, Y, false);
  line('volts', c('--volts'), 1.5, YV, true, true);
  if (R_TUR) {
    line('tur_target', c('--target'), 1.5, YT, false);
    line('tur_actual', c('--actual'), 1.5, YT, false);
    line('tur_err', c('--boost'), 1.5, YE, false);
  }
  if (R_IN) {
    line('intake_cmd', c('--command'), 1.5, YI, true);
    line('intake_tps', c('--actual'), 2, YI, false);
    if (R.some(r => r.intake_amps >= 0)) line('intake_amps', c('--boost'), 1.5, YA, false);
  }

  const cursor = el('line', {y1: M.t, y2: BOT, stroke: c('--muted'), 'stroke-dasharray': '3 3', visibility: 'hidden'});
  svg.appendChild(cursor);
  svg.onmousemove = e => {
    const box = svg.getBoundingClientRect();
    const t = t0 + (e.clientX - box.left - M.l) / pxs;
    let lo = 0, hi = R.length - 1;
    while (lo < hi) { const m = (lo + hi) >> 1; if (R[m].t_s < t) lo = m + 1; else hi = m; }
    const r = R[lo]; if (!r) return;
    cursor.setAttribute('x1', X(r.t_s)); cursor.setAttribute('x2', X(r.t_s)); cursor.setAttribute('visibility', 'visible');
    tip.textContent =
      `t ${r.t_s.toFixed(3)} s  (loop ${r.dt_ms.toFixed(0)} ms)\\n` +
      `shooter ${r.shooter_mode}   intake ${r.intake_mode}\\n` +
      `wheel target ${(r.target_rpm * MPS).toFixed(2)}  cmd ${(r.command_rpm * MPS).toFixed(2)}  actual ${(r.actual_rpm * MPS).toFixed(2)} m/s\\n` +
      `rpm target ${r.target_rpm}  cmd ${r.command_rpm}  actual ${r.actual_rpm}  err ${r.rpm_err > 0 ? '+' : ''}${r.rpm_err}\\n` +
      `${r.ramping ? 'RAMP ' : ''}${r.boosting ? 'BOOST ' : ''}at speed ${r.at_speed ? 'yes' : 'no'}  ready ${r.ready ? 'yes' : 'no'}\\n` +
      `gate ${r.gate_open ? 'OPEN' : 'closed'} (${r.gate_pos})  balls ${r.balls}  fire ${r.shoot_held ? 'held' : '-'}\\n` +
      `power ${r.power}  (ff ${r.ff_power}  i ${r.i_power})  battery ${r.volts} V` + '\\n' +
      `dist ${r.dist_in} in  hood ${r.hood_horiz_deg} (from horizontal)  aim err ${r.aim_err_deg} deg` +
      (R_TUR ? `\\nturret target ${r.tur_target}  actual ${r.tur_actual}  err ${r.tur_err.toFixed(1)}${r.tur_flip ? '  FLIP' : ''}\\n` +
               `  power ${r.tur_power}  (p ${r.tur_p}  i ${r.tur_i}  d ${r.tur_d}  ks ${r.tur_ks}  ff ${r.tur_ff})\\n` +
               `  target rate: driving ${r.tur_rate_trans}  turning ${r.tur_rate_rot} rad/s\\n` +
               `robot vx ${r.vx}  vy ${r.vy} in/s  turn ${r.omega} rad/s` +
               (r.pose_age_ms ? `\\npose age ${r.pose_age_ms} ms  update ${r.pose_update_ms} ms` : '') : '') +
      (R_IN ? `\\nintake power ${r.intake_power}  speed ${r.intake_tps} t/s  ${r.intake_amps} A\\n` +
              `transfer power ${r.transfer_power}  speed ${r.transfer_tps} t/s` +
              (r.auto_eject ? '  AUTO EJECT' : '') : '') +
      (r.blocked ? `\\nBLOCKED: ${r.blocked}` : '');
    tip.style.display = 'block';
    tip.style.left = Math.min(e.clientX + 14, innerWidth - tip.offsetWidth - 8) + 'px';
    tip.style.top = (e.clientY + 14) + 'px';
  };
  svg.onmouseleave = () => { tip.style.display = 'none'; cursor.setAttribute('visibility', 'hidden'); };
}
const z = document.getElementById('zoom'), zl = document.getElementById('zl');
z.oninput = () => { pxs = +z.value; zl.textContent = pxs; draw(); };
zl.textContent = pxs;
draw();
addEventListener('resize', draw);
</script></body></html>
"""


def write_html(rows, src, quiet=False):
    keep = ["t_s", "dt_ms", "shooter_mode", "target_rpm", "command_rpm", "actual_rpm", "rpm_err", "ramping",
            "boosting", "at_speed", "ready", "blocked", "intake_mode", "gate_pos", "gate_open", "balls",
            "shoot_held", "dist_in", "hood_horiz_deg", "aim_err_deg", "volts", "power", "ff_power", "i_power"]
    wheel = float(rows[0].get("wheel_mm") or 50) if rows else 50     # logs without the column are all V1
    data = []
    for r in rows:
        d = {k: r[k] for k in keep}
        d.update((k, r[k]) for k in TURRET + INTAKE if k in r)
        d["boost_on"] = r["boosting"]
        d["ramp_on"] = r["ramping"]
        data.append(d)
    dur = rows[-1]["t_s"] - rows[0]["t_s"] if rows else 0
    page = (PAGE.replace("__WHEEL__", f"{wheel:g}")
                .replace("__DATA__", json.dumps(data, separators=(",", ":")))
                .replace("__NAME__", html.escape(src.name))
                .replace("__ROWS__", str(len(rows)))
                .replace("__DUR__", f"{dur:.1f}"))
    out = page_path(src)
    out.write_text(page, encoding="utf-8")
    if not quiet:
        print(f"\nPlot: {out}")


# == Index of every log page in BiobuzzLogs/logs =====================================

INDEX_PAGE = """<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Shooter Logs</title>
<style>
  :root { --bg:#ffffff; --fg:#1f2328; --muted:#6b7280; --line:#e5e7eb; --link:#2563eb; --hover:#f3f4f6; }
  @media (prefers-color-scheme: dark) {
    :root:not([data-theme="light"]) { --bg:#0f1115; --fg:#e5e7eb; --muted:#9ca3af; --line:#272b33;
      --link:#60a5fa; --hover:#181b21; }
  }
  :root[data-theme="dark"] { --bg:#0f1115; --fg:#e5e7eb; --muted:#9ca3af; --line:#272b33;
      --link:#60a5fa; --hover:#181b21; }
  body { margin:0; padding:16px; background:var(--bg); color:var(--fg); font:14px system-ui,sans-serif; }
  h1 { font-size:18px; margin:0 0 4px; }  .sub { color:var(--muted); margin:0 0 12px; }
  .wrap { overflow-x:auto; }
  table { border-collapse:collapse; min-width:100%; }
  th, td { text-align:left; padding:6px 10px; border-bottom:1px solid var(--line); white-space:nowrap; }
  th { color:var(--muted); font-weight:600; }
  td.num, th.num { text-align:right; font-variant-numeric:tabular-nums; }
  tr:hover td { background:var(--hover); }
  a { color:var(--link); text-decoration:none; }  a:hover { text-decoration:underline; }
</style></head><body>
<h1>Shooter logs</h1>
<p class="sub">__COUNT__ log(s), newest first. Made by tools/shotlog.py.
<a href="shot_heatmap.html">Teleop shot heat map</a> (tools/shotheat.py).</p>
<div class="wrap"><table>
<thead><tr><th>Date</th><th>Time</th><th>OpMode</th><th class="num">Duration</th><th class="num">Loops</th><th>Page</th></tr></thead>
<tbody>
__ROWS__
</tbody></table></div>
</body></html>
"""

PAGE_INFO = re.compile(r"(\d+) loops over ([\d.]+) s")


def page_info(page):
    """(opmode, datetime or None, duration s or None, loops or None) for a log page."""
    stem = page.stem
    opmode, stamp = (stem.rsplit("_", 1) + [""])[:2] if "_" in stem else (stem, "")
    try:
        when = datetime.strptime(stamp, "%Y%m%d-%H%M%S")
    except ValueError:
        when, opmode = None, stem
    dur = loops = None
    # The page's own subtitle says "<n> loops over <s> s"; it is near the top, so read only the start.
    with open(page, encoding="utf-8", errors="replace") as f:
        m = PAGE_INFO.search(f.read(8000))
    if m:
        loops, dur = int(m.group(1)), float(m.group(2))
    return opmode, when, dur, loops


def fmt_duration(s):
    if s is None:
        return "-"
    m, sec = divmod(int(round(s)), 60)
    return f"{m}:{sec:02d}" if m else f"{sec} s"


def build_index():
    """Make a page in BiobuzzLogs/web for any CSV in BiobuzzLogs/logs without one, then rewrite web/index.html."""
    if not LOGS.is_dir():
        return
    for csv_path in sorted(LOGS.glob("*.csv")):
        if not page_path(csv_path).exists():
            if not is_shooter_log(csv_path):
                continue   # empty, or not a shooter log (e.g. a calibration CSV left here)
            rows = read_rows(csv_path)
            if rows:
                write_html(rows, csv_path, quiet=True)
                print(f"Made missing page {page_path(csv_path).name}")
    pages = [p for p in WEB.glob("*.html") if p.name != INDEX.name and not p.name.startswith("shot_heatmap")]
    infos = [(p,) + page_info(p) for p in pages]
    infos.sort(key=lambda i: (i[2] or datetime.min, i[0].name), reverse=True)
    rows = []
    for page, opmode, when, dur, loops in infos:
        rows.append(
            "<tr>"
            f"<td><a href=\"{html.escape(page.name)}\">{when.strftime('%Y-%m-%d') if when else '-'}</a></td>"
            f"<td>{when.strftime('%H:%M:%S') if when else '-'}</td>"
            f"<td>{html.escape(opmode)}</td>"
            f"<td class=\"num\">{fmt_duration(dur)}</td>"
            f"<td class=\"num\">{loops if loops is not None else '-'}</td>"
            f"<td><a href=\"{html.escape(page.name)}\">{html.escape(page.name)}</a></td>"
            "</tr>")
    INDEX.write_text(INDEX_PAGE.replace("__COUNT__", str(len(rows))).replace("__ROWS__", "\n".join(rows)),
                     encoding="utf-8")
    print(f"Index: {INDEX} ({len(rows)} log(s))")


# ---------------------------------------------------------------- path stops (brake / overshoot test)
MOVE_SPEED = 10.0    # in/s: a drive counts as a move once it is faster than this
REST_SPEED = 2.0     # in/s: below this the robot is at rest (a move starts / has stopped)
SAME_STOP_IN = 12.0  # in: driving again but never this far from the last target = still the same stop
CRUISE_FRAC = 0.95   # braking starts at the last loop still at this fraction of the cruise speed


def plan_gotos(name):
    """The plan's gotos in the order they run (main list, blocks inside parallel / sequence / path in order).
    Branches (checkHive, ifFlag) take their first list only: a stop test has none."""
    p = Path(name)
    if not p.exists():
        p = ROOT / "tools" / "plans" / (name if name.endswith(".json") else name + ".json")
    if not p.exists():
        fail(f"plan {name} not found (a name in tools/plans or a path)")
    out = []

    def walk(blocks):
        for b in blocks:
            if b.get("type") == "goto":
                out.append(b)
            for k in ("blocks", "ifUp", "ifSet"):
                if isinstance(b.get(k), list):
                    walk(b[k])
    walk(json.loads(p.read_text(encoding="utf-8"))["blocks"])
    return out


def stops(rows, plan):
    """For each move in the log (paired in order with the plan's gotos): top speed, where braking started, the
    average braking deceleration, how far it went past the target, and where it came to rest."""
    if not rows or "vx" not in rows[0]:
        fail("this log has no odometry columns: set BiobuzzRobot.SHOOTER_LOG = FULL_LOG and run the plan again")
    gotos = plan_gotos(plan)
    sp = [(r["vx"] ** 2 + r["vy"] ** 2) ** 0.5 for r in rows]
    # bursts: each time the speed rises past MOVE_SPEED after having been at rest
    starts, armed = [], True
    for i, s in enumerate(sp):
        if armed and s > MOVE_SPEED:
            j = i
            while j > 0 and sp[j - 1] >= REST_SPEED:
                j -= 1
            starts.append(j)
            armed = False
        elif s < REST_SPEED:
            armed = True
    if not starts:
        print("No moves found (nothing faster than %.0f in/s)." % MOVE_SPEED)
        return
    # moves: a burst that stays near the last target (driving back after an overshoot, or on after stopping
    # short) belongs to that move.  "Near" is also under half the way to the next target, for short gotos.
    moves, restarts = [starts[0]], [0]
    for n, a in enumerate(starts[1:], 1):
        b = starts[n + 1] if n + 1 < len(starts) else len(rows)
        k = min(len(moves), len(gotos)) - 1
        tx, ty = float(gotos[k]["x"]), float(gotos[k]["y"])
        near = SAME_STOP_IN
        if k + 1 < len(gotos):
            step = ((float(gotos[k + 1]["x"]) - tx) ** 2 + (float(gotos[k + 1]["y"]) - ty) ** 2) ** 0.5
            near = min(near, step / 2)
        if max(((rows[i]["x"] - tx) ** 2 + (rows[i]["y"] - ty) ** 2) ** 0.5 for i in range(a, b)) > near:
            moves.append(a)
            restarts.append(0)
        else:
            restarts[-1] += 1
    starts = moves
    if len(starts) != len(gotos):
        print(f"  note: {len(starts)} move(s) in the log, {len(gotos)} goto(s) in the plan: paired in order, "
              f"extra ones left out")
    print(f"\nStops ({plan}): + = past the target along the direction of travel; 'rest' = where it ended up "
          f"before the next move")
    print(f"  {'goto':<12} {'cap':>4} {'top':>5} {'brake at':>9} {'decel':>7} {'past':>6} {'rest':>6} "
          f"{'side':>5} {'stop':>5}")
    print(f"  {'':<12} {'in/s':>4} {'in/s':>5} {'in left':>9} {'in/s2':>7} {'in':>6} {'in':>6} {'in':>5} "
          f"{'s':>5}")
    for k, (a, g) in enumerate(zip(starts, gotos)):
        b = starts[k + 1] if k + 1 < len(starts) else len(rows)
        sx, sy, tx, ty = rows[a]["x"], rows[a]["y"], float(g["x"]), float(g["y"])
        d = ((tx - sx) ** 2 + (ty - sy) ** 2) ** 0.5 or 1.0
        ux, uy = (tx - sx) / d, (ty - sy) / d

        def along(r):   # + past the target along the travel direction
            return (r["x"] - tx) * ux + (r["y"] - ty) * uy

        def side(r):    # off the line, left +
            return -(r["x"] - tx) * uy + (r["y"] - ty) * ux
        seg = range(a, b)
        peak = max(seg, key=lambda i: sp[i])
        # braking starts at the last loop still at cruise speed (the cap, or the top speed if it never got there),
        # so a brief overshoot of the cap early in the cruise doesn't count as the start of braking
        cap = float(g.get("maxSpeed", 0) or 0)
        cruise = min(cap, sp[peak]) if cap else sp[peak]
        brake = max(i for i in seg if sp[i] >= CRUISE_FRAC * cruise)
        stop = next((i for i in range(brake, b) if sp[i] < REST_SPEED), b - 1)
        dt = rows[stop]["t_s"] - rows[brake]["t_s"]
        decel = (sp[brake] - sp[stop]) / dt if dt > 0 else 0.0
        past = max(along(rows[i]) for i in range(brake, b))
        end = rows[b - 1] if b - 1 > a else rows[a]
        again = f"  drove again x{restarts[k]}" if restarts[k] else ""
        print(f"  {(g.get('label') or ('goto ' + str(k + 1)))[:12]:<12} {cap:>4.0f} {sp[peak]:>5.1f} "
              f"{-along(rows[brake]):>9.1f} {decel:>7.0f} {past:>+6.2f} {along(end):>+6.2f} {side(end):>+5.2f} "
              f"{rows[stop]['t_s'] - rows[a]['t_s']:>5.2f}{again}")
    print("  top = fastest it went; brake at = distance to the target when it left cruise speed; decel = average\n"
          "  from there to the first rest; past = furthest beyond the target (0 or less = never passed it); stop =\n"
          "  start of the move to the first rest; 'drove again' = it set off again after stopping (past and rest\n"
          "  include that).  If 'past' grows with speed, the brake model starts braking too late.")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--list", action="store_true", help="list the logs on the hub")
    ap.add_argument("--file", help="pull and plot this log (a name from --list)")
    ap.add_argument("--csv", type=Path, help="plot a local CSV instead of pulling from the hub")
    ap.add_argument("--summaries", action="store_true",
                    help="only pull and print the loop summary files (written at the end of every run, also with the log OFF)")
    ap.add_argument("--events", action="store_true",
                    help="only pull and print the auto event logs (one line per goto, written at the end of every "
                         "auto, also with the log OFF; BiobuzzLogs/logs/events/)")
    ap.add_argument("--times", action="store_true",
                    help="measured block times (spin-up, volley, collect, goto) from BiobuzzLogs/logs/events against "
                         "Stinger's estimate (no ADB; run --events first to pull)")
    ap.add_argument("--write", action="store_true",
                    help="with --times: store them in tools/planner/measured.js (used by Stinger, The Hive, check.py)")
    ap.add_argument("--index", action="store_true",
                    help="only make missing pages and rewrite BiobuzzLogs/web/index.html (no ADB)")
    ap.add_argument("--stops", metavar="PLAN",
                    help="also print each stop of the log against this plan's gotos (needs a FULL_LOG run; "
                         "e.g. TEST-BrakeStops)")
    ap.add_argument("--rebuild", action="store_true",
                    help="remake every page in BiobuzzLogs/web from its CSV in BiobuzzLogs/logs, then the index (no ADB)")
    args = ap.parse_args()

    if args.rebuild:
        for csv_path in sorted(LOGS.glob("*.csv")):
            if not is_shooter_log(csv_path):
                continue
            rows = read_rows(csv_path)
            if rows:
                write_html(rows, csv_path, quiet=True)
                print(f"Remade {page_path(csv_path).name}")
        build_index()
        return

    if args.index:
        build_index()
        return

    if args.times:
        times(write=args.write)
        return

    if args.csv:
        if not args.csv.exists():
            fail(f"{args.csv} not found")
        path = args.csv
    else:
        exe = adb()
        if args.summaries:
            pull_summaries(exe, show_all=True)
            return
        if args.events:
            pull_events(exe, show_all=True)
            return
        pull_summaries(exe)   # new loop summaries too (a run with the log OFF leaves only one of these)
        pull_events(exe)      # and new auto event logs
        names = hub_files(exe)
        if args.list:
            for n in names:
                print(n)
            return
        if not names:
            return   # no per-loop logs (log OFF); any loop summaries were printed above
        if args.file:
            if args.file not in names:
                fail(f"{args.file} is not on the hub (try --list)")
            path = pull(exe, args.file)
        else:
            # Every log we don't have yet (no CSV and no page), plus the newest again: it may have been
            # pulled while its opmode was still running.  Older ones only get their page; the newest
            # is summarised below.
            newest = names[-1]
            wanted = [n for n in names if n == newest
                      or not ((LOGS / n).exists() or page_path(n).exists())]
            for n in wanted:
                pulled = pull(exe, n)
                if n != newest:
                    old = read_rows(pulled)
                    if old:
                        write_html(old, pulled, quiet=True)
            have = len(names) - len(wanted)
            if have:
                print(f"({have} older log(s) already in BiobuzzLogs/logs)")
            path = LOGS / newest

    rows = read_rows(path)
    summary(rows)
    if args.stops:
        stops(rows, args.stops)
    write_html(rows, path)
    build_index()


if __name__ == "__main__":
    main()
