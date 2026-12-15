#!/usr/bin/env python3
"""Tune the turret from the PC, through the "Turret Link" opmode (tuning build, util/TurretLinkOpMode.java).

PC on the Control Hub's Wi-Fi, opmode started (THE TURRET MOVES BY ITSELF).  Each command connects, runs
one thing, prints what it measured, and leaves.  Every test is saved in BiobuzzLogs/turret_runs/ (CSV + JSON,
git-ignored) with a line in BiobuzzLogs/turret_runs/journal.md (committed).  Angles are degrees from the
turret's zero.

  python tools/turretlink.py status
  python tools/turretlink.py set KP=1.2 KD=0.1              change live parameters (names: see status)
  python tools/turretlink.py step 45 -45 0 [--hold 1]       jump to each angle in turn
  python tools/turretlink.py sine --amp 30 --freq 0.5 --secs 6
  python tools/turretlink.py ramp --amp 60 --rate 1.5 --secs 6    constant rate (rad/s) back and forth
  python tools/turretlink.py open 0.3 [U1] --secs 0.5 [--window 30]   open-loop power (U0 rising to U1)
  python tools/turretlink.py plant                          breakaway friction, gain and lag; suggests gains
  python tools/turretlink.py track --secs 30 [--at 15 KV=0.2]   aim at the goal while the driver drives;
                                                            --at changes parameters part way (repeatable)
  python tools/turretlink.py analyse FILE                   measure a shooter log CSV, or a saved run
Any test: --set KP=1.2 ... (change parameters first), --note "text".  --host HOST[:PORT] (default the hub).
"""

import argparse
import csv
import json
import math
import socket
import statistics
import sys
import time
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(Path(__file__).resolve().parent))
from datarepo import data_dir  # noqa: E402  (the BiobuzzLogs repo, next to this one)
RUNS = data_dir("turret_runs")
HOST, PORT = "192.168.43.1", 8123
HEARTBEAT_S = 0.1
TICK_DEG = 360 / (28 * (40 / 20) * (176 / 24))     # one turret encoder tick
BAND_DEG = 2 * TICK_DEG                            # settled: within two ticks


def fail(msg):
    print("turretlink: " + msg, file=sys.stderr)
    sys.exit(1)


# == Link ======================================================================

class Link:
    def __init__(self, host):
        name, _, port = host.partition(":")
        try:
            self.sock = socket.create_connection((name, int(port or PORT)), timeout=3)
        except OSError as e:
            fail(f"can't reach Turret Link at {host} ({e}).  On the hub's Wi-Fi?  Opmode running?")
        self.sock.settimeout(HEARTBEAT_S)
        self.buf = b""
        self.next_id = 1

    def _send(self, obj):
        self.sock.sendall((json.dumps(obj) + "\n").encode())

    def request(self, cmd, timeout=5, events=(), **args):
        """Send cmd and wait for its reply, sending heartbeats.  events: (seconds, values) to set meanwhile."""
        my_id = self.next_id
        self.next_id += 1
        events = sorted(events, key=lambda e: e[0])
        start = time.monotonic()
        last_hb = start
        try:
            self._send({"id": my_id, "cmd": cmd, **args})
            while True:
                now = time.monotonic()
                if now - start > timeout:
                    fail(f"no reply to {cmd} in {timeout:.0f} s (opmode stopped?)")
                if now - last_hb >= HEARTBEAT_S:
                    self._send({"cmd": "hb"})
                    last_hb = now
                while events and now - start >= events[0][0]:
                    at, values = events.pop(0)
                    self._send({"id": self.next_id, "cmd": "set", "values": values})
                    self.next_id += 1
                    print(f"  {at:g} s: set {values}")
                while b"\n" in self.buf:
                    line, self.buf = self.buf.split(b"\n", 1)
                    msg = json.loads(line)
                    if not msg.get("ok"):
                        fail("robot refused: " + str(msg.get("error")))
                    if msg.get("id") == my_id:
                        return msg["result"]
                try:
                    data = self.sock.recv(65536)
                    if not data:
                        fail("the robot closed the link (opmode stopped?)")
                    self.buf += data
                except socket.timeout:
                    pass
        except OSError as e:
            fail(f"link lost: {e}")


# == Measurements ==============================================================

def segments(run):
    """Index ranges with a constant target (the steps of a step test), where it changed by over a tick."""
    tg, out, start = run["target"], [], 0      # the first target is there from the first row
    for i in range(1, len(tg)):
        if abs(tg[i] - tg[i - 1]) > TICK_DEG:
            out.append((start, i))
            start = i
    if tg:
        out.append((start, len(tg)))
    return out


def measure_step(run, lo, hi, max_power):
    t, a, u = run["t"], run["actual"], run["power"]
    frm, to = a[lo], run["target"][lo]
    size = to - frm
    r = {"from": frm, "to": to, "size": size}
    if abs(size) < TICK_DEG:
        return r
    y = [(a[i] - frm) / size for i in range(lo, hi)]
    ts = [t[i] - t[lo] for i in range(lo, hi)]
    err = [to - a[i] for i in range(lo, hi)]
    t10 = next((x for x, v in zip(ts, y) if v >= 0.1), None)
    t90 = next((x for x, v in zip(ts, y) if v >= 0.9), None)
    r["rise_s"] = t90 - t10 if t10 is not None and t90 is not None else None
    r["overshoot_deg"] = max(0.0, (max(y) - 1) * abs(size))
    out = [i for i, e in enumerate(err) if abs(e) > BAND_DEG]
    r["settle_s"] = 0.0 if not out else (ts[out[-1] + 1] if out[-1] + 1 < len(ts) else None)
    # Reversals: changes of direction of at least 1.5 ticks, once it has first come within the band.
    first = next((i for i, e in enumerate(err) if abs(e) <= BAND_DEG), None)
    rev = 0
    if first is not None:
        ext, direction = err[first], 0
        for e in err[first:]:
            if direction == 0:
                if abs(e - ext) >= 1.5 * TICK_DEG:
                    direction, ext = (1 if e > ext else -1), e
            elif (e - ext) * direction > 0:
                ext = e
            elif abs(e - ext) >= 1.5 * TICK_DEG:
                rev, direction, ext = rev + 1, -direction, e
    r["reversals"] = rev
    tail = [e for x, e in zip(ts, err) if x >= ts[-1] - 0.2]
    r["final_err_deg"] = statistics.mean(tail)
    r["saturated_s"] = sum(t[i + 1] - t[i] for i in range(lo, hi - 1) if abs(u[i]) >= max_power - 0.005)
    return r


def interp(xs, ys, x):
    if x <= xs[0]:
        return ys[0]
    if x >= xs[-1]:
        return ys[-1]
    lo, hi = 0, len(xs) - 1
    while hi - lo > 1:
        m = (lo + hi) // 2
        if xs[m] <= x:
            lo = m
        else:
            hi = m
    f = (x - xs[lo]) / (xs[hi] - xs[lo]) if xs[hi] > xs[lo] else 0
    return ys[lo] + f * (ys[hi] - ys[lo])


def best_lag(t, target, actual, lo=-0.05, hi=0.40, step=0.005):
    """The delay (s) that makes the target look most like the actual angle (None if the target hardly moves)."""
    if len(t) < 20 or max(target) - min(target) < 5:
        return None
    idx = [i for i in range(0, len(t), max(1, len(t) // 1500))
           if t[i] - hi >= t[0] and t[i] - lo <= t[-1]]
    if len(idx) < 10:
        return None
    best, best_lag_s = None, None
    for k in range(int(round((hi - lo) / step)) + 1):
        lag = lo + k * step
        cost = sum((actual[i] - interp(t, target, t[i] - lag)) ** 2 for i in idx)
        if best is None or cost < best - 1e-9:
            best, best_lag_s = cost, lag
    return best_lag_s


def pct(xs, p):
    s = sorted(xs)
    return s[int(round(p * (len(s) - 1)))]


def line_fit(x, y):
    mx, my = statistics.mean(x), statistics.mean(y)
    sxx = sum((a - mx) ** 2 for a in x)
    if sxx < 1e-12:
        return 0.0, my
    b = sum((a - mx) * (c - my) for a, c in zip(x, y)) / sxx
    return b, my - b * mx


def measure_tracking(run):
    t, tg, a = run["t"], run["target"], run["actual"]
    flip = run.get("flip") or [0] * len(t)
    keep = [i for i in range(len(t)) if not flip[i]]
    if len(keep) < 5:
        return {}
    err = [tg[i] - a[i] for i in keep]
    r = {"rms_deg": math.sqrt(statistics.mean(e * e for e in err)),
         "p95_deg": pct([abs(e) for e in err], 0.95),
         "max_deg": max(abs(e) for e in err),
         "bias_deg": statistics.mean(err)}
    r["lag_s"] = best_lag(t, tg, a) if not any(flip) else None
    if run.get("rate_trans") and any(abs(x) > 0.05 for x in run["rate_trans"]):
        # Error left per rad/s of each cause (deg per rad/s): which motion isn't being fed forward enough.
        for name in ("rate_rot", "rate_trans"):
            other = "rate_trans" if name == "rate_rot" else "rate_rot"
            pick = [i for i in keep if abs(run[name][i]) > 0.2 and abs(run[other][i]) < 0.15]
            if len(pick) > 30:
                r["err_per_" + name] = line_fit([run[name][i] for i in pick], [tg[i] - a[i] for i in pick])[0]
    return r


def fmt(v, unit="", scale=1, nd=2):
    return "-" if v is None else f"{v * scale:.{nd}f}{unit}"


def print_steps(run, max_power):
    out = []
    print(f"{'from':>7} {'to':>7} {'rise':>7} {'settle':>8} {'over':>7} {'rev':>4} {'final':>7} {'sat':>7}")
    for lo, hi in segments(run):
        r = measure_step(run, lo, hi, max_power)
        if "rise_s" not in r:
            continue
        out.append(r)
        print(f"{r['from']:>7.1f} {r['to']:>7.1f} {fmt(r['rise_s'], ' ms', 1000, 0):>7} "
              f"{fmt(r['settle_s'], ' ms', 1000, 0) if r['settle_s'] is not None else 'NEVER':>8} "
              f"{r['overshoot_deg']:>6.1f}d {r['reversals']:>4} {r['final_err_deg']:>+6.2f}d "
              f"{fmt(r['saturated_s'], ' ms', 1000, 0):>7}")
    return out


def step_summary(steps):
    if not steps:
        return "no steps"
    settle = [s["settle_s"] for s in steps]
    return (f"over max {max(s['overshoot_deg'] for s in steps):.1f}d, "
            f"settle {'NEVER' if None in settle else f'mean {statistics.mean(settle) * 1000:.0f} ms'}, "
            f"rev max {max(s['reversals'] for s in steps)}, "
            f"final max {max(abs(s['final_err_deg']) for s in steps):.2f}d")


def track_summary(r):
    if not r:
        return "too little data"
    s = (f"rms {r['rms_deg']:.2f}d, p95 {r['p95_deg']:.2f}d, max {r['max_deg']:.1f}d, bias {r['bias_deg']:+.2f}d, "
         f"lag {fmt(r['lag_s'], ' ms', 1000, 0)}")
    for k, label in (("err_per_rate_rot", "turning"), ("err_per_rate_trans", "driving past")):
        if k in r:
            s += f", {label} {r[k]:+.1f} deg per rad/s"
    return s


# == Runs ======================================================================

def to_run(result):
    return {c: [row[i] for row in result["rows"]] for i, c in enumerate(result["cols"])}


def save(kind, result, params, summary, note):
    RUNS.mkdir(parents=True, exist_ok=True)
    name = f"{datetime.now():%Y%m%d-%H%M%S}_{kind}"
    with open(RUNS / (name + ".csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(result["cols"])
        w.writerows(result["rows"])
    volts = [r[result["cols"].index("volts")] for r in result["rows"]] or [0]
    meta = {"kind": kind, "end": result["end"], "params": params, "volts": statistics.mean(volts),
            "summary": summary, "note": note}
    (RUNS / (name + ".json")).write_text(json.dumps(meta, indent=1), encoding="utf-8")
    g = " ".join(f"{k} {v:g}" for k, v in ((k, round(v, 5)) for k, v in params.items()))
    with open(RUNS / "journal.md", "a", encoding="utf-8") as f:
        f.write(f"- `{name}` {statistics.mean(volts):.1f} V | {g} | {result['end']} | {summary}"
                + (f" | {note}" if note else "") + "\n")
    print(f"Saved BiobuzzLogs/turret_runs/{name}.csv")


def run_test(link, kind, limit, note="", events=(), show=True, **args):
    params = link.request("get")
    result = link.request(kind, timeout=limit + 10, events=events, **args)
    run = to_run(result)
    n = len(result["rows"])
    print(f"{kind}: {result['end']}, {n} loops"
          + (f", {statistics.mean(run['dt_ms']):.1f} ms mean, {max(run['dt_ms']):.0f} ms worst" if n else ""))
    if kind == "step":
        summary = step_summary(print_steps(run, params["MAX_POWER"]))
    elif kind == "open":
        summary = f"u {args['u0']:g}..{args.get('u1', args['u0']):g}, moved " \
                  f"{run['actual'][-1] - run['actual'][0]:+.1f}d" if n else "no data"
    else:
        summary = track_summary(measure_tracking(run))
    if events:
        summary += "; changed mid-run: " + "; ".join(f"{a:g}s {v}" for a, v in events)
    if show:
        print(summary)
    save(kind, result, params, summary, note)
    return run, result["end"]


# == Plant identification ======================================================

def goto(link, deg):
    link.request("step", timeout=12, targets=[deg], hold=1.0)


def plant(link, note, bandwidth, damping):
    home = link.request("status")["actual_deg"]
    goto(link, home)        # at rest first
    ks = {}
    for sign in (1, -1):
        run, end = run_test(link, "open", 5, note + " breakaway", show=False,
                            u0=0.0, u1=sign * 0.5, secs=5.0, window=3)
        moved = [i for i, a in enumerate(run["actual"]) if abs(a - run["actual"][0]) > 1.5 * TICK_DEG]
        if not moved:
            fail("no breakaway below 0.5 power")
        i = moved[0]
        if (run["actual"][i] - run["actual"][0]) * sign < 0:
            fail("positive power moves the turret NEGATIVE: motor direction and encoder disagree")
        ks[sign] = abs(run["power"][i])
        print(f"  breakaway {'+' if sign > 0 else '-'}: {ks[sign]:.3f}")
        goto(link, home)
    xs, ys, taus = [], [], []
    for extra in (0.06, 0.12, 0.18, 0.24):
        for sign in (1, -1):
            u = sign * (ks[sign] + extra)
            run, _ = run_test(link, "open", 1, note + " burst", show=False, u0=u, u1=u, secs=0.8, window=60)
            t, a = run["t"], run["actual"]
            span = 3
            v = [(a[i] - a[i - span]) / (t[i] - t[i - span]) for i in range(span, len(t)) if t[i] > t[i - span]]
            if len(v) < 6:
                print(f"  burst {u:+.2f}: too short to measure")
            else:
                steady = abs(statistics.mean(v[-max(2, len(v) // 3):]))
                if steady > 5:
                    reach = next((i for i, w in enumerate(v) if abs(w) >= 0.63 * steady), 0)
                    tau = t[reach + span] - (t[reach + span] - t[reach]) / 2 - t[0]
                    xs.append(abs(u))
                    ys.append(math.radians(steady))
                    taus.append(tau)
                    print(f"  burst {u:+.2f}: {math.radians(steady):.2f} rad/s, {tau * 1000:.0f} ms to 63%")
            goto(link, home)
    if len(xs) < 4:
        fail("too few usable bursts")
    # Speed against power is a line: its slope is K, and it meets zero speed at the moving friction.
    K, c = line_fit(xs, ys)
    if K <= 0.1:
        fail(f"bad fit (K {K:.2f})")
    kinetic = max(0.0, -c / K)
    tau = max(0.01, statistics.median(taus))
    loop = link.request("status")["loop_ms"] / 1000
    w = min(bandwidth, 0.2 / loop)
    kp, kd = tau * w * w / K, max(0.0, (2 * damping * w * tau - 1) / K)
    print(f"Plant: K {K:.2f} rad/s per power, lag {tau * 1000:.0f} ms, breakaway {ks[1]:.3f}/{ks[-1]:.3f}, "
          f"moving friction {kinetic:.3f}, loop {loop * 1000:.0f} ms")
    print(f"Suggest for {w:.1f} rad/s, damping {damping}: KP={kp:.3f} KD={kd:.4f} KS={kinetic:.3f} "
          f"KV={1 / K + kd:.3f}   (KV cancels KD too, since D acts on the measured speed)")


# == Analyse a file ============================================================

def analyse(path):
    with open(path, newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        fail("no rows")
    names = {"t_s": "t", "tur_target": "target", "tur_actual": "actual", "tur_power": "power",
             "tur_rate_trans": "rate_trans", "tur_rate_rot": "rate_rot", "tur_flip": "flip"}
    if "tur_target" not in rows[0] and "target" not in rows[0]:
        fail("no turret columns (a log from before they were added?)")
    run = {}
    good = []
    for r in rows:
        try:
            good.append({names.get(k, k): float(v) for k, v in r.items()
                         if names.get(k, k) in ("t", "dt_ms", "target", "actual", "power", "rate_trans",
                                                "rate_rot", "flip", "omega", "vx", "vy")})
        except (TypeError, ValueError):
            pass        # the last row may be cut off
    for k in good[0]:
        run[k] = [g[k] for g in good]
    print(f"{len(good)} loops, {run['t'][-1]:.1f} s, loop median {statistics.median(run['dt_ms']):.1f} ms")
    print("all:     " + track_summary(measure_tracking(run)))

    def part(label, test):
        idx = [i for i in range(len(good)) if test(i)]
        if len(idx) > 30:
            sub = {k: [v[i] for i in idx] for k, v in run.items()}
            m = measure_tracking(sub)
            m["lag_s"] = None       # the pieces aren't continuous
            print(f"{label:9}" + track_summary(m) + f"  ({len(idx)} loops)")

    if "omega" in run:
        speed = [math.hypot(x, y) for x, y in zip(run["vx"], run["vy"])]
        part("still:", lambda i: speed[i] < 2 and abs(run["omega"][i]) < 0.1)
        part("driving:", lambda i: speed[i] >= 10 and abs(run["omega"][i]) < 0.2)
        part("turning:", lambda i: speed[i] < 10 and abs(run["omega"][i]) >= 0.3)
        part("both:", lambda i: speed[i] >= 10 and abs(run["omega"][i]) >= 0.3)


# == Main ======================================================================

def values(pairs):
    out = {}
    for p in pairs:
        k, eq, v = p.partition("=")
        try:
            out[k.upper()] = float(v)
        except ValueError:
            eq = ""
        if not eq:
            fail(f"expected NAME=value, got {p}")
    return out


def main():
    ap = argparse.ArgumentParser(description="Tune the turret through the Turret Link opmode.")
    ap.add_argument("--host", default=HOST)
    sub = ap.add_subparsers(dest="cmd", required=True)
    test = argparse.ArgumentParser(add_help=False)
    test.add_argument("--set", nargs="+", default=[], metavar="NAME=V")
    test.add_argument("--note", default="")
    sub.add_parser("status")
    sub.add_parser("stop")
    p = sub.add_parser("set")
    p.add_argument("pairs", nargs="+")
    p = sub.add_parser("step", parents=[test])
    p.add_argument("targets", nargs="+", type=float)
    p.add_argument("--hold", type=float, default=1.0)
    p = sub.add_parser("sine", parents=[test])
    p.add_argument("--amp", type=float, default=30)
    p.add_argument("--freq", type=float, default=0.5)
    p.add_argument("--secs", type=float, default=6)
    p = sub.add_parser("ramp", parents=[test])
    p.add_argument("--amp", type=float, default=60)
    p.add_argument("--rate", type=float, default=1.5)
    p.add_argument("--secs", type=float, default=6)
    p = sub.add_parser("open", parents=[test])
    p.add_argument("u0", type=float)
    p.add_argument("u1", type=float, nargs="?")
    p.add_argument("--secs", type=float, default=0.5)
    p.add_argument("--window", type=float, default=30)
    p = sub.add_parser("plant", parents=[test])
    p.add_argument("--bandwidth", type=float, default=12)
    p.add_argument("--damping", type=float, default=0.9)
    p = sub.add_parser("track", parents=[test])
    p.add_argument("--secs", type=float, default=30)
    p.add_argument("--at", nargs="+", action="append", default=[], metavar=("SECS", "NAME=V"))
    p = sub.add_parser("analyse")
    p.add_argument("file", type=Path)
    args = ap.parse_args()

    if args.cmd == "analyse":
        analyse(args.file)
        return
    link = Link(args.host)
    if getattr(args, "set", None):
        link.request("set", values=values(args.set))
    note = getattr(args, "note", "")
    if args.cmd in ("status", "stop"):
        print(json.dumps(link.request(args.cmd), indent=1))
    elif args.cmd == "set":
        print(json.dumps(link.request("set", values=values(args.pairs))))
    elif args.cmd == "step":
        run_test(link, "step", args.hold * len(args.targets), note, targets=args.targets, hold=args.hold)
    elif args.cmd == "sine":
        run_test(link, "sine", args.secs, note, amp=args.amp, freq=args.freq, secs=args.secs)
    elif args.cmd == "ramp":
        run_test(link, "ramp", args.secs, note, amp=args.amp, rate=args.rate, secs=args.secs)
    elif args.cmd == "open":
        u1 = args.u0 if args.u1 is None else args.u1
        run_test(link, "open", args.secs, note, u0=args.u0, u1=u1, secs=args.secs, window=args.window)
    elif args.cmd == "plant":
        plant(link, note or "plant", args.bandwidth, args.damping)
    elif args.cmd == "track":
        events = []
        for e in args.at:
            try:
                events.append((float(e[0]), values(e[1:])))
            except ValueError:
                fail("--at needs SECS NAME=value ...")
        run_test(link, "track", args.secs, note, events=events, secs=args.secs)


if __name__ == "__main__":
    main()
