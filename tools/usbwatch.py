#!/usr/bin/env python3
"""Show where the robot is when the camera's USB link resets (2026-12-26, camera fault hunt).

  python tools/usbwatch.py        start it, on the hub's Wi-Fi, before the auto; Ctrl+C stops it (about 30 min at most)
  python tools/usbwatch.py --secs 60   stop by itself after that long

The kernel's USB messages and the pose from the "USB Watch" opmode go through the hub's own log, so both have the
hub's clock and a slow Wi-Fi link does not shift them (a reset is noticed within about 0.15 s).  Everything seen is
saved in BiobuzzLogs/usb_watch/.  Only reads: nothing on the robot is changed.
"""
import argparse
import re
import subprocess
import sys
import threading
import time

from datarepo import data_dir
from shotcal import find_adb

LOOP = ('u() { dmesg | grep -a "\\] usb " | tail -n 1; }; p=$(u); log -t USBWATCH "watching"; n=0; '
        'while [ $n -lt 15000 ]; do c=$(u); if [ "$c" != "$p" ]; then log -t USBWATCH "$c"; p=$c; fi; '
        'echo .; n=$((n+1)); sleep 0.1; done')
LINE = re.compile(r'^(\d\d-\d\d) (\d\d):(\d\d):(\d\d\.\d+) \w/(\w+) *\( *\d+\): (.*)')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--secs", type=float, default=1800, help="stop after this many seconds (default 1800)")
    args = ap.parse_args()
    adb = find_adb()
    if not adb:
        sys.exit("usbwatch: adb not found (set sdk.dir in local.properties or ANDROID_HOME)")
    if subprocess.run([adb, "get-state"], capture_output=True, text=True).stdout.strip() != "device":
        sys.exit("usbwatch: no robot (on the hub's Wi-Fi?  adb connect 192.168.43.1:5555)")
    out = data_dir("usb_watch")
    out.mkdir(parents=True, exist_ok=True)
    path = out / time.strftime("usbwatch_%Y%m%d-%H%M%S.txt")
    loop = subprocess.Popen([adb, "shell", LOOP], stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL)
    cat = subprocess.Popen([adb, "logcat", "-v", "time", "-T", "1", "-s", "USBWATCH:I", "ROBOTPOSE:I", "RobotCore:I"],
                           stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, text=True, encoding="utf-8", errors="replace")
    timer = threading.Timer(args.secs, cat.terminate)   # ends the read below
    timer.daemon = True
    timer.start()
    pose = None            # (hub time s, x, y, heading, start known)
    shown = 0.0
    resets = 0
    print("Saving to", path, "\nWaiting for the hub...", flush=True)
    try:
        with open(path, "w", encoding="utf-8") as f:
            for raw in cat.stdout:
                m = LINE.match(raw)
                if not m:
                    continue
                _, hh, mm, ss, tag, text = m.groups()
                t, clock = int(hh) * 3600 + int(mm) * 60 + float(ss), f"{hh}:{mm}:{ss}"
                text = text.strip()
                if tag == "RobotCore" and " - OPMODE" not in text:
                    continue
                f.write(raw)
                f.flush()
                if tag == "ROBOTPOSE":
                    v = text.split()
                    if len(v) < 4:
                        continue
                    pose = (t, v[0], v[1], v[2], v[3] == "field")
                    if t - shown >= 1 or t < shown:
                        shown = t
                        print(f"{clock}  x {v[0]:>6}  y {v[1]:>6}  heading {v[2]:>4}{'' if pose[4] else '  (start unknown)'}", flush=True)
                elif tag == "RobotCore":
                    print(f"{clock}  {text.strip('* ')}", flush=True)
                elif text == "watching":
                    print(f"{clock}  watching for USB resets", flush=True)
                else:
                    resets += 1
                    where = "pose not known (USB Watch isn't running)"
                    if pose and 0 <= t - pose[0] < 1:
                        where = f"at x {pose[1]}, y {pose[2]}, heading {pose[3]}" + ("" if pose[4] else " (start unknown)")
                    print(f"\a{clock}  *** USB: {text.split('] ', 1)[-1]}  ***  {where}", flush=True)
        print("Time is up." if not timer.is_alive() else "usbwatch: lost the hub's log")
    except KeyboardInterrupt:
        pass
    finally:
        timer.cancel()
        loop.terminate()
        cat.terminate()
        print(f"{resets} USB message(s) seen. Saved: {path}")


if __name__ == "__main__":
    main()
