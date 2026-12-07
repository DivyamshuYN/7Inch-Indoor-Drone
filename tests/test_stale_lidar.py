#!/usr/bin/env python3
"""A sensor that stops reporting must never read as "clear".

The obstacle loop's whole safety argument rests on this. If read_forward()
stops producing scans, the last known distance must NOT keep being used - a
lidar frozen on a 3 m reading would otherwise authorise full speed into
whatever is actually there.

Driven by SIM_FIXED_M and SIM_STALE_AFTER, the fault-injection hooks in the
simulated-lidar path. That is the software equivalent of pulling the USB
cable, which you should also do by hand before any real flight.

Asserts the loop runs CLEAR at 3 m, then reports STALE LIDAR and commands
zero once the scans stop.
"""
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _harness import start_mock, stop, make_flying, run, report

PORT = 14577
mock = None
fails = []
out = ""
rc = None

try:
    mock = start_mock(PORT)
    if not make_flying(PORT):
        fails.append("harness could not arm the mock")
    else:
        # Hold a comfortable 3 m (well beyond SLOW_M = 2.0, so CLEAR at full
        # speed), then stop answering after 5 s.
        rc, out = run("sitl_04_lidar_brake.py", PORT, args=("--sim",),
                      env_extra={"SIM_FIXED_M": "3.0", "SIM_STALE_AFTER": "5"},
                      timeout=20)

        if "CLEAR" not in out:
            fails.append("never reached CLEAR, so the 3 m phase did not run")
        if "STALE LIDAR" not in out:
            fails.append("did not report STALE LIDAR when the scans stopped")

        # The commanded velocity in that state must be zero. Holding the last
        # CLEAR reading would show vx=0.50 here.
        match = re.search(r"STALE LIDAR.*?vx=\s*([\d.]+)", out)
        if match and float(match.group(1)) != 0.0:
            fails.append(f"commanded vx={match.group(1)} while the lidar "
                         "was stale")
        if match is None and "STALE LIDAR" in out:
            fails.append("could not parse the commanded velocity")
finally:
    stop(mock)

lines = [ln for ln in out.splitlines()
         if "CLEAR" in ln or "STALE" in ln][:4]
sys.exit(report("frozen lidar reports STALE and commands zero",
                not fails,
                f"exit code {rc}\n" + "\n".join(lines or ["(no state lines)"])
                + ("\n" + "\n".join(fails) if fails else "")))
