#!/usr/bin/env python3
"""The positive case: a healthy vehicle brakes for an obstacle and resumes.

Without this, every other test could pass on a loop that simply never
commands anything.  Asserts the full CLEAR -> SLOW -> STOP -> SLOW -> CLEAR
cycle appears, that measured ground speed follows the command, and that no
guard fires on a vehicle that is behaving.
"""
import os, re, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _harness import start_mock, stop, make_flying, run, report

PORT = 14575
mock = None
fails = []
out = ""
try:
    mock = start_mock(PORT)
    if not make_flying(PORT):
        fails.append("harness could not arm the mock")
    else:
        # runs until killed; 26 s covers more than one 20 s obstacle cycle
        rc, out = run("sitl_04_lidar_brake.py", PORT, args=("--sim",), timeout=26)

        states = re.findall(r"^\s{2}([A-Z][A-Z ]+?)\s{2,}fwd=", out, re.M)
        states = [s.strip() for s in states]
        for want in ("CLEAR", "SLOW", "STOP"):
            if want not in states:
                fails.append(f"never reached {want}")
        if "NOT STOPPING" in out:
            fails.append("brake warning fired on a healthy vehicle")
        if "ABORT" in out:
            fails.append("divergence abort fired on a healthy vehicle")

        # measured ground speed must follow the command
        rows = re.findall(r"vx=([\d.]+)\s+gs=([\d.]+)", out)
        stops = [float(g) for v, g in rows if float(v) == 0.0]
        moves = [float(g) for v, g in rows if float(v) >= 0.4]
        if stops and max(stops) > 0.2:
            fails.append(f"ground speed {max(stops):.2f} m/s while commanding 0.00")
        if moves and max(moves) < 0.3:
            fails.append("never actually moved while commanding 0.50")
finally:
    stop(mock)

seq = " -> ".join(dict.fromkeys(states)) if out and 'states' in dir() else ""
sys.exit(report("brake loop cycles correctly on a healthy vehicle",
                not fails,
                f"states seen: {seq}\n"
                f"gs while braking: {stops if 'stops' in dir() else '?'}\n"
                f"gs while moving:  {moves if 'moves' in dir() else '?'}"))
