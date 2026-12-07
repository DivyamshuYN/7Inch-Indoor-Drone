#!/usr/bin/env python3
"""Accepted is not the same as obeyed.

A vehicle can be armed, in GUIDED, and accepting every velocity target while
not moving at all - no position estimate, a GCS command overriding yours, a
controller that is not tracking.  MAVLink reports none of that.

Asserts sitl_03 measures the response and fails when the vehicle does not
move, rather than reporting the sequence complete.
"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _harness import start_mock, stop, make_flying, run, report

PORT = 14573

# a vehicle that accepts the targets and ignores them
STUB = ("import fclink\n"
        "fclink.Link.send_velocity = lambda self, vx, vy=0.0, vz=0.0: None\n")

mock = None
fails = []
out = ""
rc = None
try:
    mock = start_mock(PORT)
    if not make_flying(PORT):
        fails.append("harness could not arm the mock")
    else:
        rc, out = run("sitl_03_velocity.py", PORT, stub=STUB, timeout=60)
        if rc == 0:
            fails.append("reported success against a vehicle that never moved")
        if rc is None:
            fails.append("hung instead of failing")
        if "NO RESPONSE" not in out:
            fails.append("did not identify which phase failed")
        if "PASS" in out:
            fails.append("printed PASS")
finally:
    stop(mock)

tail = "\n".join(out.strip().splitlines()[-4:]) if out else ""
sys.exit(report("velocity script detects a vehicle that does not move",
                not fails, f"exit code {rc}\n{tail}"))
