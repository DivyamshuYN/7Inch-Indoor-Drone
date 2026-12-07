#!/usr/bin/env python3
"""Ground speed outrunning the command is an estimator problem, not an
obstacle problem.

Seen on real SITL with compass variance pegged at the EKF failsafe threshold:
commanded 0.00 m/s, measured 1.78 m/s, tilt climbing 2.9 -> 11.4 deg over one
run.  An avoidance loop that keeps commanding in that state is feeding a
diverging controller.

Asserts sitl_04 stops commanding and exits when measured ground speed exceeds
twice the maximum it ever asks for.
"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _harness import start_mock, stop, make_flying, run, report

PORT = 14574

# a vehicle that flies at 1.5 m/s no matter what it is told
STUB = ("import fclink\n"
        "_o = fclink.Link.send_velocity\n"
        "fclink.Link.send_velocity = lambda self, vx, vy=0.0, vz=0.0: "
        "_o(self, 1.5, vy, vz)\n")

mock = None
fails = []
out = ""
rc = None
try:
    mock = start_mock(PORT)
    if not make_flying(PORT):
        fails.append("harness could not arm the mock")
    else:
        rc, out = run("sitl_04_lidar_brake.py", PORT, args=("--sim",),
                      stub=STUB, timeout=60)
        if rc is None:
            fails.append("kept running against a diverging vehicle")
        elif rc != 3:
            fails.append(f"exited {rc}, expected 3 (divergence abort)")
        if "ABORT" not in out:
            fails.append("aborted without saying why")
        if "estimator or controller problem" not in out:
            fails.append("did not point at the estimator")
finally:
    stop(mock)

tail = "\n".join(out.strip().splitlines()[-5:]) if out else ""
sys.exit(report("brake loop aborts when the vehicle outruns its commands",
                not fails, f"exit code {rc}\n{tail}"))
