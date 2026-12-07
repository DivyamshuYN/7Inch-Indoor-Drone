#!/usr/bin/env python3
"""ArduCopter silently discards SET_POSITION_TARGET_LOCAL_NED outside GUIDED.

A script with no state gate sends its whole sequence to a disarmed vehicle,
receives no error because none is sent, and prints success.

Asserts sitl_03 refuses to send when the vehicle is not armed and in GUIDED,
and that it does so with a non-zero exit code rather than a printed warning.
"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _harness import start_mock, stop, run, report

PORT = 14572
mock = None
fails = []
try:
    mock = start_mock(PORT)          # boots disarmed, in STABILIZE
    rc, out = run("sitl_03_velocity.py", PORT, timeout=40)
    if rc == 0:
        fails.append("exited 0 against a disarmed vehicle")
    if rc is None:
        fails.append("hung instead of refusing")
    if "REFUSING TO SEND" not in out:
        fails.append("did not say why it refused")
    if "velocity sequence complete" in out or "PASS" in out:
        fails.append("claimed success against a disarmed vehicle")
finally:
    stop(mock)

sys.exit(report("velocity script refuses to run unless armed and in GUIDED",
                not fails,
                f"exit code {rc}\n" + out.strip().splitlines()[-1] if out else ""))
