#!/usr/bin/env python3
"""A dead link must not read as a healthy, level, stationary vehicle.

link.get() returns a cached message with no indication of age. If the
autopilot stops talking - a pulled UART, a Wi-Fi dropout, an FC reboot - the
obstacle loop keeps reading the last ATTITUDE and GLOBAL_POSITION_INT
forever. A frozen attitude reads as perfectly level, so the tilt gate stays
open. A frozen position reads as stationary, so the divergence guard stays
quiet. Everything looks fine and the numbers are plausible.

Asserts that sitl_04 notices and reports STALE TELEM, and that it does NOT
draw conclusions from the frozen ground speed while it is stale.
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _harness import start_mock, stop, make_flying, run, report

PORT = 14576

# A vehicle that is moving fast, then goes silent 6 s in. The non-zero speed
# matters: once frozen, it would trip BOTH the "not stopping" warning and the
# divergence abort if either treated a stale sample as a measurement.
STUB = """
import threading, time, fclink
_orig_pump = fclink.Link.pump
_cut = [False]

def _cut_after(delay):
    time.sleep(delay)
    _cut[0] = True

def pump(self, echo=True):
    if _cut[0]:
        return                      # link dead: nothing new ever arrives
    return _orig_pump(self, echo)

fclink.Link.pump = pump
_o = fclink.Link.send_velocity
fclink.Link.send_velocity = lambda self, vx, vy=0.0, vz=0.0: _o(self, 0.8, vy, vz)
threading.Thread(target=_cut_after, args=(6.0,), daemon=True).start()
"""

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
                      stub=STUB, timeout=26)

        if "STALE TELEM" not in out:
            fails.append("never reported STALE TELEM after the link went dead")

        # The frozen sample was 0.8 m/s, which is above both GS_STOPPED (0.2)
        # and RUNAWAY_V (1.0 is the limit, so 0.8 is below) - the first of
        # those would have produced a false "NOT STOPPING" without the guard.
        tail = out.split("STALE TELEM", 1)[-1] if "STALE TELEM" in out else ""
        if "NOT STOPPING" in tail:
            fails.append("drew a 'not stopping' conclusion from a frozen "
                         "ground speed")
        if "ABORT" in tail:
            fails.append("aborted on a frozen ground speed")
finally:
    stop(mock)

lines = [ln for ln in out.splitlines() if "STALE TELEM" in ln][:2]
sys.exit(report("dead link is reported, and its frozen values are not trusted",
                not fails,
                f"exit code {rc}\n" + "\n".join(lines or ["(no STALE TELEM line)"])
                + ("\n" + "\n".join(fails) if fails else "")))
