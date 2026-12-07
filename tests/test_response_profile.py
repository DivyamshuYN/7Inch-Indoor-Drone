#!/usr/bin/env python3
"""The distance -> speed map must be fail-safe at every input, including bad ones.

decide() is the single place where a sensor reading becomes a commanded
speed. Everything else in the obstacle loop is plumbing around it. It takes
no I/O and no state, so it can be exercised exhaustively in milliseconds -
there is no excuse for not doing so.

The case that matters most is the one that looks like an edge case: a NaN
distance. `NaN < 1.0` and `NaN < 2.0` are both False, so a naive chain of
comparisons falls through every branch and returns MAX_V - full speed, in
response to "I have no idea how far away the wall is".
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))

from _harness import report
from avoid import STOP_M, SLOW_M, MAX_V, decide

fails = []
notes = []

# --- the unknown cases must command zero, not full speed -------------------
for bad, label in [(None, "None"),
                   (float('nan'), "NaN")]:
    speed, state = decide(bad)
    if speed != 0.0:
        fails.append(f"decide({label}) -> {speed:.2f} m/s; must be 0.00")
    if state != "NO DATA":
        fails.append(f"decide({label}) -> state {state!r}; expected 'NO DATA'")
notes.append("decide(None) and decide(NaN) both -> 0.00 NO DATA")

# --- inside the stop radius ------------------------------------------------
for d in (0.0, 0.3, STOP_M - 0.01):
    speed, state = decide(d)
    if speed != 0.0 or state != "STOP":
        fails.append(f"decide({d}) -> {speed:.2f} {state}; expected 0.00 STOP")

# a negative distance is nonsense, but must still fail SAFE
speed, state = decide(-1.0)
if speed != 0.0:
    fails.append(f"decide(-1.0) -> {speed:.2f}; a nonsense range must stop")
notes.append("negative and sub-STOP_M ranges -> 0.00 STOP")

# --- beyond the slow radius ------------------------------------------------
for d in (SLOW_M, SLOW_M + 0.01, 5.0, 100.0, float('inf')):
    speed, state = decide(d)
    if speed != MAX_V or state != "CLEAR":
        fails.append(f"decide({d}) -> {speed:.2f} {state}; "
                     f"expected {MAX_V:.2f} CLEAR")
notes.append(f"ranges >= {SLOW_M} m (including inf) -> {MAX_V:.2f} CLEAR")

# --- the ramp between them -------------------------------------------------
# Monotonic, continuous at both ends, and never above MAX_V.
samples = [STOP_M + i * (SLOW_M - STOP_M) / 40 for i in range(41)]
speeds = [decide(d)[0] for d in samples]

for a, b in zip(speeds, speeds[1:]):
    if b < a - 1e-9:
        fails.append("ramp is not monotonic: speed decreases as the obstacle "
                     "gets further away")
        break

if not all(0.0 <= v <= MAX_V + 1e-9 for v in speeds):
    fails.append(f"ramp leaves the range 0..{MAX_V}")

# continuity: no step at either boundary
if abs(speeds[0] - 0.0) > 1e-9:
    fails.append(f"step at STOP_M: ramp starts at {speeds[0]:.3f}, not 0")
if abs(speeds[-1] - MAX_V) > 1e-9:
    fails.append(f"step at SLOW_M: ramp ends at {speeds[-1]:.3f}, not {MAX_V}")

mid, mid_state = decide((STOP_M + SLOW_M) / 2)
if abs(mid - MAX_V / 2) > 1e-9:
    fails.append(f"midpoint of the ramp is {mid:.3f}, expected {MAX_V/2:.3f}")
if mid_state != "SLOW":
    fails.append(f"midpoint state is {mid_state!r}, expected 'SLOW'")
notes.append(f"ramp {STOP_M}-{SLOW_M} m is monotonic, continuous at both ends, "
             f"midpoint {mid:.2f} m/s")

# --- stopping distance sanity ---------------------------------------------
# At MAX_V, how long does the vehicle have between first seeing an obstacle
# at SLOW_M and reaching STOP_M? Not an assertion about the autopilot, just a
# number the operator should know before raising MAX_V.
reaction_s = (SLOW_M - STOP_M) / MAX_V if MAX_V else float('inf')
notes.append(f"at {MAX_V} m/s there are {reaction_s:.1f} s between SLOW_M "
             f"and STOP_M")
if reaction_s < 1.0:
    fails.append(f"only {reaction_s:.2f} s of braking room at MAX_V - "
                 "widen the band or lower MAX_V")

sys.exit(report("distance -> speed map is fail-safe and continuous",
                not fails,
                "\n".join(notes) + ("\n" + "\n".join(fails) if fails else "")))
