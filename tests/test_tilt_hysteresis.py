#!/usr/bin/env python3
"""A tilt gate without hysteresis latches.

A multirotor tilts in order to decelerate. If the gate is a single threshold
and crossing it commands a brake, the brake produces the tilt that holds the
gate shut, and the state can never clear.

This imports avoid.TiltGate - the gate the flight script actually uses.
An earlier version of this test carried its own copy of the logic, which
meant it could pass while the shipped gate was broken. A test that
reimplements the thing it is testing is theatre.
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))

from _harness import report
from avoid import TILT_ENTER, TILT_EXIT, TiltGate


def gate(seq_deg):
    """Run a degree sequence through the SHIPPED gate."""
    g = TiltGate()
    return [g.update(math.radians(d)) for d in seq_deg]


def single_threshold(seq_deg, lim=10):
    """The naive version, for comparison."""
    return [d > lim for d in seq_deg]


#        idx 0  1   2   3   4   5   6  7  8  9 10  11  12  13 14
SEQ = [2, 5, 11, 16, 18, 14, 11, 9, 7, 4, 2, 12, 17, 10, 6]

h = gate(SEQ)
s = single_threshold(SEQ)
fails = []

# 0. the thresholds themselves must actually be hysteretic
if not TILT_ENTER > TILT_EXIT:
    fails.append("TILT_ENTER is not above TILT_EXIT - this is not hysteresis")

# 0b. and the class must refuse to be built the wrong way round
try:
    TiltGate(enter=math.radians(5), exit_=math.radians(15))
    fails.append("TiltGate accepted enter < exit without complaint")
except ValueError:
    pass

# 1. must not enter at 11 deg (below the 15 deg entry)
if h[2]:
    fails.append("entered at 11 deg, below the 15 deg entry threshold")

# 2. must hold through the brake: 18 -> 14 -> 11 -> 9 are all above exit
if not all(h[4:8]):
    fails.append("released during the brake; should hold until below 8 deg")

# 3. must release once level again
if h[9] or h[10]:
    fails.append("failed to release at 4 / 2 deg")

# 4. and must not re-enter at 12 deg
if h[11]:
    fails.append("re-entered at 12 deg, below the entry threshold")

# 5. the property that matters: tilt oscillating inside the band must not
#    chatter the gate. A single threshold flips on every sample here.
BAND = [12, 9, 12, 9, 12, 9, 12]
hb, sb = gate(BAND), single_threshold(BAND)
tr_hb = sum(1 for a, b in zip(hb, hb[1:]) if a != b)
tr_sb = sum(1 for a, b in zip(sb, sb[1:]) if a != b)
if tr_hb != 0:
    fails.append(f"chattered {tr_hb} times on tilt oscillating inside the band")
if tr_sb == 0:
    fails.append("band sequence does not exercise the single-threshold failure")

detail = ("ramp  deg  " + " ".join(f"{d:>2}" for d in SEQ) + "\n"
          "  single   " + "  ".join("T" if x else "." for x in s) + "\n"
          "  hyst     " + "  ".join("T" if x else "." for x in h) + "\n"
          "band  deg  " + " ".join(f"{d:>2}" for d in BAND) + "\n"
          "  single   " + "  ".join("T" if x else "." for x in sb)
          + f"   -> {tr_sb} transitions\n"
          "  hyst     " + "  ".join("T" if x else "." for x in hb)
          + f"   -> {tr_hb} transitions")
if fails:
    detail += "\n" + "\n".join(fails)

sys.exit(report("shipped tilt gate has hysteresis and cannot latch",
                not fails, detail))
