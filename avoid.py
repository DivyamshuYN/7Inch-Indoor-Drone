#!/usr/bin/env python3
"""
Pure obstacle-avoidance decision logic. No I/O, no MAVLink, no lidar.

WHY THIS IS A SEPARATE FILE
    Everything here is a function of its arguments and nothing else, so it
    can be unit-tested directly with no simulator, no network and no
    hardware. The tests import THIS code rather than reimplementing it - a
    test that carries its own copy of the logic can pass while the shipped
    version is broken, which is worse than no test.

    sitl_04_lidar_brake.py handles the I/O and calls into here for every
    decision.
"""

import math

# --- obstacle response profile ---------------------------------------------
# A linear ramp between two distances. Simple on purpose: a first-order
# response you can predict by eye is worth more during bring-up than a
# smoother curve you have to trust.
STOP_M = 1.0       # inside this, full stop
SLOW_M = 2.0       # start slowing here
MAX_V = 0.5        # m/s when the path is clear

# --- tilt gate thresholds --------------------------------------------------
# HYSTERESIS IS NOT OPTIONAL HERE, AND THIS IS THE SUBTLE BIT.
#
# The gate exists because a tilted scan plane can see the FLOOR and report it
# as an obstacle. So: when the aircraft is tilted, do not trust the lidar.
#
# The first version used one threshold - tilt > 10 deg -> brake. That latches.
# A multirotor tilts IN ORDER TO decelerate, so the brake produces the tilt
# that holds the gate shut, and the state can never clear. Observed:
#     TILTED  tilt=11.4deg -> vx=0.00  gs=1.13
#     TILTED  tilt=10.5deg -> vx=0.00  gs=1.78   <- speeding up, still latched
#
# SIZING THE ENTRY THRESHOLD. Floor range for a beam tilted down by theta is
# R = h / sin(theta), where h is height above ground:
#     h = 1.5 m:  15deg -> 5.8 m,  20deg -> 4.4 m,  30deg -> 3.0 m
#     h = 0.5 m:  15deg -> 1.9 m  <- inside SLOW_M, false obstacle
# At 1.5 m AGL every value is outside SLOW_M, so no false trigger. Hence the
# operating constraint: fly at 1.5 m or above indoors.
TILT_ENTER = math.radians(15)
TILT_EXIT = math.radians(8)


def decide(forward_m):
    """Map distance ahead (metres) to a forward speed. -> (speed, state_name).

    Fail-safe by construction: every path that is not a confident "clear"
    returns a lower speed, and the unknown case returns zero.
    """
    # NaN check: `x != x` is only true for NaN. A NaN distance must never
    # fall through to the comparisons below, which would all be False and
    # would silently return MAX_V - the worst possible answer to "I don't
    # know how far away the wall is".
    if forward_m is None or forward_m != forward_m:
        return 0.0, "NO DATA"
    if forward_m < STOP_M:
        return 0.0, "STOP"
    if forward_m < SLOW_M:
        # Linear ramp: MAX_V at SLOW_M, zero at STOP_M.
        return MAX_V * (forward_m - STOP_M) / (SLOW_M - STOP_M), "SLOW"
    return MAX_V, "CLEAR"


class TiltGate:
    """Schmitt trigger on airframe tilt. Enter high, leave low.

    Between the two thresholds the state is UNCHANGED - that is the whole
    point, and it is what stops the gate chattering while the aircraft is
    working through the band on its way to or from a brake.

    Usage:
        gate = TiltGate()
        if gate.update(tilt_radians):
            ...   # do not trust the lidar
    """

    def __init__(self, enter=TILT_ENTER, exit_=TILT_EXIT):
        if enter <= exit_:
            raise ValueError("enter threshold must be above exit threshold, "
                             "otherwise this is not hysteresis")
        self.enter = enter
        self.exit = exit_
        self.tilted = False

    def update(self, tilt_rad):
        """Feed one tilt sample. Returns the current gate state."""
        if tilt_rad > self.enter:
            self.tilted = True
        elif tilt_rad < self.exit:
            self.tilted = False
        return self.tilted
