#!/usr/bin/env python3
"""
STAGE 3 of 4 - body-frame velocity control, with the response measured.

WHAT THIS PROVES
    The vehicle follows velocity targets we generate. This is the primitive
    the whole obstacle-avoidance loop is built on, so it gets proven on its
    own before anything depends on it.

TWO SEPARATE CHECKS, AND THEY ARE NOT THE SAME THING
    1. STATE GATE - is the vehicle armed and in GUIDED?
       ArduCopter discards SET_POSITION_TARGET_LOCAL_NED outside GUIDED with
       no ACK and no error. A script without this check sends its whole
       sequence to a disarmed vehicle and prints success.

    2. RESPONSE CHECK - did it actually move?
       The vehicle can be armed, in GUIDED, and accepting every target while
       going nowhere: no position estimate, or a GCS 'Fly To Here' overriding
       us. Packets being accepted is not evidence of control. So we measure
       peak ground speed and net displacement per phase, and exit non-zero if
       a non-zero command produced no motion.

RUN  (after sitl_02_takeoff.py, with the vehicle still flying)
    FC_CONN=tcp:127.0.0.1:5762  python3 sitl_03_velocity.py

EXIT CODES
    0  commands accepted and the vehicle responded
    1  state gate refused (not armed, or not in GUIDED)
    2  commands accepted but the vehicle did not move
"""

import math
import os
import sys
import time

from fclink import connect

CONN = os.environ.get("FC_CONN", "tcp:127.0.0.1:5762")

COMMANDED_V = 0.5      # m/s we ask for
MIN_FRACTION = 0.5     # peak speed must reach this fraction of the command.
                       # Deliberately loose: a real vehicle accelerates and
                       # decelerates within each 3 s phase, so it will not
                       # sit at the commanded speed for the whole window. We
                       # are testing "did it respond", not tracking accuracy.

link = connect(CONN)
link.require_guided_armed()        # exits 1 if the state is wrong


# ---------------------------------------------------------------------------
# Position helpers.
#
# GLOBAL_POSITION_INT reports lat/lon as integers scaled by 1e7 (degrees) and
# velocity as cm/s in the NED frame. Everything below converts to degrees and
# m/s immediately so the rest of the code deals in sane units.
# ---------------------------------------------------------------------------
def current_position():
    """(lat, lon) in degrees, or None if nothing has arrived yet."""
    p = link.get('GLOBAL_POSITION_INT')
    return None if p is None else (p.lat / 1e7, p.lon / 1e7)


def distance_between(a, b):
    """Great-circle distance in metres, flat-earth approximation.

    Valid here because the distances are a few metres. 111320 m is one degree
    of latitude; a degree of longitude shrinks by cos(latitude) as you move
    away from the equator, hence the correction on the longitude term.
    Do not reuse this for distances over a few kilometres.
    """
    d_lat_m = (b[0] - a[0]) * 111320.0
    d_lon_m = (b[1] - a[1]) * 111320.0 * math.cos(math.radians(a[0]))
    return math.hypot(d_lat_m, d_lon_m)


def hold(vx, vy, vz, seconds, label):
    """Command one velocity for `seconds`, measuring what the vehicle did.

    Returns (peak_ground_speed_m_s, distance_moved_m).
    """
    start = current_position()
    peak_speed = 0.0

    print(f"{label:9s} cmd vx={vx:+.2f} vy={vy:+.2f} vz={vz:+.2f}  {seconds}s")

    deadline = time.time() + seconds
    while time.time() < deadline:
        # Resend every iteration. ArduCopter expires a velocity target after
        # a short window and reverts to holding position, so a target must be
        # refreshed at >= 2 Hz. 10 Hz here gives comfortable margin.
        link.send_velocity(vx, vy, vz)

        position = link.get('GLOBAL_POSITION_INT')
        if position is not None:
            # vx/vy here are the vehicle's measured NED velocity in cm/s,
            # NOT our command. This is the independent measurement that makes
            # the check meaningful - it comes from the EKF, not from us.
            speed = math.hypot(position.vx, position.vy) / 100.0
            peak_speed = max(peak_speed, speed)

        time.sleep(0.1)

    end = current_position()
    moved = distance_between(start, end) if (start and end) else float('nan')
    print(f"          -> peak {peak_speed:4.2f} m/s   moved {moved:5.2f} m")
    return peak_speed, moved


# ---------------------------------------------------------------------------
# The test sequence: out and back, with a settle between each leg.
#
# Out-and-back rather than a single leg so the vehicle finishes roughly where
# it started. On a real aircraft in a confined space that matters.
# ---------------------------------------------------------------------------
results = [
    ("forward", COMMANDED_V, *hold(+COMMANDED_V, 0, 0, 3, "forward:")),
    ("stop", 0.0, *hold(0, 0, 0, 2, "stop:")),
    ("back", -COMMANDED_V, *hold(-COMMANDED_V, 0, 0, 3, "back:")),
    ("stop", 0.0, *hold(0, 0, 0, 2, "stop:")),
]

# ---------------------------------------------------------------------------
# Verdict.
#
# Only the non-zero commands are assertable. A 'stop' phase legitimately
# shows a non-zero peak because the vehicle is still decelerating when the
# phase begins - asserting it reached zero would fail on a healthy vehicle.
# ---------------------------------------------------------------------------
print("\n--- response check ---")
failed = []
for name, commanded, peak, moved in results:
    if abs(commanded) > 0:
        required = abs(commanded) * MIN_FRACTION
        ok = peak >= required
        print(f"  {name:8s} cmd {abs(commanded):.2f}  peak {peak:.2f}  "
              f"need >= {required:.2f}  {'OK' if ok else 'NO RESPONSE'}")
        if not ok:
            failed.append(name)
    else:
        print(f"  {name:8s} cmd 0.00  peak {peak:.2f}  (coasting to a stop)")

if failed:
    print("\nFAIL - commands were accepted but the vehicle did not move.")
    print("  The link is fine; the vehicle is not following velocity targets.")
    print("  Check that it is still in GUIDED and that nothing else is")
    print("  commanding it (a GCS 'Fly To Here' overrides your targets).")
    sys.exit(2)

print("\nPASS - velocity targets accepted AND the vehicle responded.")
print("Watch the Mission Planner map: the icon should have moved out and back.")
