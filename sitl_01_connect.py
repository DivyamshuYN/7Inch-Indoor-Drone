#!/usr/bin/env python3
"""
STAGE 1 of 4 - prove the link.

WHAT THIS PROVES
    Bytes flow both ways between this machine and the autopilot, the
    autopilot is who we think it is, and telemetry is streaming.

WHAT IT DELIBERATELY DOES NOT DO
    Send a single command. Nothing here can move anything. Run this first on
    any new link - new machine, new cable, new port - before anything that
    can act. If this stage fails, nothing after it is worth debugging.

RUN
    FC_CONN=tcp:127.0.0.1:5762  python3 sitl_01_connect.py     # SITL, local
    FC_CONN=udpin:0.0.0.0:14550 python3 sitl_01_connect.py     # over network
    FC_CONN=/dev/ttyAMA0        python3 sitl_01_connect.py     # real FC

PASS LOOKS LIKE
    CONNECTED  system=1 component=1
      roll=+0.07 pitch=+0.06
      GPS fix=6 sats=10
      ...
    OK
"""

import os
import time

from pymavlink import mavutil

from fclink import connect

# FC_CONN as an environment variable rather than a constant, so the SAME file
# runs against SITL, over the network and against real hardware with nothing
# edited. Editing a script between test environments is how a tested version
# and a flown version drift apart.
CONN = os.environ.get("FC_CONN", "tcp:127.0.0.1:5762")

# connect() blocks until it finds a heartbeat that genuinely came from an
# autopilot, then pins our target ids to it. See fclink.Link.connect for why
# pymavlink's own wait_heartbeat() is not good enough.
link = connect(CONN)

# ---------------------------------------------------------------------------
# Read telemetry for ten seconds.
#
# link.get() is non-blocking and returns the freshest cached message, which is
# the right shape for a loop. Under the hood each call pumps the socket, so
# the cache stays current and STATUSTEXT lines get printed as they arrive.
#
# Two separate get() calls for two message types is safe here ONLY because
# fclink reads everything into a cache. With raw pymavlink, a recv_match for
# ATTITUDE would throw away the GPS_RAW_INT messages and vice versa.
# ---------------------------------------------------------------------------
deadline = time.time() + 10
while time.time() < deadline:
    attitude = link.get('ATTITUDE')
    if attitude:
        # ATTITUDE carries radians. 57.3 is 180/pi - degrees are easier to
        # sanity-check against what you can see on the bench.
        print(f"  roll={attitude.roll * 57.3:+.2f} "
              f"pitch={attitude.pitch * 57.3:+.2f}")

    gps = link.get('GPS_RAW_INT')
    if gps:
        # fix_type: 0/1 = no fix, 2 = 2D, 3 = 3D, 4 = DGPS, 5 = RTK float,
        # 6 = RTK fixed. Anything >= 3 is usable for GUIDED outdoors.
        print(f"  GPS fix={gps.fix_type} sats={gps.satellites_visible}")

    time.sleep(0.5)

# One last state read, so the operator knows what mode the vehicle is sitting
# in before any later stage tries to change it.
heartbeat = link.get('HEARTBEAT')
if heartbeat:
    print(f"  mode={mavutil.mode_string_v10(heartbeat)}")

print("OK")
