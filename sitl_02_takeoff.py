#!/usr/bin/env python3
"""
STAGE 2 of 4 - mode change, arm, and a GUIDED takeoff.

WHAT THIS PROVES
    The autopilot accepts commands from us, not just telemetry requests, and
    the vehicle will enter GUIDED, arm, and climb under our control.

    This is the first stage that can move the aircraft. SITL ONLY until every
    stage has passed, then props off before anything else.

THE SEQUENCE AND WHY IT IS IN THIS ORDER
    1. connect          - know who we are talking to
    2. wait for 3D fix  - GUIDED needs a position estimate; arming before one
                          exists just produces a refusal you have to decode
    3. run prearm checks- ask the vehicle to tell us what is wrong BEFORE we
                          start guessing at refusals
    4. set GUIDED       - must precede arming; ArduCopter will not arm into
                          GUIDED from some modes, and a takeoff command is
                          only meaningful in GUIDED or AUTO
    5. arm              - with retries, because the EKF needs time to settle
    6. takeoff          - and then watch the altitude actually change

    Each step fails loudly with the autopilot's own words rather than a
    generic error. That is the whole point of step 3.

RUN
    FC_CONN=tcp:127.0.0.1:5762  python3 sitl_02_takeoff.py
"""

import os
import sys
import time

from pymavlink import mavutil

from fclink import connect

CONN = os.environ.get("FC_CONN", "tcp:127.0.0.1:5762")
TARGET_ALTITUDE = 5.0      # metres above the takeoff point

link = connect(CONN)

# ---------------------------------------------------------------------------
# STEP 1 - wait for a usable position fix.
#
# GUIDED is a position-controlled mode: the autopilot has to know where it is
# before it will accept responsibility for holding station. Outdoors that
# comes from GPS. Indoors it does NOT - you need optical flow or fiducial
# markers, and this check will sit here forever without them. That limitation
# is real and is called out in the README.
# ---------------------------------------------------------------------------
print("waiting for 3D fix ...")
deadline = time.time() + 30
have_fix = False
while time.time() < deadline:
    gps = link.get('GPS_RAW_INT')
    if gps and gps.fix_type >= 3:          # 3 = 3D fix, see stage 1 comments
        print(f"  fix={gps.fix_type} sats={gps.satellites_visible}")
        have_fix = True
        break
    time.sleep(0.5)

if not have_fix:
    sys.exit("no 3D fix in 30 s")

# ---------------------------------------------------------------------------
# STEP 2 - ask the autopilot to run its arming checks and say what fails.
#
# Do this BEFORE attempting anything, not after something is refused. The
# results arrive as STATUSTEXT and fclink prints them, so a blank response
# here means the checks passed. A typical failure on a fresh SITL:
#     PreArm: Motors: Check frame class and type       (FRAME_CLASS is 0)
#     PreArm: 3D Accel calibration needed
# ---------------------------------------------------------------------------
print("prearm status ...")
link.run_prearm_checks()

# ---------------------------------------------------------------------------
# STEP 3 - enter GUIDED.
#
# set_mode confirms against the heartbeat rather than the ACK, because an ACK
# only means "command received". See fclink.Link.set_mode.
# ---------------------------------------------------------------------------
if not link.set_mode('GUIDED'):
    sys.exit("GUIDED refused - fix the prearm messages above first.\n"
             "  Most common cause on a fresh SITL: FRAME_CLASS = 0.\n"
             "  Set FRAME_CLASS=1 and FRAME_TYPE=1 in Mission Planner, "
             "write params, restart SITL.")

# ---------------------------------------------------------------------------
# STEP 4 - arm, retrying while the EKF settles.
# ---------------------------------------------------------------------------
if not link.arm():
    sys.exit("could not arm in 60 s - see the FC: lines above")

# motors_armed_wait() blocks until the armed bit actually appears in the
# heartbeat. The ACK said "accepted"; this confirms it happened. Belt and
# braces, and it costs nothing.
link.m.motors_armed_wait()

# ---------------------------------------------------------------------------
# STEP 5 - command the takeoff.
#
# MAV_CMD_NAV_TAKEOFF takes the target altitude in param7. Params 1-6 are
# pitch, empty, empty, yaw, lat, lon - all zero for a copter takeoff in place.
#
# Unlike a velocity target, this one DOES produce a COMMAND_ACK, so check it.
# result=4 (MAV_RESULT_FAILED) when the vehicle is already flying: ArduCopter
# refuses to take off unless it believes it is on the ground.
# ---------------------------------------------------------------------------
link.m.mav.command_long_send(
    link.m.target_system, link.m.target_component,
    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0,
    0, 0, 0, 0,                 # params 1-4: pitch, unused, unused, yaw
    0, 0,                       # params 5-6: lat, lon (0 = current position)
    TARGET_ALTITUDE)            # param 7

ack = link.wait('COMMAND_ACK', timeout=5)
if (ack and ack.command == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF
        and ack.result != mavutil.mavlink.MAV_RESULT_ACCEPTED):
    sys.exit(f"takeoff refused (result={ack.result})")

print(f"takeoff -> {TARGET_ALTITUDE} m")

# ---------------------------------------------------------------------------
# STEP 6 - watch the altitude change.
#
# An accepted takeoff command is not a takeoff. This loop is the difference
# between "the autopilot said yes" and "the aircraft climbed". Same principle
# as the response check in stage 3.
#
# relative_alt is millimetres above the takeoff point. `alt` in the same
# message is above mean sea level, which is not what you want here.
# ---------------------------------------------------------------------------
deadline = time.time() + 60
reached = False
while time.time() < deadline:
    position = link.get('GLOBAL_POSITION_INT')
    if position:
        altitude = position.relative_alt / 1000.0
        print(f"  alt {altitude:5.2f} m")
        # 95% rather than 100%: the climb asymptotes as it approaches target
        # and waiting for an exact match can hang for a long time.
        if altitude >= TARGET_ALTITUDE * 0.95:
            print("TARGET ALTITUDE REACHED")
            reached = True
            break
    time.sleep(0.5)

if not reached:
    print("timed out climbing")

# The script exits here and the vehicle keeps hovering. In GUIDED, a vehicle
# that stops receiving commands holds position - it does not need us attached.
print("\nvehicle left ARMED and hovering in GUIDED - it holds position with no")
print("GCS attached, so you can exit here and run sitl_03_velocity.py next.")
