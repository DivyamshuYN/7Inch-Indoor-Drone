#!/usr/bin/env python3
"""
STAGE 4 of 4 - the obstacle loop: lidar in, velocity out.

WHAT THIS IS
    A 2D lidar scans a plane around the aircraft. We take the nearest return
    in an arc about the nose, convert distance into a forward speed, and send
    that speed as a GUIDED velocity target. Close obstacle, slow down. Very
    close, stop.

HARDWARE IN THE LOOP - THE REASON THIS STAGE EXISTS
    With --sim it generates a fake obstacle and needs no lidar at all.
    Without --sim it drives a REAL YDLidar X2 sitting on your desk while the
    aircraft is still simulated. Walk an object at the lidar and watch the
    simulated vehicle brake. Real sensor, real decision code, no airframe at
    risk. This is the highest-value test in the whole project, and it costs
    nothing but a USB port.

RUN
    FC_CONN=tcp:127.0.0.1:5762  python3 sitl_04_lidar_brake.py --sim
    FC_CONN=udpin:0.0.0.0:14550 python3 sitl_04_lidar_brake.py     # real X2

EXIT CODES
    0  clean exit (Ctrl+C)
    1  state gate refused (not armed, or not in GUIDED)
    3  divergence abort - the vehicle outran its commands
"""

import math
import os
import sys
import time

CONN = os.environ.get("FC_CONN", "tcp:127.0.0.1:5762")

# The decision logic lives in avoid.py: pure functions of their arguments,
# no I/O, unit-tested directly. This file does the I/O and calls into it.
#   STOP_M / SLOW_M / MAX_V  - the distance -> speed ramp
#   decide()                 - that ramp, plus the fail-safe unknown case
#   TiltGate                 - the hysteresis gate, see avoid.py for sizing
from avoid import STOP_M, SLOW_M, MAX_V, decide, TiltGate

RATE_HZ = 10       # control loop rate. Must stay above the 2 Hz minimum for
                   # GUIDED velocity targets with margin for a slow scan.
STALE_S = 0.5      # no fresh scan for this long -> stop. A frozen lidar must
                   # never read as "clear"; failure has to be fail-safe.

# Telemetry staleness. The same argument as STALE_S, applied to the link.
# link.get() returns a cached message with no indication of age, so a dead
# link leaves this loop computing tilt and ground speed from frozen values
# forever. A frozen attitude reads as perfectly level and a frozen position
# reads as stationary - both of which look healthy. More generous than
# STALE_S because telemetry arrives at whatever rate the autopilot and the
# link can manage, and a Wi-Fi hop adds jitter a UART does not.
TELEM_STALE_S = 1.5

SIM = "--sim" in sys.argv

# --- divergence guard ------------------------------------------------------
# If measured ground speed runs far past anything we ever asked for, the
# problem is the estimator or the controller, not the lidar. Seen for real
# with EKF compass variance pegged at the failsafe threshold: commanded
# 0.00 m/s, measured 1.78 m/s. Continuing to command in that state is feeding
# a diverging loop.
#
# Aborting is the SAFE action, not a risky one: in GUIDED a vehicle that
# stops receiving targets holds position.
RUNAWAY_V = 2.0 * MAX_V
RUNAWAY_S = 3.0

# ===========================================================================
# LIDAR - two interchangeable implementations behind one function.
#
# Both define read_forward() -> metres to the nearest obstacle ahead, or None
# if no scan was available. Everything below this block is identical whether
# the lidar is real or fake, which is what makes the simulated mode a genuine
# test of the control logic rather than a separate code path.
# ===========================================================================
if SIM:
    _sim_start = time.time()

    # Fault injection, simulated lidar ONLY. This is the software equivalent
    # of pulling the USB cable, which is the test you should also do by hand
    # in Phase C. It exists so the staleness path can be exercised
    # automatically; it cannot affect the real-lidar branch below.
    #   SIM_STALE_AFTER=5   stop returning scans 5 s in
    #   SIM_FIXED_M=3.0     hold a constant distance instead of the sweep
    _SIM_STALE_AFTER = float(os.environ.get("SIM_STALE_AFTER") or 0)
    _SIM_FIXED_M = os.environ.get("SIM_FIXED_M")

    def read_forward():
        """Fake obstacle closing from 3.0 m to 0.5 m and back, 20 s period.

        Deliberately sweeps through every threshold so one run exercises
        CLEAR, SLOW and STOP in both directions.

        Returns None once SIM_STALE_AFTER has elapsed, which is what a real
        lidar does when it stops answering.
        """
        elapsed = time.time() - _sim_start

        if _SIM_STALE_AFTER and elapsed > _SIM_STALE_AFTER:
            return None

        if _SIM_FIXED_M is not None:
            return float(_SIM_FIXED_M)

        phase = elapsed % 20.0
        # triangle wave: 0 -> 1 over the first half, 1 -> 0 over the second
        ramp = phase / 10.0 if phase < 10 else (20 - phase) / 10.0
        return 3.0 - 2.5 * ramp

    def stop_lidar():
        pass

else:
    try:
        import ydlidar
    except ImportError:
        sys.exit("ydlidar module not found.\n"
                 "  The real-lidar path needs the YDLidar SDK, which is installed\n"
                 "  on your Raspberry Pi - not on Windows.\n"
                 "  To run the brake loop here against SITL, add --sim:\n"
                 "      python sitl_04_lidar_brake.py --sim")

    # Rotation of the lidar's zero angle relative to the aircraft nose, in
    # degrees. VERIFY THIS EMPIRICALLY before trusting any arc: put an object
    # directly ahead and confirm the minimum range appears near 0 deg. Guessing
    # it from the mounting drawing is how you end up braking for walls behind you.
    ANGLE_OFFSET = 0.0

    ydlidar.os_init()
    _lidar = ydlidar.CYdLidar()
    # These settings are specific to the YDLidar X2/X2L. Other models differ -
    # single-channel vs dual, baud rate and sample rate in particular.
    for prop, value in [
            (ydlidar.LidarPropSerialPort, "/dev/ttyUSB0"),
            (ydlidar.LidarPropSerialBaudrate, 115200),
            (ydlidar.LidarPropLidarType, ydlidar.TYPE_TRIANGLE),
            (ydlidar.LidarPropDeviceType, ydlidar.YDLIDAR_TYPE_SERIAL),
            (ydlidar.LidarPropScanFrequency, 7.0),
            (ydlidar.LidarPropSampleRate, 3),
            (ydlidar.LidarPropSingleChannel, True)]:
        _lidar.setlidaropt(prop, value)

    _lidar.initialize()
    _lidar.turnOn()
    _scan = ydlidar.LaserScan()

    def read_forward():
        """Nearest return in a +/-45 deg arc about the nose, in metres.

        Returns None if no scan was ready (the caller treats that as stale),
        or +inf if the arc is empty out to the sensor's range.
        """
        if not _lidar.doProcessSimple(_scan):
            return None

        nearest = float('inf')
        for point in _scan.points:
            # Reject returns closer than 0.15 m - those are the sensor seeing
            # its own housing or the airframe - and beyond 8 m, the X2's
            # usable range. Noise outside the valid band must never become a
            # braking decision.
            if not (0.15 < point.range < 8.0):
                continue

            # Normalise to 0..360 so the wrap-around test below is simple.
            bearing = (math.degrees(point.angle) + ANGLE_OFFSET) % 360
            # The forward arc straddles zero, so it is two ranges, not one.
            if bearing <= 45 or bearing >= 315:
                nearest = min(nearest, point.range)

        return nearest if nearest < 90 else float('inf')

    def stop_lidar():
        _lidar.turnOff()
        _lidar.disconnecting()

# ===========================================================================
# FLIGHT CONTROLLER
# ===========================================================================
from fclink import connect          # noqa: E402  (import here so --sim with
                                    # no autopilot still reports lidar errors
                                    # first, which is the more likely fault)

link = connect(CONN)
print(f"lidar={'SIM' if SIM else 'REAL'}")
link.require_guided_armed()         # exits 1 if the state is wrong


# States in which we are asking the vehicle to be stationary. Used for the
# "commanded a stop but it isn't stopping" check below.
BRAKE_STATES = ("STOP", "STALE LIDAR", "STALE TELEM", "TILTED", "NO DATA")

# States in which the measured ground speed is NOT trustworthy evidence, so
# the guards below must not draw conclusions from it:
#   TILTED      - tilt is how a multirotor brakes, so flagging it as a failure
#                 to brake is circular.
#   STALE TELEM - the ground speed is a frozen sample. It is neither evidence
#                 that the vehicle stopped nor that it ran away.
GS_NOT_EVIDENCE = ("TILTED", "STALE TELEM")
GS_STOPPED = 0.2        # m/s - above this, it is still moving
BRAKE_GRACE = 2.0       # s to allow for deceleration before complaining

tilt = 0.0
last_good_scan = 0.0
last_state = None
state_since = time.time()
last_warning = 0.0
tilt_gate = TiltGate()
runaway_since = None

try:
    while True:
        # ---- 1. read vehicle attitude -------------------------------------
        attitude = link.get('ATTITUDE')
        if attitude:
            # Worst-case tilt on either axis. Using max() rather than the
            # true tilt angle is conservative and cheap.
            tilt = max(abs(attitude.roll), abs(attitude.pitch))

        # ---- 2. tilt gate with hysteresis ---------------------------------
        # Between the two thresholds the state is unchanged, which is exactly
        # what stops the chatter. Thresholds and their sizing live in avoid.py.
        tilted = tilt_gate.update(tilt)

        # ---- 3. read the lidar --------------------------------------------
        forward_m = read_forward()
        if forward_m is not None:
            last_good_scan = time.time()
        scan_is_stale = (time.time() - last_good_scan) > STALE_S

        # ---- 3b. is our picture of the VEHICLE still current? -------------
        # Checked after the reads above so this cycle's pump() has run.
        telemetry_age = link.age('ATTITUDE', 'GLOBAL_POSITION_INT')

        # ---- 4. decide ----------------------------------------------------
        # Priority order matters, worst-known-state first:
        #   stale telemetry > stale lidar > tilted > distance
        # If we cannot see the VEHICLE, nothing else we compute is meaningful -
        # the tilt gate and the ground-speed guards are both reading frozen
        # values at that point, so they would silently report "all fine".
        if telemetry_age > TELEM_STALE_S:
            vx, state = 0.0, "STALE TELEM"
        elif scan_is_stale:
            vx, state = 0.0, "STALE LIDAR"
        elif tilted:
            vx, state = 0.0, "TILTED"
        else:
            vx, state = decide(forward_m)

        # ---- 5. command ---------------------------------------------------
        link.send_velocity(vx)

        # ---- 6. measure what actually happened ----------------------------
        # Commanding 0.00 is not the same event as stopping. On the Pi there
        # is no Mission Planner in front of you to tell them apart, so the
        # loop has to report it itself.
        position = link.get('GLOBAL_POSITION_INT')
        ground_speed = (math.hypot(position.vx, position.vy) / 100.0
                        if position is not None else float('nan'))

        # ---- 7. report on state change ------------------------------------
        # Printing only on transition keeps a long run readable; printing
        # every cycle at 10 Hz buries the signal.
        distance_text = (f"{forward_m:5.2f}"
                         if isinstance(forward_m, float) and forward_m < 90
                         else "  -- ")
        if state != last_state:
            print(f"  {state:12s} fwd={distance_text}  "
                  f"tilt={math.degrees(tilt):4.1f}deg"
                  f"  -> vx={vx:4.2f}  gs={ground_speed:4.2f}")
            last_state = state
            state_since = time.time()

        # ---- 8. guard: a commanded stop that does not stop ----------------
        # See GS_NOT_EVIDENCE above for why two states are excluded.
        if (state in BRAKE_STATES and state not in GS_NOT_EVIDENCE
                and ground_speed == ground_speed          # not NaN
                and time.time() - state_since > BRAKE_GRACE
                and ground_speed > GS_STOPPED
                and time.time() - last_warning > 2.0):    # rate-limit
            print(f"  !! {state} for {time.time() - state_since:.0f}s "
                  f"but groundspeed is {ground_speed:.2f} m/s "
                  f"- VEHICLE IS NOT STOPPING")
            last_warning = time.time()

        # ---- 9. guard: divergence -----------------------------------------
        # Needs to be SUSTAINED, not instantaneous: a single bad EKF sample
        # should not abort a flight.
        # A frozen ground speed must never trigger an abort either - it is not
        # a measurement any more, it is the last thing we happened to hear.
        if (state not in GS_NOT_EVIDENCE
                and ground_speed == ground_speed and ground_speed > RUNAWAY_V):
            if runaway_since is None:
                runaway_since = time.time()
            elif time.time() - runaway_since > RUNAWAY_S:
                for _ in range(5):
                    link.send_velocity(0.0)
                    time.sleep(0.05)
                print(f"\nABORT - groundspeed {ground_speed:.2f} m/s exceeded "
                      f"{RUNAWAY_V:.2f} m/s for {RUNAWAY_S:.0f}s while "
                      f"commanding at most {MAX_V:.2f} m/s.")
                print("  The vehicle is not tracking the commanded velocity.  That is an")
                print("  estimator or controller problem, not an obstacle problem - check")
                print("  EKF status (compass/velocity variance) before running this again.")
                print("  Zero velocity sent; in GUIDED the vehicle will hold position.")
                sys.exit(3)
        else:
            # Reset as soon as speed is back in range, so only a continuous
            # excursion counts.
            runaway_since = None

        time.sleep(1.0 / RATE_HZ)

except KeyboardInterrupt:
    # Send zeros several times on the way out. A single packet can be lost,
    # and leaving a stale non-zero target behind means the vehicle keeps
    # drifting for the length of the GUIDED timeout.
    for _ in range(5):
        link.send_velocity(0.0)
        time.sleep(0.05)
    print("\nstopped, zero velocity sent")

finally:
    # Always release the lidar, including after the divergence abort.
    stop_lidar()
