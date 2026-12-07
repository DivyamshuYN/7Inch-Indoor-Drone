#!/usr/bin/env python3
"""
fclink - a thin, honest MAVLink client for talking to an ArduPilot vehicle.

WHAT THIS FILE IS FOR
---------------------
pymavlink gives you a raw message pipe. It does not give you:

  * a guarantee that you are talking to the autopilot and not to some other
    device on the same link,
  * a safe way to read several message types at once,
  * any notion of "did the vehicle actually do what I asked".

Those three gaps caused every bug this project ran into. This file closes
them, and the comments explain the reasoning so you can rebuild it yourself
rather than copy it.

READ THIS FIRST - THREE MAVLINK FACTS THAT DRIVE THE WHOLE DESIGN
-----------------------------------------------------------------

1. ADDRESSING. Every MAVLink message carries a source system id and a source
   component id. A "system" is a vehicle or a ground station; a "component"
   is a device inside it. ArduPilot's autopilot is normally system 1,
   component 1. Mission Planner identifies itself as system 255,
   component 190. When you send a command you address it to a specific
   system/component - and system 0 means BROADCAST, which everything on the
   link will act on. Sending to 0 by accident is a real hazard.

2. ARDUPILOT FORWARDS BROADCAST TRAFFIC BETWEEN LINKS. If Mission Planner is
   on SERIAL0 and your companion computer is on SERIAL1, the GCS's broadcast
   heartbeats are re-emitted onto SERIAL1. Your script WILL see heartbeats
   that are not the vehicle. See docs/01-mavlink-concepts.md.

3. recv_match(type=X) IS NOT A PEEK. It pulls messages off the buffer and
   silently DISCARDS every one that does not match X. Two pieces of code
   asking for different types will starve each other. This is the single
   most expensive misunderstanding in pymavlink.

Fact 3 is why this file has exactly ONE recv call, in Link.pump().
Facts 1 and 2 are why Link.connect() pins the target ids itself.
"""

import sys
import time

from pymavlink import mavutil

# The fallback every script uses when FC_CONN is unset. Kept here so the
# error messages can name it - an unset FC_CONN silently targeting the local
# machine is the most common "connection refused" on a companion computer.
DEFAULT_CONN = "tcp:127.0.0.1:5762"


class Link:
    """A MAVLink connection to one autopilot, with the guards described above.

    Usage:
        link = connect("tcp:127.0.0.1:5762")
        link.require_guided_armed()
        link.send_velocity(0.5)
    """

    # ------------------------------------------------------------------
    # Construction
    # ------------------------------------------------------------------
    def __init__(self, url, baud=921600):
        """`url` is a pymavlink connection string. The four you will use:

            tcp:HOST:PORT    connect out to a TCP server (SITL offers these)
            udpin:HOST:PORT  BIND this port and wait for someone to send to us
            udpout:HOST:PORT send to this address; used by the fake autopilot
            /dev/ttyAMA0     a real serial port (then `baud` matters)

        udpin vs udpout trips everyone up. The side that BINDS the port is
        `udpin`. If SITL is configured to send to the Pi, the Pi is `udpin`.
        """
        self.url = url

        # Announce the target BEFORE opening it. If the open fails hard, this
        # line is the only record of what was attempted.
        print(f"link -> {url}")

        # pymavlink opens the socket HERE, inside mavlink_connection(), before
        # connect() gets a chance to print anything. An unhandled failure
        # therefore produces a traceback that never names the address it tried
        # - which is useless when the usual cause is an unset FC_CONN falling
        # back to the default. Catch it and say what was attempted.
        try:
            self.m = mavutil.mavlink_connection(url, baud=baud)
        except ConnectionRefusedError:
            sys.exit(
                f"CONNECTION REFUSED to {url}\n"
                "  The host answered but nothing is listening on that port.\n"
                "  Refused is not the same as timed out: the network is fine.\n"
                "  Check, in this order:\n"
                "    1. echo $FC_CONN   - is it the address you meant?\n"
                "       It is per-shell. A new terminal, or a dropped SSH or\n"
                "       Raspberry Pi Connect session, loses it and this script\n"
                f"       silently falls back to {DEFAULT_CONN}.\n"
                "    2. Is SITL (or the autopilot) actually running?\n"
                "    3. Did it bind that port?\n"
                "         Windows:  netstat -an | findstr 576\n"
                "         Linux:    ss -ltn | grep 576\n")
        except Exception as exc:
            # Broad on purpose. pyserial, the socket layer and pymavlink each
            # raise their own types, and the only thing that matters to the
            # person at the terminal is WHICH ADDRESS failed and why.
            sys.exit(f"CANNOT OPEN {url}\n"
                     f"  {type(exc).__name__}: {exc}\n"
                     "  Serial: does the device exist (ls -l <dev>) and are you\n"
                     "    in the dialout group?  On a Pi 5 the GPIO UART is\n"
                     "    /dev/ttyAMA0 - /dev/serial0 is NOT it.\n"
                     "  Network: is the host reachable at all?  ping it first.\n"
                     f"  FC_CONN is currently: {url}")

        # Cache of the most recent message of each type FROM THE AUTOPILOT.
        # Keyed by message type string, e.g. 'ATTITUDE'. This exists because
        # of MAVLink fact 3 above: we read everything once and let callers
        # look things up, instead of letting them each call recv_match.
        self.latest = {}

        # Same, but for traffic from anything that is not the pinned
        # autopilot. Kept rather than dropped so you can SEE what else is on
        # the link while debugging - that is how the GCS-heartbeat bug was
        # finally identified.
        self.foreign = {}

        # Every STATUSTEXT the autopilot has sent. Prearm failures, mode
        # change refusals and EKF messages all arrive this way, and they are
        # the only explanation you will ever get for a refusal.
        self.texts = []

        # Arrival time of the most recent message of each type, so callers can
        # ask HOW OLD a value is. Without this, get() happily returns the same
        # cached message forever after a link failure and the caller cannot
        # tell a live vehicle from a dead one. A frozen attitude reads as
        # "perfectly level" and a frozen position reads as "stationary".
        self.received = {}

        # False until connect() has identified the autopilot. While False we
        # must accept traffic from anyone, because we do not yet know who the
        # autopilot is. After it is True, anything else is noise.
        self._pinned = False

    # ------------------------------------------------------------------
    # The single read loop
    # ------------------------------------------------------------------
    def pump(self, echo=True):
        """Drain the socket into the caches. THE ONLY recv IN THIS CODEBASE.

        Call this often. Everything else in the class reads self.latest,
        which pump() fills. If you add code that calls recv_match directly,
        you reintroduce the starvation bug described at the top of the file.

        `echo` controls whether STATUSTEXT is printed as it arrives. Leave it
        on: those lines are how the autopilot explains itself.
        """
        while True:
            # blocking=False returns None when the buffer is empty, which is
            # our exit condition. With no `type=` filter, nothing is
            # discarded - every message reaches one of the two caches.
            msg = self.m.recv_match(blocking=False)
            if msg is None:
                return

            msg_type = msg.get_type()

            # BAD_DATA is pymavlink's way of reporting bytes it could not
            # parse - a partial packet, or a serial glitch. Not an error
            # worth acting on; a few per minute on a real UART is normal.
            if msg_type == 'BAD_DATA':
                continue

            # ---- the source filter (MAVLink facts 1 and 2) ----
            # Anything not from the pinned autopilot is parked in `foreign`
            # and never reaches `latest`. Without this, a GCS heartbeat
            # forwarded by ArduPilot gets read as the vehicle's own state:
            # MAV_TYPE_GCS has custom_mode 0 and no armed bit, so the vehicle
            # appears disarmed and in an unmappable mode while it is in fact
            # armed and flying. That exact failure is in the README.
            if self._pinned and (
                    msg.get_srcSystem() != self.m.target_system
                    or msg.get_srcComponent() != self.m.target_component):
                self.foreign[msg_type] = msg
                continue

            if msg_type == 'STATUSTEXT':
                # The text field is bytes on some pymavlink versions and str
                # on others; normalise so callers never have to care.
                text = (msg.text if isinstance(msg.text, str)
                        else msg.text.decode(errors='replace'))
                self.texts.append(text)
                if echo:
                    print("   FC:", text)

            self.latest[msg_type] = msg
            self.received[msg_type] = time.time()

    # ------------------------------------------------------------------
    # Reading from the caches
    # ------------------------------------------------------------------
    def wait(self, msg_type, timeout=5):
        """Block until the NEXT message of `msg_type` arrives, or time out.

        The pop() is deliberate. Without it you would instantly get back a
        stale cached message and think it was fresh - which matters when you
        are waiting for a state CHANGE, such as a heartbeat that now reports
        GUIDED. Dropping the cached copy forces a genuinely new one.

        Note this never discards other message types, unlike recv_match.
        """
        deadline = time.time() + timeout
        self.latest.pop(msg_type, None)
        while time.time() < deadline:
            self.pump()
            if msg_type in self.latest:
                return self.latest[msg_type]
            time.sleep(0.02)          # 50 Hz poll; cheap, and keeps CPU sane
        return None

    def age(self, *msg_types):
        """Seconds since the newest of these message types last arrived.

        Returns +inf if none has ever been seen. Pass several types to get the
        OLDEST of them, which is the right question for "is my picture of the
        vehicle still current" - one stale stream is enough to invalidate it.

        WHY THIS MATTERS: get() returns a cached message with no indication of
        age. If the link dies, a control loop keeps reading the last ATTITUDE
        and GLOBAL_POSITION_INT forever and carries on computing tilt and
        ground speed from them. Nothing errors. The numbers look plausible.
        That is precisely the kind of silent failure this codebase exists to
        make loud, and the lidar had a staleness guard while the far more
        important telemetry path did not.
        """
        self.pump()
        now = time.time()
        oldest = 0.0
        for msg_type in msg_types:
            stamp = self.received.get(msg_type)
            if stamp is None:
                return float('inf')
            oldest = max(oldest, now - stamp)
        return oldest

    def get(self, msg_type):
        """Most recent cached message of this type, or None. Never blocks.

        Use this inside a control loop, where you want the freshest value
        available right now and must not stall if it has not arrived yet.
        Use wait() when you genuinely need to pause for something.
        """
        self.pump()
        return self.latest.get(msg_type)

    # ------------------------------------------------------------------
    # Connection
    # ------------------------------------------------------------------
    def connect(self, timeout=20, verbose=True):
        """Find the autopilot on this link and pin our target ids to it.

        WHY NOT pymavlink's wait_heartbeat()? Because it takes whatever
        heartbeat arrives first and sets target_system from it. On a link
        carrying a forwarded GCS heartbeat that is the wrong device. Observed
        in SITL: one script reported system 1 and the next reported system 0
        on the same port minutes apart. target_system = 0 is BROADCAST, so
        every subsequent command goes to everything on the link.

        We instead keep reading heartbeats until one looks like an autopilot.
        """
        if verbose:
            print("waiting for autopilot heartbeat ...")

        deadline = time.time() + timeout
        while time.time() < deadline:
            hb = self.wait('HEARTBEAT', timeout=3)
            if hb is None:
                continue

            # A ground station sets autopilot = MAV_AUTOPILOT_INVALID to say
            # "I am not a vehicle". That is the cleanest way to reject one.
            if hb.autopilot == mavutil.mavlink.MAV_AUTOPILOT_INVALID:
                continue

            # System 0 is the broadcast address and is never a real source.
            if hb.get_srcSystem() == 0:
                continue

            self.m.target_system = hb.get_srcSystem()
            self.m.target_component = hb.get_srcComponent()
            self._pinned = True

            # Anything cached before the filter was active may have come from
            # the wrong device, so throw it away rather than trust it.
            self.latest.clear()

            if verbose:
                print(f"CONNECTED  system={self.m.target_system} "
                      f"component={self.m.target_component}")

            # Ask the autopilot to stream telemetry. Without this, ArduPilot
            # sends very little unsolicited data over a link it does not
            # recognise as a GCS, and your ATTITUDE/GPS reads come back empty.
            # Args: stream id, rate in Hz, 1 = start (0 = stop).
            # MAV_DATA_STREAM_ALL at 10 Hz is generous but harmless on a
            # local link; drop it to 4 Hz on a slow telemetry radio.
            self.m.mav.request_data_stream_send(
                self.m.target_system, self.m.target_component,
                mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)
            return self

        sys.exit(f"NO AUTOPILOT HEARTBEAT on {self.url} after {timeout} s")

    # ------------------------------------------------------------------
    # Vehicle state
    # ------------------------------------------------------------------
    def mode(self, timeout=5):
        """Current flight mode as a string, e.g. 'GUIDED'. None on timeout.

        The mode lives in HEARTBEAT.custom_mode as a number whose meaning
        depends on the vehicle type, so mode_string_v10 does the lookup.
        If you ever see 'Mode(0x00000000)' the lookup FAILED - usually
        because you read a heartbeat from something that is not a copter.
        """
        hb = self.wait('HEARTBEAT', timeout)
        return None if hb is None else mavutil.mode_string_v10(hb)

    def armed(self, timeout=5):
        """True if motors are armed. None on timeout.

        Arm state is one bit inside HEARTBEAT.base_mode, not a field of its
        own, so it has to be masked out.
        """
        hb = self.wait('HEARTBEAT', timeout)
        if hb is None:
            return None
        return bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

    def require_guided_armed(self):
        """Exit unless the vehicle is armed AND in GUIDED. Call before any
        velocity command.

        WHY THIS IS NOT OPTIONAL: ArduCopter discards
        SET_POSITION_TARGET_LOCAL_NED unless it is in GUIDED. There is no
        COMMAND_ACK for that message and no error of any kind. A script
        without this check sends its entire sequence to a disarmed vehicle,
        hears nothing back, and prints 'complete'. A refusal is a result;
        a false pass is not.
        """
        hb = self.wait('HEARTBEAT', 5)
        if hb is None:
            sys.exit(f"no heartbeat from system {self.m.target_system} "
                     f"component {self.m.target_component} in 5 s")

        mode = mavutil.mode_string_v10(hb)
        armed = bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

        # Printing the source ids makes a repeat of the GCS-heartbeat bug
        # immediately visible instead of silently wrong.
        print(f"state: mode={mode} armed={armed}  "
              f"(from sys {hb.get_srcSystem()} comp {hb.get_srcComponent()})")

        if mode != 'GUIDED' or not armed:
            sys.exit("REFUSING TO SEND - vehicle must be ARMED and in GUIDED.\n"
                     "  Outside GUIDED these commands are silently discarded,\n"
                     "  so any 'success' printed below would be meaningless.\n"
                     "  Run sitl_02_takeoff.py first and leave it flying.")

    # ------------------------------------------------------------------
    # Commands
    # ------------------------------------------------------------------
    def run_prearm_checks(self, settle=3.0):
        """Ask the autopilot to run its arming checks and report.

        The verdict does NOT come back in the COMMAND_ACK - it arrives as
        STATUSTEXT, one line per failing check, e.g.
            'PreArm: Motors: Check frame class and type'
        pump() prints those, so just call this and watch. If nothing prints,
        the checks passed.
        """
        self.m.mav.command_long_send(
            self.m.target_system, self.m.target_component,
            mavutil.mavlink.MAV_CMD_RUN_PREARM_CHECKS,
            0,                       # confirmation counter, 0 for first send
            0, 0, 0, 0, 0, 0, 0)     # params 1-7, unused by this command
        deadline = time.time() + settle
        while time.time() < deadline:
            self.pump()
            time.sleep(0.1)

    def set_mode(self, name, timeout=10):
        """Request a flight mode by name. True if confirmed, False if not.

        Two things worth knowing:

        1. Mode numbers differ per vehicle type. mode_mapping() asks
           pymavlink for this vehicle's name -> number table, which it builds
           from the heartbeat's MAV_TYPE. Never hard-code the number.

        2. WE CONFIRM AGAINST THE HEARTBEAT, NOT THE ACK. An ACK means the
           command was received and accepted for processing. The vehicle can
           still fail to enter the mode - GUIDED needs a position estimate,
           and a vehicle with FRAME_CLASS unset has no initialised motors.
           The heartbeat is the only statement of what mode it is ACTUALLY in.
        """
        mapping = self.m.mode_mapping()
        if name not in mapping:
            sys.exit(f"mode {name} not in this vehicle's mode map")

        self.m.mav.command_long_send(
            self.m.target_system, self.m.target_component,
            mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,  # param1
            mapping[name],                                      # param2: mode
            0, 0, 0, 0, 0)                                      # params 3-7

        deadline = time.time() + timeout
        while time.time() < deadline:
            hb = self.wait('HEARTBEAT', timeout=2)
            if hb and mavutil.mode_string_v10(hb) == name:
                print(f"mode -> {name}")
                return True

        print(f"mode {name} REFUSED after {timeout} s")
        return False

    def arm(self, timeout=60):
        """Arm the motors, retrying until accepted or the timeout expires.

        WHY RETRY RATHER THAN SEND ONCE: ArduPilot refuses to arm while its
        EKF is still settling, which takes roughly 30 s from boot in SITL and
        can take longer on real hardware waiting for GPS. A single attempt
        fails almost every time on a freshly started vehicle. Retrying is not
        a hack - it is how a GCS behaves too.

        The reason for a refusal arrives as STATUSTEXT, which pump() prints.
        """
        print("arming ...")
        deadline = time.time() + timeout
        while time.time() < deadline:
            self.m.mav.command_long_send(
                self.m.target_system, self.m.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                1,                   # param1: 1 = arm, 0 = disarm
                0, 0, 0, 0, 0, 0)    # params 2-7 (param2=21196 forces, DON'T)

            ack = self.wait('COMMAND_ACK', timeout=3)
            # Always check ack.command. On a busy link you can receive an ACK
            # for a different command entirely and mistake it for yours.
            if ack and ack.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                if ack.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                    print("ARMED")
                    return True
                # Common results: 4 = FAILED (prearm check), 3 = DENIED.
                print(f"  refused (result={ack.result}) - retrying")
            time.sleep(2)
        return False

    def send_velocity(self, vx, vy=0.0, vz=0.0):
        """Command a body-frame velocity in m/s. MUST be repeated at >= 2 Hz.

        FRAME: MAV_FRAME_BODY_NED means the axes rotate with the aircraft -
            vx = forward (nose direction)
            vy = right
            vz = DOWN     <- positive vz descends. NED, not ENU.

        TYPE MASK: SET_POSITION_TARGET_LOCAL_NED carries position, velocity,
        acceleration, yaw and yaw rate all in one message. type_mask says
        which fields to IGNORE - a SET bit means "ignore this one". Bits,
        least significant first:

            bit 0  x          bit 3  vx         bit 6  afx
            bit 1  y          bit 4  vy         bit 7  afy
            bit 2  z          bit 5  vz         bit 8  afz
            bit 9  force      bit 10 yaw        bit 11 yaw_rate

        We want velocity only, so bits 3, 4, 5 are CLEAR and everything else
        is SET:

            0b0000 1111 1100 0111
                   |||| ||^^^ ^^^^-- bits 0-2 set   -> ignore position
                   |||| ||      ---- bits 3-5 clear -> USE velocity
                   ^^^^ ^^---------- bits 6-11 set  -> ignore accel/yaw

        Bit 9 (force) is set in this conventional mask even though it is a
        flag rather than an ignore bit; ArduPilot does not act on it here.
        This exact value is the one in ArduPilot's own documentation.

        THE 2 Hz RULE: ArduCopter treats a velocity target as valid for a
        short window. Stop sending and it reverts to holding position - which
        is a sensible safety default, but it means a control loop that pauses
        for a slow sensor read will stutter. These scripts send at 10 Hz.
        """
        TYPE_MASK_VELOCITY_ONLY = 0b0000111111000111

        self.m.mav.set_position_target_local_ned_send(
            0,                                   # time_boot_ms, 0 = now
            self.m.target_system, self.m.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_NED,
            TYPE_MASK_VELOCITY_ONLY,
            0, 0, 0,                             # x, y, z      (ignored)
            vx, vy, vz,                          # velocity     (used)
            0, 0, 0,                             # accel        (ignored)
            0, 0)                                # yaw, yaw_rate(ignored)


def connect(url, baud=921600, timeout=20, verbose=True):
    """Convenience wrapper: build a Link and connect it in one call."""
    return Link(url, baud).connect(timeout=timeout, verbose=verbose)
