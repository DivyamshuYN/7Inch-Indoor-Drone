# Writing this yourself

If you want to build this rather than clone it. Each step is runnable on its
own and proves one thing before you add the next.

Read `01-mavlink-concepts.md` first — these steps assume it.

Everything here runs against SITL. No hardware.

---

## Setup

```
pip install pymavlink
```

Mission Planner → **SIMULATION** → **Multirotor**. If the HUD says
`PreArm: Motors: Check frame class and type`, the parameter set booted blank:
set `FRAME_CLASS=1`, `FRAME_TYPE=1`, `BATT_MONITOR=4`, Write Params, restart
SITL.

Your script connects to `tcp:127.0.0.1:5762`. Mission Planner holds 5760.

---

## Step 1 — a heartbeat

```python
from pymavlink import mavutil

conn = mavutil.mavlink_connection("tcp:127.0.0.1:5762")
hb = conn.wait_heartbeat(timeout=10)
print(hb)
```

**Expect:** a `HEARTBEAT` message printed.
**If it hangs:** nothing is listening on that port, or SITL is not running.

Now print `conn.target_system` and `conn.target_component`. Note the values —
you will come back to this.

## Step 2 — telemetry

Add a read loop:

```python
while True:
    msg = conn.recv_match(type='ATTITUDE', blocking=True, timeout=5)
    print(msg)
```

**Probably prints nothing.** ArduPilot does not stream unsolicited data over
a link it has not been told is a GCS. Ask for it:

```python
conn.mav.request_data_stream_send(
    conn.target_system, conn.target_component,
    mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)
```

**Now it prints.** That is your first lesson: silence is not always a bug in
your code.

## Step 3 — discover the discard behaviour yourself

Add a second read for a different type, in the same loop:

```python
while True:
    att = conn.recv_match(type='ATTITUDE', blocking=False)
    gps = conn.recv_match(type='GPS_RAW_INT', blocking=False)
    print(att is not None, gps is not None)
```

Watch how often both are None. Each call is consuming and **discarding** the
other's messages.

This is the single most important thing to internalise. Fix it by reading
once with no filter and caching by type:

```python
latest = {}

def pump():
    while True:
        m = conn.recv_match(blocking=False)
        if m is None:
            return
        latest[m.get_type()] = m
```

Now `pump()` then read `latest['ATTITUDE']` and `latest['GPS_RAW_INT']`. Both
populate. That function is the seed of `Link.pump()`.

## Step 4 — see the foreign heartbeat

With Mission Planner connected on 5760 and your script on 5762, print the
source of every heartbeat:

```python
pump()
hb = latest.get('HEARTBEAT')
if hb:
    print(hb.get_srcSystem(), hb.get_srcComponent(),
          mavutil.mode_string_v10(hb))
```

Run it for a minute. You will see **two** sources: `1 1` and `255 190`. The
second is Mission Planner, forwarded onto your link by ArduPilot.

Now you understand why pinning matters. Add it:

```python
if hb.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID \
        and hb.get_srcSystem() != 0:
    conn.target_system = hb.get_srcSystem()
    conn.target_component = hb.get_srcComponent()
```

and filter in `pump()` on `get_srcSystem()` / `get_srcComponent()`.

## Step 5 — change mode

```python
mode_id = conn.mode_mapping()['GUIDED']
conn.mav.command_long_send(
    conn.target_system, conn.target_component,
    mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode_id,
    0, 0, 0, 0, 0)
```

Then **confirm against the heartbeat**, not the ACK:

```python
hb = ...   # next heartbeat
assert mavutil.mode_string_v10(hb) == 'GUIDED'
```

Try it with a mode that cannot be entered and watch the ACK say one thing
while the heartbeat says another.

## Step 6 — arm, and learn why you retry

```python
conn.mav.command_long_send(
    conn.target_system, conn.target_component,
    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
    1, 0, 0, 0, 0, 0, 0)
ack = conn.recv_match(type='COMMAND_ACK', blocking=True, timeout=3)
print(ack.result)
```

On a freshly started SITL this will return `4` (FAILED) for the first
~30 seconds while the EKF settles. **Do not work around it with a sleep** —
wrap it in a retry loop and print the `STATUSTEXT` lines, which say exactly
which check is failing.

That is also the moment to add `MAV_CMD_RUN_PREARM_CHECKS`, so the vehicle
tells you what is wrong before you start guessing.

## Step 7 — take off, and watch the altitude

```python
conn.mav.command_long_send(
    conn.target_system, conn.target_component,
    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0,
    0, 0, 0, 0, 0, 0, 5.0)        # param7 = altitude
```

Then poll `GLOBAL_POSITION_INT.relative_alt / 1000.0` until it reaches
target. Do not skip this loop. "The ACK said accepted" and "the aircraft
climbed" are different claims.

## Step 8 — velocity, and discover the silent discard

```python
MASK = 0b0000111111000111
conn.mav.set_position_target_local_ned_send(
    0, conn.target_system, conn.target_component,
    mavutil.mavlink.MAV_FRAME_BODY_NED, MASK,
    0, 0, 0,  0.5, 0, 0,  0, 0, 0,  0, 0)
```

Send that at 10 Hz for three seconds and watch the map.

**Now try it while disarmed.** No ACK, no error, nothing moves, and your
script has no way of knowing. That is the experiment that justifies the state
gate — run it, so the gate is something you understand rather than something
you copied.

Then add the gate, and add the measurement: sample
`GLOBAL_POSITION_INT.vx/vy` (cm/s, NED) during the command window and assert
the vehicle reached a reasonable fraction of what you asked for.

## Step 9 — the obstacle loop

Start with a fake obstacle, no lidar:

```python
def read_forward():
    phase = (time.time() - t0) % 20.0
    ramp = phase / 10.0 if phase < 10 else (20 - phase) / 10.0
    return 3.0 - 2.5 * ramp
```

Map distance to speed with a linear ramp, send it at 10 Hz, and print on
state change. You now have obstacle braking against a simulated aircraft.

Add, in this order, and understand why each one is needed before adding it:

1. **Staleness.** No fresh scan for 0.5 s → stop. A frozen sensor must never
   read as clear.
2. **A tilt gate.** A tilted scan plane sees the floor. Compute the floor
   range at your flight height — `R = h / sin(θ)` — and pick a threshold that
   keeps it outside your slow-down distance.
3. **Hysteresis on that gate.** Build it with a single threshold first and
   watch it latch, because a multirotor tilts in order to brake. Then fix it.
   The failure is more memorable than the fix.
4. **Measured ground speed.** Commanding zero is not stopping.
5. **A divergence guard.** If measured speed exceeds anything you asked for,
   the estimator or controller is the problem; stop commanding and get out.

## Step 10 — real lidar, simulated aircraft

Swap `read_forward()` for the real sensor, keep everything else. Walk an
object at the lidar on your desk and watch the simulated vehicle brake.

**Verify the angle offset empirically** before trusting any arc — put an
object directly ahead and confirm the minimum range appears near 0°. Reading
it off the mounting drawing is how you end up braking for walls behind you.

## Step 11 — write the tests

For each guard, write a stub that makes the vehicle misbehave in exactly the
way that guard exists for, and assert the guard fires:

| guard | stub |
|---|---|
| state gate | leave the vehicle disarmed |
| source filter | inject a `MAV_TYPE_GCS` heartbeat on the same port |
| response check | make `send_velocity` a no-op |
| divergence guard | make `send_velocity` always send 1.5 m/s |
| tilt hysteresis | feed a tilt sequence, assert no chatter |

And one test for the healthy case, so the others cannot all pass on a loop
that never commands anything.

`tests/mock_autopilot.py` in this repo is about 50 lines and is enough to run
all of them with no SITL at all.

---

## The habit underneath all of this

For every stage, ask: **if this silently did nothing, how would I know?**

If the answer is "I wouldn't", that is where the next guard goes.
