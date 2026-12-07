# `sitl_02_takeoff.py` — stage 2, arm and climb

The first script that can move the aircraft. SITL only until every stage has
passed, then props off before anything else.

---

## What it proves

The autopilot accepts **commands** from us, not just telemetry requests, and
the vehicle will enter GUIDED, arm, and climb under our control.

---

## The sequence, and why it is in this order

| # | step | why here |
|---|---|---|
| 1 | connect | know who we are talking to |
| 2 | wait for 3D fix | GUIDED needs a position estimate; arming before one exists produces a refusal you then have to decode |
| 3 | run prearm checks | **ask the vehicle what is wrong before guessing at refusals** |
| 4 | set GUIDED | must precede arming; a takeoff command is only meaningful in GUIDED or AUTO |
| 5 | arm | with retries, because the EKF needs time to settle |
| 6 | takeoff | and then watch the altitude actually change |

Step 3 is the one people skip, and it is the one that saves the time. Every
later failure announces its own cause in the output of that call.

---

## Walkthrough

### Step 1 — the fix wait is a real constraint

```python
if gps and gps.fix_type >= 3:
```

GUIDED is a position-controlled mode. Outdoors that comes from GPS. **Indoors
it does not** — you need optical flow or fiducial markers, and this loop will
sit here for its full 30 s without them. That is not a bug in the script; it
is the unsolved problem in the project.

### Step 2 — prearm checks

```python
link.run_prearm_checks()
```

The verdict does **not** come back in the `COMMAND_ACK`. It arrives as
STATUSTEXT, one line per failing check, which `pump()` prints:

```
   FC: PreArm: Motors: Check frame class and type
   FC: PreArm: 3D Accel calibration needed
```

**Nothing printed means the checks passed.**

### Step 3 — GUIDED, confirmed against the heartbeat

`set_mode` does not trust the ACK. See [`fclink.md`](fclink.md).

The failure message names the most common cause on a fresh SITL
(`FRAME_CLASS = 0`) because that is what it was, every time.

### Step 4 — arm, then confirm twice

```python
link.m.motors_armed_wait()
```

The ACK said "accepted". This blocks until the armed bit actually appears in
the heartbeat. Belt and braces, and it costs nothing.

### Step 5 — the takeoff command

```python
MAV_CMD_NAV_TAKEOFF, 0,
0, 0, 0, 0,          # params 1-4: pitch, unused, unused, yaw
0, 0,                # params 5-6: lat, lon (0 = current position)
TARGET_ALTITUDE)     # param 7
```

Unlike a velocity target, this one **does** produce a `COMMAND_ACK`, so it is
checked.

`result=4` (`MAV_RESULT_FAILED`) when the vehicle is already flying —
ArduCopter refuses to take off unless it believes it is on the ground. That
is correct behaviour, not a fault. Land or disarm first.

### Step 6 — watch the altitude

```python
altitude = position.relative_alt / 1000.0
```

`relative_alt` is **millimetres above the takeoff point**. The `alt` field in
the same message is above mean sea level, which is not what you want.

An accepted takeoff command is not a takeoff. This loop is the difference
between "the autopilot said yes" and "the aircraft climbed".

### After it exits

The vehicle keeps hovering. In GUIDED, a vehicle that stops receiving
commands holds position — it does not need us attached.

---

## Knobs

### `TARGET_ALTITUDE` — default `5.0` m

| change | effect |
|---|---|
| **raise** | more time to observe before anything needs to happen |
| **lower** | shorter test. **On the real aircraft indoors, 1.5 m is the floor** — below that the tilt gate's floor-rejection geometry stops holding (see [`avoid.md`](avoid.md)) |

### The `0.95` arrival threshold

```python
if altitude >= TARGET_ALTITUDE * 0.95:
```

95% rather than 100% because the climb asymptotes as it approaches target.
Waiting for an exact match can hang for a long time on a real vehicle.

Tighten to 0.99 only if you have a reason; expect longer waits.

### Fix timeout — `30` s

Enough for SITL. A cold-start GPS outdoors can take 60–90 s; raise it if you
are testing on hardware from cold.

### Climb timeout — `60` s

5 m at ArduCopter's default climb rate takes a few seconds. 60 s is generous
on purpose: a vehicle that is climbing slowly is more interesting to watch
than one that times out.

### Arm timeout — in `fclink.arm()`, `60` s

Not in this file. See [`fclink.md`](fclink.md).

---

## Pass looks like

```
prearm status ...
mode -> GUIDED
arming ...
   FC: Arming motors
ARMED
takeoff -> 5.0 m
  alt  0.01 m
  ...
  alt  4.97 m
TARGET ALTITUDE REACHED
```

Any `FC: PreArm:` line during step 2 is the reason a later step will fail.
Deal with it there, not after the refusal.
