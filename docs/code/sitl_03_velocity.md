# `sitl_03_velocity.py` — stage 3, velocity control with measured response

Proves the primitive the whole obstacle loop is built on, before anything
depends on it.

---

## Two checks, and they are not the same thing

### 1. State gate — is the vehicle armed and in GUIDED?

ArduCopter discards `SET_POSITION_TARGET_LOCAL_NED` outside GUIDED with **no
ACK and no error**. A script without this check sends its entire sequence to
a disarmed vehicle, hears nothing back, and prints success:

```
state: mode=GUIDED armed=False
forward: vx=+0.50 ...
velocity sequence complete          <-- commanded nothing whatsoever
```

### 2. Response check — did it actually move?

The vehicle can be armed, in GUIDED, and accepting every target while going
nowhere: no position estimate, or a GCS "Fly To Here" overriding you. MAVLink
reports none of it.

**Packets being accepted is not evidence of control.** So the script measures
peak ground speed and net displacement per phase, and exits non-zero if a
non-zero command produced no motion.

---

## Walkthrough

### `current_position()` and `distance_between()`

`GLOBAL_POSITION_INT` reports lat/lon as integers scaled by 1e7. Both helpers
convert to real units immediately so the rest of the code deals in degrees
and metres.

```python
d_lat_m = (b[0] - a[0]) * 111320.0
d_lon_m = (b[1] - a[1]) * 111320.0 * math.cos(math.radians(a[0]))
```

Flat-earth approximation. 111320 m is one degree of latitude; a degree of
longitude shrinks by `cos(latitude)` as you move from the equator, hence the
correction. **Valid here because the distances are a few metres.** Do not
reuse it for kilometres.

### `hold(vx, vy, vz, seconds, label)`

The measurement loop. Two things happen each iteration:

```python
link.send_velocity(vx, vy, vz)
```

**Resent every iteration.** ArduCopter expires a velocity target after a
short window and reverts to holding position, so it must be refreshed at
≥ 2 Hz. 10 Hz gives comfortable margin.

```python
speed = math.hypot(position.vx, position.vy) / 100.0
peak_speed = max(peak_speed, speed)
```

`position.vx`/`vy` are the vehicle's **measured** NED velocity in cm/s — from
the EKF, not from us. That independence is the whole point: the check is
meaningless if it reads back our own command.

### The sequence

Forward 3 s, stop 2 s, back 3 s, stop 2 s.

**Out-and-back rather than a single leg** so the vehicle finishes roughly
where it started. On a real aircraft in a confined space that matters.

### The verdict

Only the non-zero commands are assertable:

```python
if abs(commanded) > 0:
    ok = peak >= abs(commanded) * MIN_FRACTION
```

A `stop` phase legitimately shows a non-zero peak, because the vehicle is
still decelerating when the phase begins. Asserting it reached zero would
fail on a perfectly healthy vehicle.

---

## Knobs

### `COMMANDED_V` — default `0.5` m/s

| change | effect |
|---|---|
| **raise** | the vehicle travels further per leg. At 1.0 m/s a 3 s leg is ~2.5 m each way — check your space |
| **lower** | safer in a confined area. **Below ~0.2 m/s the EKF velocity noise floor is a significant fraction of the signal** and the response check gets unreliable |

Keep this aligned with `MAX_V` in `avoid.py`. Testing velocity control at a
speed you never fly at tells you less than it looks like.

### `MIN_FRACTION` — default `0.5`

Peak speed must reach this fraction of the command to count as a response.

**Deliberately loose.** A real vehicle accelerates and decelerates within
each 3 s phase, so it will not sit at commanded speed for the whole window.
This tests *did it respond*, not tracking accuracy.

| change | effect |
|---|---|
| **raise** (0.8) | a tracking-accuracy test. **Will fail on a healthy vehicle with short phases** — it never reaches 80% of command before decelerating |
| **lower** (0.3) | tolerates poor tracking; may pass a vehicle that barely twitched |

If you want tracking accuracy, lengthen the phases rather than raising this.

### Phase durations — `3` s moving, `2` s stopped

Hard-coded in the `results` list.

| change | effect |
|---|---|
| **longer legs** | more distance, closer to steady state, higher peak as a fraction of command |
| **shorter legs** | less space needed; acceleration ramp dominates and `MIN_FRACTION` must drop to match |

Expected displacement is roughly `COMMANDED_V × seconds` minus the
acceleration ramp. At defaults that is ~1.1–1.3 m, not the ideal 1.5 m. **An
exact 1.50 m would be suspicious** — it would mean instantaneous
acceleration, which means you are reading your own command back.

### Loop interval — `0.1` s

10 Hz. Must stay above the 2 Hz minimum. See `RATE_HZ` in
[`sitl_04_lidar_brake.md`](sitl_04_lidar_brake.md).

---

## Exit codes

| code | meaning |
|---|---|
| 0 | commands accepted and the vehicle responded |
| 1 | state gate refused — not armed, or not in GUIDED |
| 2 | commands accepted but the vehicle did not move |

```
python3 sitl_03_velocity.py && echo OK
```

---

## Pass looks like

```
state: mode=GUIDED armed=True  (from sys 1 comp 1)
forward:  cmd vx=+0.50 vy=+0.00 vz=+0.00  3s
          -> peak 0.47 m/s   moved  1.18 m
...
  forward  cmd 0.50  peak 0.47  need >= 0.25  OK
PASS - velocity targets accepted AND the vehicle responded.
```

Peak within ~10% of commanded, displacement 1.1–1.3 m per 3 s leg. Watch the
Mission Planner map at the same time: the icon should move out and come back.
