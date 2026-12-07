# `sitl_04_lidar_brake.py` — the obstacle loop

The only script with a real control loop in it. Lidar in, velocity out, at
10 Hz, with five guards layered on top.

Read [`avoid.md`](avoid.md) first — the decision logic lives there, and this
file is the I/O around it.

---

## What it is for

A 2D lidar scans a plane around the aircraft. Take the nearest return in an
arc about the nose, convert distance to a forward speed, send that as a GUIDED
velocity target. Close obstacle, slow down. Very close, stop.

**With `--sim`** it generates a fake obstacle and needs no lidar.

**Without `--sim`** it drives a real YDLidar X2 on your desk while the
aircraft is still simulated. Walk an object at the lidar, watch the simulated
vehicle brake. Real sensor, real timing, real serial handling, real decision
code, no airframe at risk. **This is the highest-value test in the project
and it costs a USB port.**

---

## Walkthrough

### Lidar — two implementations, one interface

Both define `read_forward()` → metres ahead, or `None` if no scan was
available. Everything after that block is identical either way, which is what
makes `--sim` a genuine test of the control logic rather than a separate code
path.

The real branch's filtering is worth reading:

```python
if not (0.15 < point.range < 8.0): continue
```

Below 0.15 m the sensor is seeing its own housing or the airframe. Above 8 m
is past the X2's usable range. **Noise outside the valid band must never
become a braking decision.**

```python
bearing = (math.degrees(point.angle) + ANGLE_OFFSET) % 360
if bearing <= 45 or bearing >= 315:
```

The forward arc straddles zero, so it is two ranges, not one. A single
`-45 <= b <= 45` test on an unnormalised angle is a common and silent bug.

### The loop, in order

```
1. read attitude                    link.get('ATTITUDE')
2. tilt gate                        tilt_gate.update(tilt)
3. read lidar                       read_forward()
3b. how stale is telemetry?         link.age(...)
4. decide                           priority chain
5. command                          link.send_velocity(vx)
6. measure what happened            GLOBAL_POSITION_INT.vx/vy
7. report on state change
8. guard: commanded stop that doesn't stop
9. guard: divergence
```

**Step 4's priority order is the safety argument:**

```
stale telemetry  >  stale lidar  >  tilted  >  distance
```

Telemetry staleness outranks everything because if we cannot see the
*vehicle*, nothing else we compute means anything — the tilt gate and both
ground-speed guards are reading frozen values at that point and would
cheerfully report that all is well.

Step 1 uses `max(abs(roll), abs(pitch))` rather than true tilt angle.
Conservative and cheap: it over-reports slightly, which is the right
direction to be wrong in.

### Step 6 — measuring, not asserting

```python
ground_speed = math.hypot(position.vx, position.vy) / 100.0
```

`vx`/`vy` here are the **vehicle's measured NED velocity in cm/s** from the
EKF — not our command. That independence is what makes the guards meaningful.
Commanding 0.00 and stopping are different events, and on the Pi there is no
Mission Planner in front of you to tell them apart.

### Step 7 — printing on transition only

At 10 Hz, printing every cycle buries the signal. Printing on state change
gives you a readable trace of a long run.

### Step 8 — a commanded stop that does not stop

Two states are excluded via `GS_NOT_EVIDENCE`:

- **TILTED** — tilt is *how* a multirotor brakes, so flagging it as a failure
  to brake is circular.
- **STALE TELEM** — the ground speed is a frozen sample. It is neither
  evidence that the vehicle stopped nor that it ran away.

### Step 9 — divergence abort

Ground speed above `RUNAWAY_V`, sustained for `RUNAWAY_S`, sends zeros and
exits 3.

Seen for real: EKF compass variance pegged at the failsafe threshold,
commanded 0.00 m/s, **measured 1.78 m/s**, tilt climbing 2.9° → 11.4°. That
is not an obstacle problem and continuing to command into it feeds a diverging
loop.

Aborting is the **safe** action, not a risky one: in GUIDED a vehicle that
stops receiving targets holds position.

It must be **sustained**, not instantaneous — one bad EKF sample should not
abort a flight.

### Exit paths

`KeyboardInterrupt` sends five zero-velocity commands, not one. A single
packet can be lost, and a stale non-zero target left behind means the vehicle
keeps drifting for the length of the GUIDED timeout.

`finally: stop_lidar()` runs after the divergence abort too.

---

## Knobs

### `RATE_HZ` — default `10`

Control loop rate.

| change | effect |
|---|---|
| **raise** (20) | more responsive. Diminishing returns above the lidar's 7 Hz scan rate — you re-decide on the same scan |
| **lower** | **do not go below 4.** ArduCopter expires a velocity target after a short window and reverts to holding position. Below ~2 Hz the vehicle stutters |

The X2 scans at 7 Hz, so 10 Hz already outruns the sensor.

### `STALE_S` — default `0.5` s

No fresh scan for this long → stop.

At 7 Hz a scan arrives every 143 ms, so 0.5 s is ~3.5 missed scans.

| change | effect |
|---|---|
| **raise** | tolerates more dropouts, reacts slower to a dead sensor. Above ~1 s you are flying blind for a metre at `MAX_V` |
| **lower** | faster fail-safe, more nuisance stops if the USB link is marginal |

If you change the lidar's `LidarPropScanFrequency`, recompute: keep this at
roughly 3–4 scan periods.

### `TELEM_STALE_S` — default `1.5` s

No fresh `ATTITUDE` or `GLOBAL_POSITION_INT` for this long → stop and say so.

More generous than `STALE_S` because telemetry arrives at whatever rate the
autopilot and link manage, and a Wi-Fi hop adds jitter a UART does not.

| change | effect |
|---|---|
| **raise** | tolerates a lumpier link. You spend longer acting on frozen data before noticing |
| **lower** | notices a dead link sooner. **On Wi-Fi, below ~1 s will trigger on ordinary jitter** |

**Tie this to your stream rate.** At the default 10 Hz, 1.5 s is 15 missed
messages. If you drop the stream to 4 Hz for a telemetry radio, 1.5 s is only
6 — still fine, but 0.8 s would not be.

### `GS_STOPPED` — default `0.2` m/s

Above this, the vehicle counts as still moving.

| change | effect |
|---|---|
| **raise** | fewer "NOT STOPPING" warnings; may miss a genuine slow drift |
| **lower** | more sensitive; **below ~0.1 m/s you will see false warnings from EKF velocity noise on a stationary vehicle** |

### `BRAKE_GRACE` — default `2.0` s

How long to allow for deceleration before complaining.

| change | effect |
|---|---|
| **raise** | fewer false warnings; slower to notice a genuine failure to brake |
| **lower** | **below the vehicle's actual stopping time this warns on every normal brake**, and a warning that always fires is a warning nobody reads |

Stopping time at `MAX_V` is roughly `MAX_V / deceleration`. Keep this
comfortably above it.

### `RUNAWAY_V` — default `2.0 * MAX_V` = `1.0` m/s

Divergence threshold. **Defined relative to `MAX_V`, so changing `MAX_V`
moves it automatically.** That is deliberate.

| change | effect |
|---|---|
| **raise** (3×) | fewer aborts, tolerates worse tracking. You are deciding to keep commanding a vehicle that is not following you |
| **lower** (1.5×) | aborts sooner. Too close to 1× and normal overshoot triggers it |

### `RUNAWAY_S` — default `3.0` s

How long the excursion must persist.

| change | effect |
|---|---|
| **raise** | fewer spurious aborts, longer spent in a diverging state |
| **lower** | faster abort; a single bad GPS or EKF sample can end a flight |

Below ~1 s you are reacting to noise.

### `ANGLE_OFFSET` — default `0.0`, real lidar only

Rotation of the lidar's zero relative to the nose, in degrees.

[Certain] **Verify this empirically.** Object directly ahead at ~1 m;
confirm the minimum range appears near 0°. Reading it off the mounting drawing
is how you end up braking for walls behind you — and it looks like working
code the whole time.

### The forward arc — `±45°`, hard-coded in `read_forward()`

| change | effect |
|---|---|
| **widen** (±60) | sees obstacles further off-axis. More likely to brake for a wall you are flying *along* rather than *at* |
| **narrow** (±30) | more selective. May miss an obstacle you are about to clip with a prop |

Your prop disc extends to 147 mm radius. An arc that ignores something the
props will hit is too narrow.

### Range band — `0.15` to `8.0` m

Lower bound rejects the airframe; raise it if the lidar sees your own
landing gear. Upper bound is the X2's usable range; a different sensor needs
a different value.

### Fault injection — `SIM_STALE_AFTER`, `SIM_FIXED_M`

Environment variables, **simulated lidar only**. The software equivalent of
unplugging the USB cable, used by `test_stale_lidar`.

```
SIM_FIXED_M=3.0 SIM_STALE_AFTER=5 python3 sitl_04_lidar_brake.py --sim
```

They cannot affect the real-lidar branch.

---

## Exit codes

| code | meaning |
|---|---|
| 0 | clean exit (Ctrl+C) |
| 1 | state gate refused — not armed, or not in GUIDED |
| 3 | divergence abort — the vehicle outran its commands |

Useful in a shell: `python3 sitl_04_lidar_brake.py --sim; echo "exit $?"`

---

## Reading the output

```
  CLEAR    fwd= 2.74  tilt= 0.1deg  -> vx=0.50  gs=0.01
  SLOW     fwd= 2.00  tilt= 0.7deg  -> vx=0.50  gs=0.46
  STOP     fwd= 0.99  tilt= 0.8deg  -> vx=0.00  gs=0.05
```

| column | meaning | healthy |
|---|---|---|
| `fwd` | metres to nearest obstacle ahead | changes as you move the object |
| `tilt` | worst-case roll/pitch | under ~5° in level flight |
| `vx` | what we commanded | follows the ramp |
| `gs` | what the vehicle **actually did** | tracks `vx` within ~1 sample |

`gs` lagging `vx` by one sample is normal — the line prints at the transition,
before the new command has taken effect.

**`gs` that does not follow `vx` at all is the signal worth stopping for.**
That is an estimator or controller problem, and no amount of tuning the
numbers above will fix it.
