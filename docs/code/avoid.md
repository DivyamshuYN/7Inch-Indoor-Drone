# `avoid.py` — the decision logic

**Read this one first.** It is the smallest file and it is where every
avoidance decision is actually made. Everything else is plumbing around it.

---

## What it does

Two things, and nothing else:

1. `decide(distance)` → how fast to fly, given how far away the obstacle is.
2. `TiltGate` → should the lidar be trusted right now, given how tilted the
   airframe is.

No MAVLink, no lidar, no file I/O, no global state. Every function is a
function of its arguments.

## Why it is separate

So the tests can import the real thing.

The first version of `test_tilt_hysteresis.py` carried its own copy of the
gate logic. It passed. It would have kept passing if the gate in the flight
script had been broken, because it was never testing that gate. A test that
reimplements the code it tests is theatre.

Pulling the logic into a file with no dependencies means the tests import
exactly what flies.

---

## Walkthrough

### `decide(forward_m)` → `(speed, state_name)`

Four branches, checked in order. **The order is the safety argument.**

```
forward_m is None or NaN   ->  0.00, "NO DATA"
forward_m <  STOP_M        ->  0.00, "STOP"
forward_m <  SLOW_M        ->  ramp, "SLOW"
otherwise                  ->  MAX_V, "CLEAR"
```

The NaN check is first and it is not paranoia. In Python, `NaN < 1.0` is
`False` and `NaN < 2.0` is `False`. A comparison chain without that first
branch falls through every test and reaches the final `return MAX_V` — **full
speed, in answer to "I have no idea how far away the wall is."**

`x != x` is the NaN test. It is true only for NaN, because NaN is the one
value that is not equal to itself. `math.isnan()` does the same thing and
raises on `None`, which is why the `None` check shares the branch.

The `SLOW` ramp is linear:

```
speed = MAX_V * (forward_m - STOP_M) / (SLOW_M - STOP_M)
```

At `forward_m = STOP_M` that is zero. At `SLOW_M` it is `MAX_V`. Continuous at
both ends, so there is no step in commanded speed as the vehicle crosses
either threshold — a step would show up as a jolt.

### `TiltGate` — a Schmitt trigger on airframe tilt

```python
if tilt_rad > self.enter:   self.tilted = True
elif tilt_rad < self.exit:  self.tilted = False
# between the two: UNCHANGED
```

Three lines, and the middle case is the whole point.

**Why hysteresis is mandatory here, not a refinement.** The gate exists so a
tilted scan plane cannot read the floor as an obstacle. So when tilted, brake.
But **a multirotor tilts in order to brake.** With a single threshold, the
brake produces the tilt that holds the gate shut, and the state can never
clear. Observed on real SITL:

```
TILTED  tilt=11.4deg -> vx=0.00  gs=1.13
TILTED  tilt=10.5deg -> vx=0.00  gs=1.78   <- accelerating, still latched
```

The constructor raises `ValueError` if `enter <= exit`. That is not defensive
padding — a gate built that way is not hysteretic and would silently
reintroduce the latch.

---

## Knobs

Everything you might reasonably want to change, what it does, and what breaks.

### `STOP_M` — default `1.0` m

The distance inside which the vehicle commands zero.

| change | effect |
|---|---|
| **raise** (e.g. 1.5) | stops further from obstacles. Safer, but narrows the SLOW band, so deceleration gets more abrupt |
| **lower** (e.g. 0.5) | gets closer before stopping. In a warehouse aisle this is the difference between stopping short of a rack and touching it |

Floor: your **actual stopping distance**, not your preferred one. At `MAX_V`
with ArduCopter's default deceleration the vehicle needs room to arrest. If
`STOP_M` is less than that, it stops *past* the obstacle.

### `SLOW_M` — default `2.0` m

Where the vehicle begins slowing.

| change | effect |
|---|---|
| **raise** | gentler, earlier deceleration. Costs you usable space — in a 3 m aisle a 2.5 m `SLOW_M` means never reaching full speed |
| **lower** | more aggressive braking in a shorter distance |

**`SLOW_M` must exceed `STOP_M`.** Equal values divide by zero in the ramp.
`test_response_profile` fails the build if the gap gives under 1 second of
braking room at `MAX_V`.

### `MAX_V` — default `0.5` m/s

Speed with a clear path. **The single most consequential number in the repo.**

| change | effect |
|---|---|
| **raise** | everything downstream gets harder. Kinetic energy goes as v², so 1.0 m/s is 4× the impact of 0.5. Stopping distance grows, and the fixed `STOP_M`/`SLOW_M` band represents less time |
| **lower** | safer and slower. 0.2 m/s is the right first-flight value on real hardware |

Changing `MAX_V` also moves `RUNAWAY_V` in `sitl_04`, which is defined as
`2.0 * MAX_V`.

Time available between first seeing an obstacle and needing to be stopped:

```
(SLOW_M - STOP_M) / MAX_V
```

Defaults give 2.0 s. At `MAX_V = 1.0` it is 1.0 s. At 2.0 m/s it is 0.5 s,
which is five loop iterations — not enough.

### `TILT_ENTER` — default `15°`

Above this, stop trusting the lidar.

**Sized, not picked.** Floor range for a beam tilted down by θ at height h is
`R = h / sin(θ)`:

| AGL | 15° | 20° | 30° |
|---|---|---|---|
| 1.5 m | 5.8 m | 4.4 m | 3.0 m |
| 0.5 m | **1.9 m** | 1.5 m | 1.0 m |

At 1.5 m AGL every value is beyond `SLOW_M`, so the floor never registers as
an obstacle. At 0.5 m it does. Hence the operating constraint: **fly at 1.5 m
or above indoors.**

| change | effect |
|---|---|
| **raise** (e.g. 20°) | fewer nuisance TILTED states during normal braking. Permits more tilt before distrusting the scan — recompute the floor table for your altitude |
| **lower** (e.g. 10°) | distrusts the lidar sooner. Sounds conservative; is not. You spend more time in TILTED, which means more time commanding zero and more time ignoring a sensor that was probably fine |

If you lower your flight altitude, **raise** this or the floor enters the
window.

### `TILT_EXIT` — default `8°`

Below this, trust the lidar again.

| change | effect |
|---|---|
| **raise** (closer to `TILT_ENTER`) | narrower hysteresis band, more chatter. At equal values the latch comes back |
| **lower** | wider band, more stable, but the vehicle stays in TILTED longer after a brake |

A band of roughly half the entry value is a reasonable rule. 15/8 gives
comfortable margin.

---

## Changing a knob: the procedure

1. Edit `avoid.py`.
2. `bash tests/run_all.sh` — `test_response_profile` checks monotonicity,
   continuity, NaN safety and braking room; `test_tilt_hysteresis` checks the
   gate still cannot latch. Both read your new values.
3. Run `sitl_04_lidar_brake.py --sim` against SITL and watch the transitions.
4. Only then on hardware.

[Certain] Steps 2 and 3 cost about three minutes. Skipping them is how a
divide-by-zero or a re-latched gate reaches an aircraft.
