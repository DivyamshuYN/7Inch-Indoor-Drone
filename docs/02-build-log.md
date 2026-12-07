# Build log

What was actually done, in order, including what went wrong. Written up
because the failures are more instructive than the successes.

Platform: a 7-inch quad on ArduCopter 4.7 with an STM32F405 flight
controller, a Raspberry Pi 5 as companion computer, and a YDLidar X2 for
obstacle detection.

---

## Stage 0 — airframe first

Nothing on the companion-computer side is worth doing on an aircraft that is
not flying cleanly. A diverging estimator or an oscillating rate loop will
make every avoidance test ambiguous, and you will spend days blaming your
code.

Work done before any of this repo existed:

- **Harmonic notch filter.** Measured the real motor noise peak with the
  batch sampler FFT before configuring anything. An earlier attempt set a
  dynamic RPM-tracking notch without that measurement; the tracked frequency
  swept down to 0 Hz for a third of the samples and put a notch inside the
  control bandwidth. Reverted to a fixed notch at the measured peak.
  **Lesson: measure before you configure. A filter in the wrong place is
  worse than no filter.**
- **Rate loop.** A 21 Hz roll oscillation was diagnosed from the log FFT and
  the PID sign-flip rate, and traced to rate-loop over-gain rather than
  centre of gravity. CG bias existed but was in pitch, not roll.
  **Lesson: two problems at once look like one confusing problem. Separate
  them by axis before theorising.**
- **Altitude controller.** Position controller accel gains were not scaled
  to the measured hover throttle. Altitude hold error went from 1.376 m to
  0.047 m after correction.
- **Compass.** 89% field variation from motor interference. Disabled rather
  than trusted, pending physical relocation.

## Stage 1 — the Pi could not talk to the flight controller

Six weeks of an apparently dead UART.

Everything looked right: wiring confirmed, baud matched, `SERIAL_PROTOCOL`
set to MAVLink2, pymavlink installed. `wait_heartbeat()` just hung.

The cause was one alias. **On a Raspberry Pi 5, `/dev/serial0` is not the
GPIO UART** — it maps to `ttyAMA10`. The GPIO UART is `/dev/ttyAMA0`.

Found with a thirty-second loopback test: jumper GPIO14 to GPIO15, write
bytes, read them back.

```
/dev/serial0  -> b''
/dev/ttyAMA0  -> b'loopback test'
```

**Lesson: test the layer below before debugging the layer above.** Six weeks
of MAVLink debugging on a serial port that was never connected to anything.

## Stage 2 — obstacle sensing without autopilot support

The original plan was to feed the lidar into ArduPilot's proximity library
and let the autopilot handle avoidance. That requires the `PRX_*` parameter
group.

Those parameters **do not exist on an F405 board**. 1 MB of flash is not
enough for the full feature set, and proximity is one of the things compiled
out. No error message says this; the parameters simply are not there.

So avoidance moved to the Pi: read the lidar, decide, send velocity targets
over MAVLink. More code to write, but it runs on the hardware that exists
and it is testable on a desk.

**Lesson: check that a feature is compiled into your specific board before
designing around it.** Parameter absence is the symptom.

## Stage 3 — SITL, and where this repo starts

Before flying any of it, the whole stack was put through ArduPilot SITL — a
complete ArduCopter autopilot running as software, with no hardware at all.

Four stages, each proving one thing:

| | proves |
|---|---|
| `sitl_01_connect` | the link, and that we are talking to the autopilot |
| `sitl_02_takeoff` | mode change, arming, a commanded climb |
| `sitl_03_velocity` | velocity control, with displacement measured |
| `sitl_04_lidar_brake` | the full obstacle loop, real lidar optional |

### Problem 1 — a blank SITL parameter set

First run refused to arm:

```
PreArm: Motors: Check frame class and type
Bat1 0.00v 0.0A 0%
```

`FRAME_CLASS` was 0, so the motor library never initialised. The battery
reading of 0.00 V said the whole parameter set was default, not just that one
value. Fixed with `FRAME_CLASS=1`, `FRAME_TYPE=1`, `BATT_MONITOR=4`, write,
reboot.

**Lesson: when one parameter is wrong, check whether the whole set is.** The
battery reading was the tell.

### Problem 2 — the script reported success while disarmed

```
state: mode=GUIDED armed=False
forward: vx=+0.50 ...
velocity sequence complete
```

ArduCopter discards `SET_POSITION_TARGET_LOCAL_NED` outside GUIDED, with no
acknowledgement and no error. The script had commanded nothing and said it
had succeeded.

Fixed by gating on state before sending, and exiting non-zero on refusal.

**Lesson: a protocol that cannot report failure will report success.**

### Problem 3 — reading the ground station as the aircraft

With the state gate in, stage 3 then refused to run against an aircraft that
was demonstrably armed and hovering:

```
state: mode=Mode(0x00000000) armed=False
```

ArduPilot forwards broadcast traffic between links, so Mission Planner's own
heartbeat on SERIAL0 was reappearing on SERIAL1 where the script saw it.
`MAV_TYPE_GCS`, `custom_mode = 0`, no armed bit.

Reproduced deliberately, filtered and unfiltered, on the same link:

```
UNFILTERED -> Mode(0x00000000) armed=False  from sys 255 comp 190
FILTERED   -> GUIDED           armed=True   from sys 1   comp 1
```

System 255, component 190 is Mission Planner's own MAVLink identity.

Fixed by pinning the link to a heartbeat that genuinely came from an
autopilot and routing everything else to a separate bucket.

**Lesson: do not assume you are the only thing on the wire.** The filter
belongs in one place, not at each call site.

### Problem 4 — accepted is not obeyed

Stage 3 then passed. But "passed" still only meant *the packets were
accepted*. The HUD showed 0.2 m/s where 0.5 had been commanded.

Added measurement: peak ground speed and net displacement per phase, from
`GLOBAL_POSITION_INT`, with a non-zero exit if a non-zero command produced no
motion.

```
forward:  cmd vx=+0.50   3s
          -> peak 0.50 m/s   moved  1.16 m
```

1.16 m rather than the ideal 1.50 m, because of acceleration and deceleration
ramp within the 3 s window. Expected, and the reason the threshold is 50% of
commanded rather than something tight.

**Lesson: the test must measure the effect, not the request.**

### Problem 5 — a tilt gate that latches

The obstacle loop ignores the lidar when the airframe is tilted, because a
tilted scan plane can read the floor as an obstacle. First version: one
threshold, `tilt > 10°` → brake.

That latches. **A multirotor tilts in order to decelerate.** The brake
produces the tilt that holds the gate shut, and the state can never clear:

```
  SLOW     tilt= 5.8deg  -> vx=0.01  gs=0.42
  TILTED   tilt=11.4deg  -> vx=0.00  gs=1.13
  TILTED   tilt=10.5deg  -> vx=0.00  gs=1.78
```

Fixed with hysteresis — enter at 15°, leave at 8° — and by never treating
tilt during a brake as a failure to brake.

The entry threshold is sized rather than picked. Floor range for a beam
tilted down by θ is `R = h / sin(θ)`:

| AGL | 15° | 20° | 30° |
|---|---|---|---|
| 1.5 m | 5.8 m | 4.4 m | 3.0 m |
| 0.5 m | **1.9 m** | 1.5 m | 1.0 m |

At 1.5 m AGL every value is outside the 2 m slow-down threshold. At 0.5 m a
15° tilt puts the floor inside it. Hence a stated operating constraint:
**fly at 1.5 m or above indoors.**

**Lesson: a control gate whose trigger is also its own consequence is a
latch.** Ask of any threshold: does the response to crossing it make the
crossing more likely?

### Problem 6 — the divergence the tilt gate was masking

The same run showed ground speed reaching **1.78 m/s while commanding
0.00 m/s**, with tilt climbing monotonically 2.9° → 11.4°.

That is not an avoidance problem. EKF compass variance was pegged at the
failsafe threshold, with both IMUs switching compasses every 10 s — the
controller was chasing an estimate it could not trust.

Added a divergence guard: ground speed above twice the maximum ever
commanded, sustained for 3 s, sends zeros and exits. In GUIDED a vehicle that
stops receiving targets holds position, so aborting is the safe action.

After fixing the estimator, same code, same obstacle profile:

| | before | after |
|---|---|---|
| tilt range | 2.9 → 11.4° | 0.1 → 1.3° |
| gs at cmd 0.50 | 0.11 … 1.78 | 0.41, 0.46, 0.48 |
| gs at cmd 0.00 | 0.26 … 1.76 | 0.02, 0.05 |
| guard warnings | 6 | 0 |

**Lesson: when a control loop misbehaves, check the estimator before the
logic.** The tilt signature — monotonic growth, not oscillation — pointed at
the estimator rather than at the gains.

## Stage 4 — hardware in the loop

Real YDLidar X2 on the desk, real decision code, simulated aircraft. Walk an
object at the lidar and watch the simulated vehicle brake.

```
python3 sitl_04_lidar_brake.py        # no --sim
```

This is the highest-value test in the project. It exercises the real sensor,
the real timing, the real serial handling and the real decision code, with no
airframe at risk and no flying space required.

## Still open

- Rate-loop gain step never flown on the real aircraft.
- RC failsafe bench test never performed.
- Compass needs physical relocation, recalibration and a motor-interference
  check before it can be re-enabled.
- Indoor position estimate — GUIDED needs one, and GPS is not it. Optical
  flow or fiducial markers required. Not solved, and not in this repo.

## The pattern

Six failure modes. Every one would have printed a successful-looking log on
the real aircraft, and five of the six are invisible at the MAVLink layer:
the protocol reports nothing wrong because nothing is wrong at the protocol
layer. Only measurement catches them.

The guards cost about eighty lines in total.
