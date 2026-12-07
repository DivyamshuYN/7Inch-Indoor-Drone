# 7inch-indoor-drone

**Companion computer and obstacle avoidance for a 7-inch indoor quad —
flight scripts that refuse to lie about what happened.**

A Raspberry Pi commanding an ArduPilot vehicle over MAVLink can be wrong in
ways that produce no error. The commands are accepted. The script prints
success. Nothing moved — or the wrong thing moved. These scripts carry guards
that make each of those cases loud, and the test suite proves every guard
fires.

Everything here runs against a bundled fake autopilot. No flight controller,
no simulator, no hardware.

```
git clone https://github.com/DivyamshuYN/7Inch-Indoor-Drone.git
cd 7Inch-Indoor-Drone
pip install -r requirements.txt
bash tests/run_all.sh
```

```
9 passed, 0 failed
```

---

## Why

I was bringing up a Raspberry Pi 5 as a companion computer for an indoor
obstacle-avoidance build on a 7-inch quad. Before anything spun a propeller I
put the whole stack through ArduPilot SITL.

In one session, simulation caught four classes of silent failure. Every one of
them would have printed a successful-looking log on the real aircraft.

### 1. Success reported against a disarmed vehicle

ArduCopter silently discards `SET_POSITION_TARGET_LOCAL_NED` outside GUIDED.
No `COMMAND_ACK`, no error — the messages are simply ignored.

```
state: mode=GUIDED armed=False
forward: vx=+0.50 ...
velocity sequence complete          <-- commanded nothing whatsoever
```

**Guard:** `require_guided_armed()` checks state before sending and exits
non-zero. A refusal is a result; a false pass is not.

### 2. Reading the ground station's heartbeat as the aircraft

ArduPilot forwards broadcast packets between links, so Mission Planner's own
heartbeat arriving on SERIAL0 is re-emitted on SERIAL1 where the companion
script sees it. It is `MAV_TYPE_GCS`, system 255, component 190,
`custom_mode = 0`, no armed bit.

```
state: mode=Mode(0x00000000) armed=False     <-- aircraft was armed at 5 m
```

Reproduced exactly, filtered and unfiltered, against the same link:

```
UNFILTERED -> Mode(0x00000000) armed=False  from sys 255 comp 190
FILTERED   -> GUIDED           armed=True   from sys 1   comp 1
```

**Guard:** the link pins `target_system` / `target_component` to a heartbeat
that actually came from an autopilot, then drops everything from any other
source into a separate bucket. `pymavlink`'s `wait_heartbeat()` latches onto
whatever arrives first — on one SITL instance it gave system 1 to one script
and system 0 to the next, on the same port, minutes apart. System 0 broadcasts
every subsequent command.

### 3. Commands accepted, vehicle stationary

Armed, in GUIDED, every target accepted, nothing moving. No position estimate,
or a GCS "Fly To Here" overriding your targets. MAVLink reports none of it.

**Guard:** measure instead of assert. Each phase reports peak ground speed and
net displacement from `GLOBAL_POSITION_INT`, and the script exits 2 if the
vehicle did not respond.

```
forward:  cmd vx=+0.50   3s
          -> peak 0.50 m/s   moved  1.16 m
back:     cmd vx=-0.50   3s
          -> peak 0.51 m/s   moved  1.17 m

  forward  cmd 0.50  peak 0.50  need >= 0.25  OK
PASS - velocity targets accepted AND the vehicle responded.
```

### 4. A tilt gate that latches

This one was my own bug, and it is the most interesting.

The obstacle loop ignores lidar when the airframe is tilted, because a tilted
scan plane can read the floor as an obstacle. The first version used a single
threshold: **tilt > 10° → command a brake.**

A multirotor tilts *in order to* decelerate. The brake produces the tilt that
holds the gate shut. Once entered it cannot clear:

```
  SLOW     fwd= 1.02  tilt= 5.8deg  -> vx=0.01  gs=0.42
  TILTED   fwd= 1.86  tilt=11.4deg  -> vx=0.00  gs=1.13
  TILTED   fwd= 2.93  tilt=10.5deg  -> vx=0.00  gs=1.78
```

**Guard:** hysteresis — enter at 15°, leave at 8° — and never treat tilt
during a brake as a failure to brake.

```
band  deg  12  9 12  9 12  9 12
  single   T  .  T  .  T  .  T   -> 6 transitions
  hyst     .  .  .  .  .  .  .   -> 0 transitions
```

The 15° entry is sized, not picked. The gate exists so a down-tilted beam
cannot see the floor; floor range is `R = h / sin(tilt)`:

| AGL | 15° | 20° | 30° |
|---|---|---|---|
| 1.5 m | 5.8 m | 4.4 m | 3.0 m |
| 0.5 m | **1.9 m** | 1.5 m | 1.0 m |

At 1.5 m AGL every value is outside the 2 m slow-down threshold, so no false
obstacle. At 0.5 m a 15° tilt puts the floor inside the window. Hence a stated
operating constraint: **fly at 1.5 m or above indoors.**

### …and the divergence that the tilt gate was masking

The same run showed measured ground speed reaching **1.78 m/s while commanding
0.00 m/s**, with tilt climbing monotonically 2.9° → 11.4°. The cause was not
the avoidance logic: EKF compass variance was pegged at the failsafe
threshold, with both IMUs switching compasses every 10 s. The controller was
chasing an estimate it could not trust.

**Guard:** if ground speed exceeds twice the maximum ever commanded for 3 s,
send zeros and exit 3. In GUIDED a vehicle that stops receiving targets holds
position, so aborting is the safe action.

After fixing the estimator, same code, same obstacle profile:

| | before | after |
|---|---|---|
| tilt range | 2.9 → 11.4° | 0.1 → 1.3° |
| gs at cmd 0.50 | 0.11 … 1.78 | 0.41, 0.46, 0.48 |
| gs at cmd 0.00 | 0.26 … 1.76 | 0.02, 0.05 |
| guard warnings | 6 | 0 |

---

## Documentation

| | |
|---|---|
| [`docs/01-mavlink-concepts.md`](docs/01-mavlink-concepts.md) | the protocol facts the code is built on — addressing, the `recv_match` discard trap, type masks, frames |
| [`docs/02-build-log.md`](docs/02-build-log.md) | what was actually done, in order, including the six failures and what each one taught |
| [`docs/03-write-this-yourself.md`](docs/03-write-this-yourself.md) | build it from scratch in eleven steps, each one runnable and each one proving something |
| [`docs/04-sitl-runbook.md`](docs/04-sitl-runbook.md) | **the procedure.** Launch and configure SITL, then Phase A → D with a pass criterion for every step and a troubleshooting index keyed by error text |
| [`docs/05-git-and-github.md`](docs/05-git-and-github.md) | git from nothing — what a commit actually is, publishing this repo, undoing mistakes, keeping the Pi in step with `git pull` instead of `scp` |
| [`docs/code/`](docs/code/) | **one document per module.** Walkthrough, public surface, and a knobs table for every constant: what it does, what raising or lowering it changes, and what breaks |

Every source file is commented at block level with the reasoning, not a
restatement of the code. If you want to write your own version, start with
doc 03 and read the sources alongside it. If you want to *change* something,
start with [`docs/code/`](docs/code/) — each knob is documented with what
happens when you move it.

## Layout

| File | Purpose |
|---|---|
| `fclink.py` | the link layer — pinning, single read loop, message age, state gates, commands |
| `avoid.py` | the decision logic — distance→speed ramp and the tilt gate. Pure functions, no I/O, unit-tested directly |
| `sitl_01_connect.py` | heartbeat and telemetry stream |
| `sitl_02_takeoff.py` | prearm report, mode change, arm, GUIDED takeoff |
| `sitl_03_velocity.py` | body-frame velocity with measured response |
| `sitl_04_lidar_brake.py` | obstacle → brake loop, YDLidar X2 or simulated |
| `tests/` | the suite, plus the fake autopilot it runs against |

## One read loop

`recv_match(type=X)` does not peek. It reads messages off the buffer and
**discards every one that does not match X**. Two calls asking for different
types starve each other — a `STATUSTEXT` drain will quietly eat the `ATTITUDE`
messages the control loop needs.

So there is exactly one `recv` in the codebase, in `Link.pump()`. Everything
else reads a cache keyed by message type. Messages from anything other than
the pinned autopilot go to `Link.foreign` and never reach vehicle state.

## Tests

```
bash tests/run_all.sh
```

| Test | Asserts |
|---|---|
| `test_brake_cycle` | the positive case: CLEAR → SLOW → STOP, gs follows command, no guard fires |
| `test_state_gate` | velocity script refuses and exits 1 when disarmed |
| `test_foreign_heartbeat` | GCS heartbeats never reach vehicle state |
| `test_no_response` | exits 2 when commands are accepted but nothing moves |
| `test_runaway` | exits 3 when the vehicle outruns its commands |
| `test_tilt_hysteresis` | the shipped tilt gate cannot latch or chatter |
| `test_stale_lidar` | a frozen lidar reports STALE and commands zero, never "clear" |
| `test_stale_telemetry` | a dead link is reported, and its frozen values are not used as evidence |
| `test_response_profile` | distance→speed is fail-safe on NaN/None/negative, monotonic and continuous |

Each failure mode is simulated by a stub that makes the vehicle misbehave in
exactly that way, so the guards are tested against the fault they exist for.
`test_brake_cycle` exists so the others cannot all pass on a loop that never
commands anything.

## Running against real SITL

```
# Mission Planner -> SIMULATION -> Multirotor
set FC_CONN=tcp:127.0.0.1:5762
python sitl_01_connect.py
python sitl_02_takeoff.py
python sitl_03_velocity.py
python sitl_04_lidar_brake.py --sim
```

Port 5762 is SITL's second MAVLink port; Mission Planner holds 5760. A third,
5763, is free for a companion computer on another machine.

A fresh SITL can boot with a blank parameter set — `PreArm: Motors: Check frame
class and type` and a 0.00 V battery. Set `FRAME_CLASS=1`, `FRAME_TYPE=1`,
`BATT_MONITOR=4`, write, and restart before concluding anything about the
scripts.

The full procedure, with a pass criterion for every step and a troubleshooting
index, is in [`docs/04-sitl-runbook.md`](docs/04-sitl-runbook.md).

## On hardware

`FC_CONN=/dev/ttyAMA0` at 921600. Props off for the first run.

On a Raspberry Pi 5, `/dev/serial0` is **not** the GPIO UART — it maps to
`ttyAMA10`. The GPIO UART is `/dev/ttyAMA0`. That alias cost me six weeks of
an apparently dead link.

## Scope

Proven: the MAVLink plumbing, the guards, and the behaviour of all four
scripts against ArduCopter 4.8-dev in SITL and against the bundled mock.

Not proven: indoor flight. GUIDED requires a position estimate, which outdoors
comes from GPS and indoors does not. Optical flow or fiducial markers are
required and are not part of this repo.

The fake autopilot is a test fixture, not a flight dynamics model. It
integrates commanded velocity and nothing else. It exists so the guards can be
tested against faults that are hard to provoke on demand in SITL.

## Licence

MIT.
