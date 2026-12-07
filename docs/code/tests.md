# `tests/` — the suite

Nine tests, no hardware, no simulator, no network. About 90 seconds.

```
bash tests/run_all.sh
```

```
9 passed, 0 failed
```

---

## The principle

Each failure mode is simulated by a **stub that makes the vehicle misbehave
in exactly that way**, and the test asserts the guard fires. The guards are
tested against the fault they exist for, not against a happy path.

`test_brake_cycle` exists so the other eight cannot all pass on a loop that
never commands anything. Without a positive case, "the guard fired" and
"nothing happened" look identical.

---

## The infrastructure

### `mock_autopilot.py` — a fake ArduCopter in ~60 lines

Speaks enough MAVLink to exercise the scripts: HEARTBEAT, GPS_RAW_INT,
GLOBAL_POSITION_INT, ATTITUDE at 4 Hz, and handles ARM, TAKEOFF, DO_SET_MODE
and SET_POSITION_TARGET_LOCAL_NED.

It **integrates commanded velocity into position**, which is what makes the
response checks meaningful — a mock that always reported zero movement would
make `test_no_response` pass vacuously.

It refuses to arm unless in GUIDED (`mode != 4`), mirroring ArduCopter.

[Certain] **It is a test fixture, not a flight dynamics model.** It has no
mass, no drag, no controller. It exists so the guards can be tested against
faults that are hard to provoke on demand in SITL.

Takes a port argument so tests can run on their own ports without colliding.

### `gcs_noise.py` — the forwarded GCS heartbeat

Impersonates what ArduPilot re-emits onto your link: `MAV_TYPE_GCS`, system
255, component 190, `MAV_AUTOPILOT_INVALID`. Reproduces
`mode=Mode(0x00000000) armed=False` exactly.

### `_harness.py` — start, arrange, run, report

| function | does |
|---|---|
| `start_mock(port)` | spawn the fake autopilot |
| `start_gcs_noise(port)` | spawn the GCS impersonator |
| `make_flying(port)` | put the mock in GUIDED and arm it |
| `run(script, port, args, stub, env_extra, timeout)` | run a top-level script and return `(exit_code, output)` |
| `report(name, passed, detail)` | print `[PASS]`/`[FAIL]` and return an exit code |

`run()`'s `stub` is Python source injected **before** the script — that is how
a misbehaving vehicle is simulated without touching the flight code. A
timeout returns `None` as the exit code, meaning "still running", which is
itself a failure for tests that expect an abort.

`env_extra` sets environment variables, used for the simulated-lidar fault
injection.

---

## The nine

| test | port | simulates | asserts |
|---|---|---|---|
| `test_brake_cycle` | 14575 | nothing — healthy vehicle | CLEAR → SLOW → STOP, `gs` follows command, **no guard fires** |
| `test_state_gate` | 14572 | a disarmed vehicle | `sitl_03` refuses, exits 1, says why |
| `test_foreign_heartbeat` | 14571 | a GCS on the same link | ids pin to 1/1, foreign traffic parked separately |
| `test_no_response` | 14573 | `send_velocity` is a no-op | `sitl_03` exits 2, names the phase |
| `test_runaway` | 14574 | vehicle flies 1.5 m/s regardless | `sitl_04` exits 3, points at the estimator |
| `test_stale_lidar` | 14577 | scans stop after 5 s | `STALE LIDAR`, `vx=0.00`, never "clear" |
| `test_stale_telemetry` | 14576 | `pump()` dies 6 s in | `STALE TELEM`, and the frozen `gs` is **not** used as evidence |
| `test_response_profile` | — | nothing — pure unit test | NaN/None/negative fail safe, ramp monotonic and continuous |
| `test_tilt_hysteresis` | — | nothing — pure unit test | the **shipped** gate cannot latch or chatter |

The last two import `avoid.py` directly and need no autopilot at all. They
run in milliseconds.

### Why the ports differ

Each test spawns its own mock on its own UDP port so they cannot collide, and
so a leaked process from one test cannot poison the next.

---

## Two tests worth reading in full

### `test_response_profile`

Exercises `decide()` exhaustively. The case that matters is the one that
looks like an edge case:

```python
speed, state = decide(float('nan'))
assert speed == 0.0
```

`NaN < 1.0` and `NaN < 2.0` are both `False`. A naive comparison chain falls
through every branch and returns `MAX_V` — **full speed, in answer to "I
have no idea how far away the wall is."** The guard existed; nothing tested
it.

It also prints a number worth knowing before you ever raise `MAX_V`:

```
at 0.5 m/s there are 2.0 s between SLOW_M and STOP_M
```

and **fails the suite if that drops below 1 second.**

### `test_tilt_hysteresis`

An earlier version of this test carried its own copy of the gate logic. It
passed. It would have kept passing if the shipped gate were broken.

It now imports `avoid.TiltGate`. It also asserts the constructor **rejects**
`enter <= exit`, because a gate built that way is not hysteretic and would
silently reintroduce the latch.

---

## Adding a test

1. Copy the closest existing one.
2. Pick an **unused port** — grep the others.
3. Write a stub that makes the vehicle misbehave in exactly the way your
   guard exists for.
4. Assert the exit code **and** the message. An abort with no explanation is
   half a guard.
5. `run_all.sh` picks up `tests/test_*.py` automatically. No registration.

The test for a guard must be able to **fail**. Before trusting a new one,
break the guard deliberately and confirm the test catches it. A test that has
never failed has not been tested.

---

## When a test fails

The suite prints the detail under each result. For the subprocess-based
tests that includes the script's own output, which usually names the cause.

A test that fails **only on the Pi** and passes on the laptop is almost
always timing: the Pi is slower, and a timeout tuned on a laptop can expire
mid-run. Raise the `timeout` in that test's `run()` call before suspecting
the guard.
