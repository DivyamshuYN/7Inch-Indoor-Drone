# Per-file code documentation

One document per module. Each covers what the file is for, a walkthrough of
how it works, and a **knobs** section: every constant you might change, what
it does, and what breaks if you get it wrong.

These complement the inline comments rather than repeating them. The comments
explain a line; these explain the flow and the consequences of changing it.

| | read it for |
|---|---|
| [`avoid.md`](avoid.md) | **start here.** The decision logic — distance→speed, the tilt gate, and every number that shapes how the aircraft behaves |
| [`fclink.md`](fclink.md) | the link layer. Addressing, the one-read-loop rule, staleness, and the guards |
| [`sitl_01_connect.md`](sitl_01_connect.md) | stage 1 — prove the link, send nothing |
| [`sitl_02_takeoff.md`](sitl_02_takeoff.md) | stage 2 — prearm, mode, arm, climb |
| [`sitl_03_velocity.md`](sitl_03_velocity.md) | stage 3 — velocity control with the response measured |
| [`sitl_04_lidar_brake.md`](sitl_04_lidar_brake.md) | stage 4 — the obstacle loop and its five guards |
| [`tests.md`](tests.md) | the nine tests, the fake autopilot, and how to add one |

## If you only want to change one number

Almost every number that affects flight behaviour lives in **`avoid.py`**:
`STOP_M`, `SLOW_M`, `MAX_V`, `TILT_ENTER`, `TILT_EXIT`. Start at
[`avoid.md`](avoid.md).

The timing and guard thresholds — loop rate, staleness windows, divergence
limits — live in `sitl_04_lidar_brake.py`. See
[`sitl_04_lidar_brake.md`](sitl_04_lidar_brake.md).

## After changing anything

```
bash tests/run_all.sh
```

Then `sitl_04_lidar_brake.py --sim` against SITL, then hardware. In that
order, every time. The suite reads your new values, so a change that breaks
monotonicity, re-latches the tilt gate or leaves under a second of braking
room fails the build rather than the aircraft.
