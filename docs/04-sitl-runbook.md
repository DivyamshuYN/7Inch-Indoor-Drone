# SITL runbook

The procedure, start to finish. Follow it in order; each phase gates the next.

Every step states a **pass criterion**. If a step does not pass, fix it before
continuing — a failure carried forward turns into an hour of debugging the
wrong layer.

**Contents**

- [What SITL is](#what-sitl-is)
- [Phase 0 — launch and configure](#phase-0--launch-and-configure) *(one-off)*
- [Phase 0.5 — pre-session health check](#phase-05--pre-session-health-check) *(every time)*
- [Phase A — laptop only](#phase-a--laptop-only)
- [Phase B — companion computer over the network](#phase-b--companion-computer-over-the-network)
- [Phase C — hardware in the loop](#phase-c--hardware-in-the-loop)
- [Phase D — the real aircraft](#phase-d--the-real-aircraft)
- [Troubleshooting index](#troubleshooting-index)
- [Reference](#reference)

---

## What SITL is

Software In The Loop: a complete ArduCopter autopilot compiled to run as an
ordinary program on your computer. Same flight code, same parameters, same
MAVLink interface as the real flight controller. The sensors and the airframe
are simulated.

**No flight controller, no drone, no radio is needed for Phases A and B.**

What it reproduces faithfully: MAVLink behaviour, flight modes, arming logic,
prearm checks, EKF behaviour, mode transitions, GUIDED semantics.

What it does not reproduce: your airframe's actual dynamics, your motors, your
vibration, your compass interference, your radio link. SITL passing does not
mean the aircraft will fly well. It means your *software* is correct.

---

## Phase 0 — launch and configure

One-off. The parameters persist in `eeprom.bin` next to the binary.

### 0.1 Launch SITL

Mission Planner → **SIMULATION** tab → **Multirotor**. Allow the download if
prompted.

A console window opens. It should print:

```
bind port 5760 for SERIAL0
bind port 5762 for SERIAL1
bind port 5763 for SERIAL2
```

Mission Planner auto-connects on 5760.

**Pass:** HUD is live, artificial horizon moving slightly, GPS acquiring.

### 0.2 Fix the parameter set

A fresh SITL often boots with defaults missing. The tell is in the HUD:
`PreArm: Motors: Check frame class and type` and `Bat1 0.00v 0.0A 0%`.

**CONFIG → Full Parameter List:**

| Parameter | Value | Why |
|---|---|---|
| `FRAME_CLASS` | `1` | quad. At 0 the motor library never initialises and the vehicle cannot arm |
| `FRAME_TYPE` | `1` | X |
| `BATT_MONITOR` | `4` | analog V+I — removes the 0.00 V battery and its prearm failure |
| `ARMING_CHECK` | `1` | all checks on. This is a rehearsal; do not disable checks |
| `COMPASS_USE2` | `0` | SITL's second and third compasses cause EKF |
| `COMPASS_USE3` | `0` | variance oscillation. One compass cannot disagree with itself |

**Write Params → Refresh Params → read them back.**

### 0.3 Restart SITL

`FRAME_CLASS` and `BATT_MONITOR` only bind at boot. Close the `ArduCopter.exe`
window and relaunch from the SIMULATION tab.

**Pass:** HUD shows `Frame: QUAD/X`, battery near 12.6 V, and *Not Ready to
Arm* clears within ~30 s.

### 0.4 Install Python and pymavlink

Python from python.org, **tick "Add to PATH"**.

```
python -m pip install pymavlink
```

On Windows the command is `python`, not `python3`.

**Pass:** `python -c "import pymavlink; print(pymavlink.__version__)"` prints a
version.

---

## Phase 0.5 — pre-session health check

Do this **every session**, before running anything. Thirty seconds, and it
prevents reading a bad run as a code problem.

| Check | Where | Pass |
|---|---|---|
| Vehicle armable | HUD | no `PreArm:` text, not *Not Ready to Arm* |
| Battery | HUD | above ~11 V. SITL drains it; restart SITL if low |
| EKF health | HUD → click **EKF** | all bars below the red 0.8 line |
| Compass stable | **Messages** tab | no repeating `EKF3 IMU*switching to compass*` |
| GPS | HUD | `GPS: 3D Fix` or better, 10+ sats |

**If the EKF compass bar is red:** stop. `FS_EKF_THRESH` defaults to 0.8 and
`FS_EKF_ACTION` defaults to 1 (LAND), so the vehicle will drop out of GUIDED on
its own mid-test. Nothing measured in that state tells you anything about your
code. Fix it per step 0.2, or load ArduPilot's SITL defaults:
`Documents\Mission Planner\sitl\` → **Full Parameter List → Load from file** →
re-apply 0.2 → reboot.

**If the battery is low:** restart SITL. A low-battery failsafe will pull the
vehicle out of GUIDED exactly like an EKF failsafe.

---

## Phase A — laptop only

All four stages against SITL on the same machine.

```
cd <repo>
set FC_CONN=tcp:127.0.0.1:5762
```

Port 5762 is SITL's `SERIAL1`. Mission Planner holds 5760, so your script gets
its own link and the two do not fight.

On Linux or macOS use `export FC_CONN=tcp:127.0.0.1:5762`.

### A.1 — Stage 1: the link

```
python sitl_01_connect.py
```

**Pass:**

```
CONNECTED  system=1 component=1
  roll=+0.07 pitch=+0.06
  GPS fix=6 sats=10
  ...
  mode=STABILIZE
OK
```

**Check `system=1 component=1`.** Anything else means you are reading a
different device — see [Troubleshooting](#troubleshooting-index).

### A.2 — Stage 2: arm and take off

```
python sitl_02_takeoff.py
```

**Pass:**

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

The vehicle stays armed and hovering after the script exits. In GUIDED it
holds position with nothing attached.

**Watch for:** any `FC: PreArm:` line printed during `prearm status` is the
reason a later step will fail. Deal with it now.

### A.3 — Stage 3: velocity control

```
python sitl_03_velocity.py
```

**Pass:**

```
state: mode=GUIDED armed=True  (from sys 1 comp 1)
forward:  cmd vx=+0.50 ...  3s
          -> peak 0.50 m/s   moved  1.16 m
...
PASS - velocity targets accepted AND the vehicle responded.
```

**What good looks like:** peak speed within ~10% of commanded, displacement
roughly `commanded × duration` minus the acceleration ramp — about 1.1–1.3 m
for a 3 s leg at 0.5 m/s. An exact 1.50 m would be suspicious.

Also watch the Mission Planner map: the icon should move out and come back.

### A.4 — Stage 4: the obstacle loop

```
python sitl_04_lidar_brake.py --sim
```

`--sim` generates a fake obstacle. No lidar needed.

**Pass:**

```
state: mode=GUIDED armed=True  (from sys 1 comp 1)
  CLEAR    fwd= 2.74  tilt= 0.1deg  -> vx=0.50  gs=0.01
  SLOW     fwd= 2.00  tilt= 0.7deg  -> vx=0.50  gs=0.46
  STOP     fwd= 0.99  tilt= 0.8deg  -> vx=0.00  gs=0.05
  SLOW     fwd= 1.01  tilt= 0.1deg  -> vx=0.01  gs=0.02
  CLEAR    fwd= 2.02  tilt= 1.2deg  -> vx=0.50  gs=0.41
```

**Read the columns:**

| column | meaning | healthy |
|---|---|---|
| `fwd` | metres to the nearest obstacle ahead | sweeps 3.0 ↔ 0.5 on a 20 s cycle |
| `tilt` | worst-case roll/pitch | under ~5° |
| `vx` | what we commanded | 0.50 clear, ramping, 0.00 stopped |
| `gs` | what the vehicle actually did | tracks `vx` within ~1 sample |

Let it run three or four full cycles, then **Ctrl+C**. It sends zero velocity
five times on the way out.

**Any `!!` or `ABORT` line means stop and read it** — those are the guards
firing, and they are almost always telling you about the vehicle, not the code.

**Phase A complete.** Link, arming, takeoff, velocity control and obstacle
braking, all with measured outcomes.

---

## Phase B — companion computer over the network

Same code, same simulator, now running on the Raspberry Pi. This tests the
companion computer's path to a flight controller with nothing at risk.

### B.1 — addresses

On the laptop: `ipconfig` → IPv4 address of the Wi-Fi adapter. Call it
`LAPTOP_IP`.

On the Pi: `hostname -I` → first address. Call it `PI_IP`.

**Pass:** first three octets match. If they do not, the two machines are not
on the same subnet and nothing below will work.

### B.2 — copy the files

From the repo directory on the laptop:

```
scp fclink.py sitl_01_connect.py sitl_02_takeoff.py sitl_03_velocity.py sitl_04_lidar_brake.py pi@PI_IP:~/
```

All five must land in the **same folder** — every script imports `fclink`.

**Pass:** five transfers at 100%.

### B.3 — pymavlink on the Pi

```
python3 -c "import pymavlink; print(pymavlink.__file__)"
```

If missing: `pip3 install pymavlink --break-system-packages`

### B.4 — connect the Pi to SITL

SITL's `SERIAL2` on TCP 5763 is unused and reachable across the network.

On the Pi:

```
export FC_CONN=tcp:LAPTOP_IP:5763
python3 sitl_01_connect.py
```

**Pass:** `CONNECTED system=1 component=1`.

**If it times out:** Windows Firewall. **Windows Defender Firewall → Allow an
app** → add `ArduCopter.exe` → tick **Private**. Retry.

**Fallback if the firewall cannot be changed:** Mission Planner **Ctrl+F →
Mavlink** → add a UDP client output to `PI_IP:14550`. Then on the Pi:

```
export FC_CONN=udpin:0.0.0.0:14550
python3 sitl_01_connect.py
```

Outbound UDP from Windows is rarely blocked. Note `udpin` — the Pi binds the
port, so the Pi is the "in" side.

### B.5 — fly it from the Pi

```
python3 sitl_02_takeoff.py
python3 sitl_03_velocity.py
python3 sitl_04_lidar_brake.py --sim
```

**Pass:** identical output to Phase A. Higher latency over Wi-Fi is normal;
`gs` may lag `vx` by a sample more than it did locally.

**Phase B complete.** The companion computer has armed, flown and manoeuvred
an autopilot over a network link.

---

## Phase C — hardware in the loop

**The highest-value test in the project.** Real lidar on the desk, real
decision code on the Pi, simulated aircraft. A genuine sensor fault, a genuine
timing problem or a genuine wiring mistake will show up here, and nothing can
crash.

### C.1 — lidar alone, no autopilot

Confirm the sensor works before involving anything else.

```
ls -l /dev/ttyUSB0
python3 obstacle_watch.py        # or your own scan dump
```

**Pass:** plausible ranges, and moving an object changes them.

### C.2 — verify the angle offset

**Do not skip this.** Place an object **directly ahead of the nose** at about
1 m and confirm the minimum range appears near 0°.

If the minimum appears at 90° or 180°, set `ANGLE_OFFSET` in
`sitl_04_lidar_brake.py` to correct it. Reading the offset off the mounting
drawing instead of measuring it is how you end up braking for walls behind you.

**Pass:** object ahead → minimum range near 0°.

### C.3 — the full loop

Vehicle armed and hovering in GUIDED (run `sitl_02_takeoff.py` first), then on
the Pi:

```
python3 sitl_04_lidar_brake.py
```

No `--sim`.

Walk an object slowly toward the lidar.

**Pass:** `CLEAR → SLOW → STOP` as the object closes, `STOP → SLOW → CLEAR` as
it retreats, `gs` following `vx`, and the Mission Planner map showing the
simulated vehicle slowing and stopping in step with your hand.

**Also test the failure path:** unplug the lidar mid-run. The state must go to
`STALE LIDAR` with `vx=0.00` within 0.5 s. A sensor that stops reporting must
never read as "clear".

---

## Phase D — the real aircraft

**Every one of these must be true before the first powered test:**

- [ ] Phases A, B and C all pass
- [ ] `bash tests/run_all.sh` → 6 passed
- [ ] Airframe tuned and flying cleanly on its own — rate loop, notch filter,
      altitude hold
- [ ] RC failsafe bench-tested: props off, arm in Stabilize, switch the TX off,
      confirm the autopilot announces the failsafe
- [ ] A position estimate exists indoors. **GUIDED will not work without one**,
      and GPS is not it indoors — optical flow or fiducial markers
- [ ] A pilot on the sticks with a mode switch to Stabilize, who has practised
      taking over

Then:

```
export FC_CONN=/dev/ttyAMA0      # Pi 5: NOT /dev/serial0
python3 sitl_01_connect.py
```

**Props off for the first run of every stage.** Stage 2 will spin motors.

Reduce `MAX_V` in `sitl_04_lidar_brake.py` to 0.2 m/s for the first flights.
Fly at **1.5 m or above** — below that the tilt gate's floor-rejection
geometry stops holding (see `docs/01-mavlink-concepts.md` and the comments in
the script).

---

## Troubleshooting index

Keyed by the exact text you see.

| Symptom | Cause | Fix |
|---|---|---|
| `'python3' is not recognized` | Windows uses `python` | use `python` |
| VS Code opens instead of running | `.py` is not executable on Windows | prefix with `python ` |
| `ModuleNotFoundError: No module named 'fclink'` | the shared module is not in the same folder | copy `fclink.py` next to the scripts |
| `ModuleNotFoundError: No module named 'ydlidar'` | real-lidar path on a machine without the SDK | add `--sim`, or run on the Pi |
| `NO AUTOPILOT HEARTBEAT` | wrong port, SITL not running, or firewall | check the SITL console bound that port; see B.4 |
| `PreArm: Motors: Check frame class and type` | `FRAME_CLASS = 0` | step 0.2 |
| `PreArm: Battery 1 unhealthy` / `Bat1 0.00v` | `BATT_MONITOR = 0` | step 0.2 |
| `PreArm: 3D Accel calibration needed` | blank parameter set | load SITL defaults, step 0.5 |
| `mode GUIDED REFUSED` | prearm failing, or no position estimate | read the `FC:` lines above it |
| `could not arm in 60 s` | a prearm check | read the `FC:` lines |
| `takeoff refused (result=4)` | already flying | correct behaviour. Land or disarm first |
| `state: mode=Mode(0x00000000) armed=False` | reading a non-autopilot heartbeat | you are on an old `fclink.py`; the current one filters by source |
| `REFUSING TO SEND` | not armed, or not in GUIDED | run `sitl_02_takeoff.py` first |
| `NO RESPONSE` in the response check | commands accepted, vehicle not moving | check still in GUIDED; check no GCS "Fly To Here" is overriding |
| `VEHICLE IS NOT STOPPING` | commanded 0, still moving | usually EKF — run the Phase 0.5 health check |
| `ABORT - groundspeed ... exceeded` | vehicle outrunning its commands | estimator or controller. Phase 0.5, especially the EKF bars |
| `Error compass variance` in the HUD | EKF failsafe threshold reached | step 0.2 `COMPASS_USE2/3 = 0`, or load SITL defaults |
| `EKF3 IMU* switching to compass *` repeating | multiple uncalibrated compasses | same |

---

## Reference

### SITL ports

| port | ArduPilot serial | use |
|---|---|---|
| 5760 | SERIAL0 | Mission Planner |
| 5762 | SERIAL1 | your script, same machine |
| 5763 | SERIAL2 | companion computer, over the network |

Independent TCP listeners — three clients can attach at once.

### Exit codes

| code | meaning |
|---|---|
| 0 | pass |
| 1 | state gate refused — not armed, or not in GUIDED |
| 2 | commands accepted but the vehicle did not move |
| 3 | divergence abort — vehicle outran its commands |

Useful in a shell: `python sitl_03_velocity.py && echo OK`

### Connection strings

| string | use |
|---|---|
| `tcp:127.0.0.1:5762` | SITL, same machine |
| `tcp:LAPTOP_IP:5763` | SITL, across the network |
| `udpin:0.0.0.0:14550` | receiving forwarded MAVLink — **you bind the port** |
| `/dev/ttyAMA0` | real flight controller on a Pi 5 GPIO UART |

### Running the test suite

```
bash tests/run_all.sh
```

Needs no SITL, no hardware, no network. Run it after any change to the scripts
and before any flight.
