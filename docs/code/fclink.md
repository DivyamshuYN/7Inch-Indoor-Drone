# `fclink.py` — the link layer

Everything that touches MAVLink goes through this file. It is the largest
module and the one worth understanding properly, because three of the six
failures in the build log were caused by things it now prevents.

Read `docs/01-mavlink-concepts.md` first if you have not.

---

## What it is for

`pymavlink` gives you a raw message pipe. It does not give you:

- any guarantee you are talking to the autopilot and not some other device
  on the same link,
- a safe way to read several message types at once,
- any notion of whether the vehicle did what you asked.

`fclink` closes those three gaps. It is one class, `Link`, plus a `connect()`
convenience wrapper.

---

## The three MAVLink facts that shape the design

**1. Addressing.** Every message carries a source system and component id.
ArduPilot's autopilot is normally system 1, component 1. Mission Planner is
system 255, component 190. **System 0 is broadcast** — a command addressed to
0 is acted on by everything on the link. `pymavlink` initialises
`target_system` to 0.

**2. ArduPilot forwards broadcast traffic between links.** A GCS heartbeat
arriving on SERIAL0 is re-emitted on SERIAL1 where your companion script sees
it. It is `MAV_TYPE_GCS`, `custom_mode = 0`, no armed bit. Read as the
vehicle, that says *disarmed, in an unmappable mode* — while the aircraft is
armed and hovering.

**3. `recv_match(type=X)` is not a peek.** It reads messages off the buffer
and **discards every one that does not match X**. Two callers asking for
different types starve each other, and the symptom is not an error — it is a
loop that silently stops seeing data.

Fact 3 is why there is exactly one `recv` in the codebase. Facts 1 and 2 are
why `connect()` pins the ids itself.

---

## Walkthrough

### `__init__` — open the link, announce it first

```python
print(f"link -> {url}")
try:
    self.m = mavutil.mavlink_connection(url, baud=baud)
except ConnectionRefusedError:
    ...
```

The `print` comes **before** the connection attempt deliberately. pymavlink
opens the TCP socket inside `mavlink_connection()`, before `connect()` ever
runs, so an unhandled failure produces a traceback that never names the
address it tried. That cost four debugging rounds on 29 October; the fix is
one line.

The `ConnectionRefusedError` handler exists because *refused* and *timed out*
mean different things and the distinction is the diagnosis:

- **refused** — the host answered with an RST. Something is there; nothing is
  listening on that port. Usually `FC_CONN` is unset and the script has fallen
  back to `DEFAULT_CONN`, pointing at the local machine.
- **timed out** — nothing answered. Wrong host, or a firewall dropping.

Four caches are set up:

| attribute | holds |
|---|---|
| `latest` | most recent message of each type **from the pinned autopilot** |
| `foreign` | most recent of each type from anything else |
| `received` | arrival time per type, so `age()` can work |
| `texts` | every STATUSTEXT, which is the only explanation you get for a refusal |

`foreign` is kept rather than dropped so you can see what else is on the link
while debugging. That is how the GCS-heartbeat bug was finally identified.

### `pump()` — the only `recv` in the codebase

```python
while True:
    msg = self.m.recv_match(blocking=False)   # no type filter
    if msg is None: return
    ...
```

No `type=` argument, so nothing is discarded — every message lands in one of
the two caches. `blocking=False` returns `None` on an empty buffer, which is
the exit condition.

Then the source filter:

```python
if self._pinned and (srcSystem != target_system or srcComponent != target_component):
    self.foreign[msg_type] = msg
    continue
```

`_pinned` is `False` until `connect()` has identified the autopilot — before
that we must accept everything, because we do not yet know who to trust.

**If you add code anywhere that calls `recv_match` directly, you reintroduce
the starvation bug.** There is no mechanism preventing it; only this note.

### `wait(msg_type, timeout)` — block for the *next* one

```python
self.latest.pop(msg_type, None)   # deliberate
```

Without the `pop`, you instantly get the cached copy back and think it is
fresh. That matters when waiting for a state *change* — a heartbeat that now
reports GUIDED. Dropping the cached copy forces a genuinely new message.

### `get(msg_type)` — freshest cached, never blocks

For control loops: you want the newest value available right now and must not
stall if it has not arrived. Use `wait()` when you genuinely need to pause.

### `age(*msg_types)` — how stale is my picture?

Returns seconds since the newest of these types last arrived, or `inf` if
never seen. Several types returns the **oldest**, because one stale stream
invalidates the picture.

This exists because `get()` returns a cached message with no indication of
age. If the link dies, a control loop keeps reading the last `ATTITUDE` and
`GLOBAL_POSITION_INT` forever: **a frozen attitude reads as perfectly level,
a frozen position reads as stationary.** Both look healthy. The lidar had a
staleness guard from the start; the far more important telemetry path did not.

### `connect()` — find the autopilot and pin to it

Keeps reading heartbeats until one looks like an autopilot:

```python
if hb.autopilot == mavutil.mavlink.MAV_AUTOPILOT_INVALID: continue  # a GCS
if hb.get_srcSystem() == 0: continue                                # broadcast
```

Then pins `target_system` / `target_component`, sets `_pinned`, and **clears
`latest`** — anything cached before the filter was active may have come from
the wrong device.

Finally it requests a telemetry stream. Without this, ArduPilot sends very
little unsolicited data over a link it does not recognise as a GCS and your
`ATTITUDE` reads come back empty.

### `set_mode(name)` — confirms against the heartbeat, not the ACK

An ACK means *received and accepted for processing*. The vehicle can still
fail to enter the mode — GUIDED needs a position estimate, and a vehicle with
`FRAME_CLASS` unset has no initialised motors. **The heartbeat is the only
statement of what mode it is actually in.**

Mode numbers differ per vehicle type, so `mode_mapping()` looks them up.
Never hard-code 4.

### `arm()` — retries, and why that is not a hack

ArduPilot refuses to arm while its EKF settles — roughly 30 s from boot in
SITL, longer on hardware waiting for GPS. A single attempt fails almost every
time on a freshly started vehicle. A real GCS retries too.

Note `ack.command` is always checked. On a busy link you can receive an ACK
for a different command and mistake it for yours.

### `send_velocity(vx, vy, vz)` — body-frame velocity

`MAV_FRAME_BODY_NED`: axes rotate with the aircraft. `vx` forward, `vy` right,
**`vz` DOWN** — positive descends.

The type mask says which fields to **ignore**; a set bit means ignore:

```
bit 0  x       bit 3  vx      bit 6  afx     bit 9  force
bit 1  y       bit 4  vy      bit 7  afy     bit 10 yaw
bit 2  z       bit 5  vz      bit 8  afz     bit 11 yaw_rate

0b0000111111000111   -> only bits 3,4,5 clear -> velocity only
```

**There is no ACK for this message.** Outside GUIDED it is silently
discarded. That is why `require_guided_armed()` exists.

### `require_guided_armed()` — the hard gate

Exits non-zero unless armed and in GUIDED. It prints the source ids:

```
state: mode=GUIDED armed=True  (from sys 1 comp 1)
```

so a repeat of the GCS-heartbeat bug is visible rather than silently wrong.

---

## Knobs

### `DEFAULT_CONN` — `"tcp:127.0.0.1:5762"`

Used when `FC_CONN` is unset. Named in the refused-error message because an
unset `FC_CONN` silently targeting the local machine is the most common cause
of that error on a companion computer.

Leave it. Set `FC_CONN` instead, and put it in `~/.bashrc` on the Pi so it
survives a reconnecting session.

### `baud` — default `921600`

**Serial links only.** Ignored for TCP and UDP.

Must match `SERIALx_BAUD` on the flight controller. A mismatch gives a
connection that opens cleanly and then never produces a heartbeat — which
looks identical to a wiring fault.

| change | effect |
|---|---|
| **lower** (57600) | for a telemetry radio. Also drop the stream rate below |
| **raise** | 921600 is already at the practical limit for most FC UARTs |

### Stream rate — `10` Hz, in `connect()`

```python
request_data_stream_send(..., MAV_DATA_STREAM_ALL, 10, 1)
```

| change | effect |
|---|---|
| **raise** | fresher telemetry, more bandwidth. Little benefit above 10 Hz when the control loop runs at 10 Hz |
| **lower** (4) | **required on a 57600-baud telemetry radio.** `ALL` at 10 Hz saturates it, and the symptom is dropped packets and jerky control, not an error |

If you lower this, raise `TELEM_STALE_S` in `sitl_04` to match — at 4 Hz a
message arrives every 250 ms, so a 1.5 s staleness threshold is six messages
of margin rather than fifteen.

### `wait()` poll interval — `0.02` s

50 Hz. Cheap and keeps CPU sane. No reason to change.

### `arm(timeout=60)`

Long enough for a cold EKF. Raise it if your GPS takes longer than a minute
to produce a usable fix outdoors.

### `set_mode(timeout=10)`

If GUIDED legitimately needs longer than 10 s to engage, the problem is the
position estimate, not this timeout. Fix the estimate.

---

## Failure modes this file is designed around

| symptom | cause | guard |
|---|---|---|
| `CONNECTION REFUSED` | `FC_CONN` unset, or SITL not running | `__init__` handler names the address and the likely cause |
| `mode=Mode(0x00000000) armed=False` on a flying aircraft | reading a forwarded GCS heartbeat | source filter in `pump()` |
| commands broadcast to everything | `target_system = 0` | `connect()` rejects system 0 and `MAV_AUTOPILOT_INVALID` |
| a loop that silently stops seeing data | two `recv_match` calls starving each other | one `recv`, in `pump()` |
| a dead link reading as a healthy vehicle | `get()` returning cached data forever | `age()`, used by `sitl_04` |
| "success" against a disarmed vehicle | no ACK for velocity targets | `require_guided_armed()` |
