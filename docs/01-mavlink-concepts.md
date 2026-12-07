# MAVLink concepts you need before reading the code

Enough protocol to understand every decision in `fclink.py`. Not a protocol
reference — just the parts that bite.

---

## 1. Addressing: systems and components

Every MAVLink message carries a **source system id** and a **source component
id**, and every command carries a **target** pair.

- A *system* is a whole vehicle or a whole ground station.
- A *component* is a device inside it — autopilot, gimbal, companion computer.

Conventional ids:

| Device | system | component |
|---|---|---|
| ArduPilot autopilot | 1 | 1 (`MAV_COMP_ID_AUTOPILOT1`) |
| Mission Planner | 255 | 190 (`MAV_COMP_ID_MISSIONPLANNER`) |
| QGroundControl | 255 | 190 |
| your companion script | 255 | 190 by default in pymavlink |

**System 0 is the broadcast address.** A command addressed to system 0 is
acted on by every vehicle that receives it. If your `target_system` is
accidentally 0 — which is pymavlink's initial value — every command you send
goes to everything on the link. On a bench with one SITL instance you will
never notice. With two vehicles powered up, you will.

This is why `Link.connect()` pins the ids explicitly rather than trusting
`wait_heartbeat()`.

## 2. ArduPilot forwards broadcast traffic between links

ArduPilot routes MAVLink between its serial ports. A packet addressed to a
system it does not recognise, or broadcast to system 0, is forwarded out the
other links.

Practical consequence: if Mission Planner is on SERIAL0 and your Pi is on
SERIAL1, **the GCS's heartbeats appear on the Pi's link**. They look like
this:

```
MAV_TYPE_GCS, system 255, component 190, custom_mode = 0, no armed bit
```

Read as if it were the vehicle, that says *disarmed, in an unmappable mode*.
Which is how you get:

```
state: mode=Mode(0x00000000) armed=False
```

printed by a script attached to an aircraft that is armed and hovering at 5 m.

Reference: <https://ardupilot.org/dev/docs/mavlink-routing-in-ardupilot.html>

## 3. `recv_match(type=X)` discards everything else

This is the one that costs the most time.

```python
msg = conn.recv_match(type='STATUSTEXT', blocking=False)
```

That does **not** peek for a STATUSTEXT. It reads messages off the buffer,
and every message that is not a STATUSTEXT is **thrown away**. If another
part of your program was waiting for `ATTITUDE`, those messages are gone.

Two consumers asking for different types will starve each other, and the
symptom is not an error — it is a loop that silently stops seeing data.

The fix used here: exactly one `recv_match()` with no type filter, in
`Link.pump()`, writing into a cache keyed by message type. Everything else
reads the cache.

## 4. Flight modes live in the heartbeat, as a number

`HEARTBEAT.custom_mode` holds the mode as an integer whose meaning depends on
the vehicle type. Copter GUIDED is 4; Plane GUIDED is 15. Never hard-code it —
`conn.mode_mapping()` returns this vehicle's name→number table.

Arm state is not a field. It is one bit inside `base_mode`:

```python
armed = bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
```

If `mavutil.mode_string_v10()` returns something like `Mode(0x00000000)`, the
lookup **failed** — you are almost certainly reading a heartbeat from
something that is not a copter. See §2.

## 5. Commands: `COMMAND_LONG` and `COMMAND_ACK`

Discrete actions — arm, set mode, take off — go out as `COMMAND_LONG` with up
to seven float parameters, and the autopilot replies with a `COMMAND_ACK`.

```python
conn.mav.command_long_send(
    target_system, target_component,
    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
    0,                      # confirmation counter
    1, 0, 0, 0, 0, 0, 0)    # params 1-7
```

Results you will actually see:

| value | name | meaning |
|---|---|---|
| 0 | `ACCEPTED` | received and accepted |
| 3 | `DENIED` | not allowed right now |
| 4 | `FAILED` | tried and could not — e.g. a prearm check |

**Always check `ack.command` matches what you sent.** On a busy link an ACK
for a different command will arrive and look like yours.

**An ACK is not proof of effect.** It means the command was accepted for
processing. For a mode change, confirm against the next heartbeat. For a
takeoff, watch the altitude. This distinction is the reason stages 2–4 all
measure outcomes rather than trusting acknowledgements.

## 6. `SET_POSITION_TARGET_LOCAL_NED` has no acknowledgement at all

Velocity and position targets are *streamed*, not commanded. There is no ACK
and no error. If the vehicle is not in GUIDED, the message is **silently
discarded**.

That is the single most dangerous property in this whole protocol for someone
writing a companion script, because the failure is indistinguishable from
success at the MAVLink layer. Hence the state gate in stage 3.

### The type mask

One message carries position, velocity, acceleration, yaw and yaw rate. The
`type_mask` says which fields to **ignore** — a *set* bit means ignore.

```
bit 0  x        bit 3  vx       bit 6  afx      bit 9   force
bit 1  y        bit 4  vy       bit 7  afy      bit 10  yaw
bit 2  z        bit 5  vz       bit 8  afz      bit 11  yaw_rate
```

Velocity only:

```
0b0000 1111 1100 0111
       |||| ||^^ ^^^^--- bits 0-2 set   -> ignore position
       |||| ||           bits 3-5 clear -> USE velocity
       ^^^^ ^^---------- bits 6-11 set  -> ignore accel / yaw
```

Bit 9 is set in this conventional value even though it is a flag rather than
an ignore bit. ArduPilot does not act on it in this context, and this exact
mask is the one in ArduPilot's own documentation.

### Frames

| frame | meaning |
|---|---|
| `MAV_FRAME_LOCAL_NED` | axes fixed to the world — x is North |
| `MAV_FRAME_BODY_NED` | axes rotate with the aircraft — x is forward |

This project uses `BODY_NED` because "move forward" is what an obstacle
avoidance loop means. **z is DOWN in both** — positive `vz` descends.

### The 2 Hz rule

ArduCopter treats a velocity target as valid for a short window. Stop sending
and it reverts to holding position. That is a good safety default, but it
means a loop that blocks on a slow sensor read will stutter. These scripts
send at 10 Hz.

## 7. Telemetry does not stream unless you ask

ArduPilot sends very little unsolicited data over a link it has not been told
is a GCS. If `ATTITUDE` and `GPS_RAW_INT` come back empty, this is why:

```python
conn.mav.request_data_stream_send(
    target_system, target_component,
    mavutil.mavlink.MAV_DATA_STREAM_ALL,
    10,     # Hz
    1)      # 1 = start, 0 = stop
```

10 Hz for everything is fine on USB, TCP or a local UART. Drop it to 4 Hz on
a 57600-baud telemetry radio or you will saturate the link.

## 8. Connection strings

| string | meaning |
|---|---|
| `tcp:127.0.0.1:5762` | connect out to a TCP server |
| `udpin:0.0.0.0:14550` | **bind** this port, wait to be sent to |
| `udpout:127.0.0.1:14550` | send to this address |
| `/dev/ttyAMA0` | serial — `baud` now matters |

`udpin` vs `udpout` catches everyone. **The side that binds the port is
`udpin`.** If SITL is configured to send to the Pi, the Pi is `udpin`.

## 9. Raspberry Pi 5 serial ports

On a Pi 5, `/dev/serial0` is **not** the GPIO UART. It maps to `ttyAMA10`.
The GPIO UART on pins 8 and 10 is `/dev/ttyAMA0`.

A loopback test settles it in thirty seconds — jumper GPIO14 to GPIO15, write
bytes, read them back. On `/dev/serial0` you get `b''`; on `/dev/ttyAMA0` you
get your bytes.

That single alias cost six weeks of an apparently dead link on this project.

## 10. SITL ports

| port | ArduPilot serial | typical use |
|---|---|---|
| 5760 | SERIAL0 | Mission Planner |
| 5762 | SERIAL1 | your script on the same machine |
| 5763 | SERIAL2 | a companion computer on another machine |

They are independent TCP listeners, so three clients can attach at once
without fighting. 5763 is how the Pi talks to SITL across the network without
configuring any forwarding.
