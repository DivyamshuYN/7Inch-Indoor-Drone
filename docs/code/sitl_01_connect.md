# `sitl_01_connect.py` — stage 1, prove the link

The shortest script and the one to run first on any new link: new machine,
new cable, new port.

---

## What it proves

Bytes flow both ways, the autopilot is who we think it is, and telemetry is
streaming.

## What it deliberately does not do

**Send a single command.** Nothing here can move anything. That is the point
— if this stage fails, nothing after it is worth debugging, and you want to
establish that with a script that cannot hurt you.

---

## Walkthrough

```python
CONN = os.environ.get("FC_CONN", "tcp:127.0.0.1:5762")
```

An environment variable rather than a constant, so the **same file** runs
against SITL, over the network and against real hardware with nothing edited.
Editing a script between test environments is how a tested version and a
flown version drift apart.

```python
link = connect(CONN)
```

Blocks until it finds a heartbeat that genuinely came from an autopilot, then
pins the target ids. See [`fclink.md`](fclink.md).

The read loop calls `link.get()` twice, for two different message types:

```python
attitude = link.get('ATTITUDE')
gps      = link.get('GPS_RAW_INT')
```

**This is only safe because `fclink` caches everything.** With raw pymavlink,
a `recv_match` for ATTITUDE would throw away the GPS messages and vice versa.
That is the single most expensive misunderstanding in pymavlink and this loop
is the clearest place to see why the cache exists.

`57.3` is `180/π` — attitude arrives in radians, and degrees are easier to
sanity-check against a vehicle you can see.

GPS `fix_type`: 0/1 no fix, 2 = 2D, 3 = 3D, 4 = DGPS, 5 = RTK float, 6 = RTK
fixed. Anything ≥ 3 is usable for GUIDED **outdoors**.

---

## Knobs

### Run duration — `10` s

```python
deadline = time.time() + 10
```

Long enough to see telemetry settle. Raise it if you are watching for an
intermittent dropout; lower it if you are running this repeatedly in a script.

### Print interval — `0.5` s

Readable. Below ~0.2 s the output scrolls faster than you can read.

### `FC_CONN`

Not in the file — set it in the shell.

| value | use |
|---|---|
| `tcp:127.0.0.1:5762` | SITL on the same machine |
| `tcp:LAPTOP_IP:5763` | SITL across the network |
| `udpin:0.0.0.0:14550` | receiving forwarded MAVLink; **you bind the port** |
| `/dev/ttyAMA0` | real flight controller, Pi 5 GPIO UART |

[Certain] On a Raspberry Pi 5, `/dev/serial0` is **not** the GPIO UART — it
maps to `ttyAMA10`. Put the export in `~/.bashrc`; it is per-shell, and a
dropped SSH session loses it.

---

## Pass looks like

```
link -> tcp:127.0.0.1:5762
CONNECTED  system=1 component=1
  roll=+0.07 pitch=+0.06
  GPS fix=6 sats=10
  ...
  mode=STABILIZE
OK
```

**Check `system=1 component=1`.** Anything else means you are reading a
different device.
