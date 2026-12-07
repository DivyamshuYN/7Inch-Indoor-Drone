#!/usr/bin/env python3
"""ArduPilot forwards broadcast packets between links.

A GCS heartbeat arriving on SERIAL0 is re-emitted on SERIAL1, where a
companion-computer script sees it.  It is MAV_TYPE_GCS, system 255,
component 190, custom_mode 0, no armed bit.  Read as the vehicle's state it
yields 'mode=Mode(0x00000000) armed=False' while the aircraft is armed and
flying.  Observed on real SITL.

Asserts that the link pins itself to the autopilot and parks foreign traffic.
"""
import os, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _harness import start_mock, start_gcs_noise, stop, report

PORT = 14571
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

mock = noise = None
fails = []
detail = []
try:
    mock = start_mock(PORT)
    noise = start_gcs_noise(PORT)
    from pymavlink import mavutil
    from fclink import connect

    link = connect(f"udpin:127.0.0.1:{PORT}", verbose=False)

    if (link.m.target_system, link.m.target_component) != (1, 1):
        fails.append(f"pinned to {link.m.target_system}/{link.m.target_component}, "
                     "expected the autopilot at 1/1")
    detail.append(f"pinned to system {link.m.target_system} "
                  f"component {link.m.target_component}")

    # the vehicle is disarmed in STABILIZE; the GCS heartbeat looks identical
    # in armed state, so put the vehicle somewhere distinguishable first
    link.set_mode("GUIDED")
    link.arm()

    seen = []
    t0 = time.time()
    while time.time() - t0 < 4:
        hb = link.wait("HEARTBEAT", timeout=1)
        if hb:
            seen.append((hb.get_srcSystem(), hb.get_srcComponent(),
                         mavutil.mode_string_v10(hb)))
    bad = [x for x in seen if x[0] != 1]
    if bad:
        fails.append(f"{len(bad)} foreign heartbeats reached latest: {bad[:3]}")
    if not seen:
        fails.append("no heartbeats at all - harness problem")
    detail.append(f"{len(seen)} heartbeats read, all from "
                  f"{sorted({x[0] for x in seen})}, modes "
                  f"{sorted({x[2] for x in seen})}")

    fh = link.foreign.get("HEARTBEAT")
    if fh is None:
        fails.append("no foreign heartbeat parked - the GCS noise never arrived, "
                     "so this test proved nothing")
    else:
        detail.append(f"foreign traffic parked separately: system "
                      f"{fh.get_srcSystem()} component {fh.get_srcComponent()} "
                      f"-> {mavutil.mode_string_v10(fh)}")
    link.m.close()
finally:
    stop(mock, noise)

sys.exit(report("foreign heartbeats never reach vehicle state",
                not fails, "\n".join(detail + fails)))
