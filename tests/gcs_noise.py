"""Test harness only: impersonates the GCS heartbeat that ArduPilot forwards
between links.  Reproduces 'mode=Mode(0x00000000) armed=False'."""
import time
from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mav

import sys
_port = int(sys.argv[1]) if len(sys.argv) > 1 else 14550
c = mavutil.mavlink_connection(f'udpout:127.0.0.1:{_port}',
                               source_system=255, source_component=190)
print("gcs noise up")
while True:
    c.mav.heartbeat_send(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0,
                         mav.MAV_STATE_ACTIVE)
    time.sleep(0.2)
