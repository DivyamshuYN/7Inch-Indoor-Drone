"""Minimal fake ArduCopter that speaks enough MAVLink to exercise the client scripts."""
import time, threading, math
from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mav

MODES={0:'STABILIZE',2:'ALT_HOLD',4:'GUIDED',5:'LOITER',6:'RTL',9:'LAND'}
class Mock:
    def __init__(self, url='udpout:127.0.0.1:14550'):
        self.c=mavutil.mavlink_connection(url, source_system=1, source_component=1)
        self.mode=0; self.armed=False; self.alt=0.0; self.tgt_alt=0.0
        self.vel=(0,0,0); self.t0=time.time(); self.run=True
        self.lat=12.97; self.lon=77.59; self.tlast=time.time()
    def _hb(self):
      try:
        while self.run:
            base=mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED|(mav.MAV_MODE_FLAG_SAFETY_ARMED if self.armed else 0)
            self.c.mav.heartbeat_send(mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_ARDUPILOTMEGA,
                                      base, self.mode, mav.MAV_STATE_ACTIVE)
            self.c.mav.gps_raw_int_send(int((time.time()-self.t0)*1e6),3,
                                        int(12.97*1e7),int(77.59*1e7),0,80,80,0,0,14)
            if self.armed and self.tgt_alt>0:
                self.alt=min(self.tgt_alt, self.alt+0.5)
            # integrate commanded body velocity (yaw = 0, so vx -> north)
            now=time.time(); dt=now-self.tlast; self.tlast=now
            vx,vy,vz=self.vel
            self.lat += (vx*dt)/111320.0
            self.lon += (vy*dt)/(111320.0*math.cos(math.radians(self.lat)))
            self.c.mav.global_position_int_send(int((now-self.t0)*1e3),
                int(self.lat*1e7),int(self.lon*1e7),int(self.alt*1000),
                int(self.alt*1000),int(vx*100),int(vy*100),int(vz*100),0)
            self.c.mav.attitude_send(int((time.time()-self.t0)*1e3),0.01,0.02,0.0,0,0,0)
            time.sleep(0.25)
      except Exception as e:
        import traceback; traceback.print_exc()
    def serve(self):
        threading.Thread(target=self._hb,daemon=True).start()
        print("mock autopilot up")
        while self.run:
            m=self.c.recv_match(blocking=True,timeout=1)
            if m is None: continue
            t=m.get_type()
            if t=='COMMAND_LONG':
                cid=m.command; res=mav.MAV_RESULT_ACCEPTED
                if cid==mav.MAV_CMD_COMPONENT_ARM_DISARM:
                    if m.param1==1 and self.mode!=4: res=mav.MAV_RESULT_FAILED
                    else: self.armed=bool(m.param1==1); print("  ARM" if self.armed else "  DISARM")
                elif cid==mav.MAV_CMD_NAV_TAKEOFF:
                    self.tgt_alt=m.param7; print(f"  TAKEOFF -> {m.param7} m")
                elif cid==mav.MAV_CMD_DO_SET_MODE:
                    self.mode=int(m.param2); print("  mode ->",MODES.get(self.mode,self.mode))
                self.c.mav.command_ack_send(cid,res)
            elif t=='SET_MODE':
                self.mode=m.custom_mode; print("  mode ->",MODES.get(self.mode,self.mode))
            elif t=='SET_POSITION_TARGET_LOCAL_NED':
                if (m.vx,m.vy,m.vz)!=self.vel:
                    print(f"  VEL cmd vx={m.vx:+.2f} vy={m.vy:+.2f} vz={m.vz:+.2f} frame={m.coordinate_frame} mask={m.type_mask:#014b}")
                self.vel=(m.vx,m.vy,m.vz)
            elif t=='REQUEST_DATA_STREAM':
                pass
if __name__=='__main__':
    import sys
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 14550
    Mock(f'udpout:127.0.0.1:{port}').serve()
