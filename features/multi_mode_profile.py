# features/stablize_mission.py
"""
Common 5 m Mission + Directional Endpoints (velocity-based + relative NED) + Mission Planner
Modes: STABILIZE | ACRO | LOITER | GUIDED

- Velocity-based forward/back (no lat/lon)
- Relative N/E/S/W:
  - GUIDED: LOCAL_OFFSET_NED (exact)
  - STABILIZE/ACRO/LOITER: RC + velocity/heading integration (no lat/lon)
- Height: baro + climb-rate fusion; GPS rel-alt blended only if sats >= 6
- Mission planner: create a list of actions, start/stop/pause/resume, and detailed status
"""

from typing import Optional, Dict, Any, List
import time
import math
import threading
from pymavlink import mavutil

from connect import DroneConnector
from arm import DroneArmer
from mod import ModeController
from throttle import ThrottleController
from rc_controll import RCController

# FastAPI
try:
    from fastapi import APIRouter, HTTPException, BackgroundTasks
    from pydantic import BaseModel, Field
    FASTAPI_AVAILABLE = True
except Exception:
    FASTAPI_AVAILABLE = False


class MultiMode:
    def __init__(
            self,
            connector: DroneConnector,
            armer: Optional[DroneArmer] = None,
            mode_controller: Optional[ModeController] = None,
            throttle_controller: Optional[ThrottleController] = None,
            rc_controller: Optional[RCController] = None,
    ):
        self.connector = connector
        self.armer = armer or DroneArmer(connector)
        self.mode = mode_controller or ModeController(connector)
        self.throttle = throttle_controller or ThrottleController(connector)
        self.rc = rc_controller or RCController(connector)

        self._active = False
        self._hover_pwm = 1500
        self._last_error: Optional[str] = None
        self._last_result: Optional[Dict[str, Any]] = None

        # Height estimation
        self._h_est: float = 0.0
        self._h0_baro: Optional[float] = None
        self._last_h_t: Optional[float] = None
        self._allow_gps_height = True
        self._height_source: str = "BARO+CLIMB"
        self._qnh_hpa = 1013.25

        # Progress reporting
        self._progress = {
            "phase": "IDLE",      # IDLE|DISCONNECTED|TAKEOFF|FORWARD|BACKWARD|RELATIVE|TURN|RUN|DONE|PAUSED|STOPPED
            "dir": None,          # forward|backward|north|east|south|west
            "target_m": 0.0,
            "traveled_m": 0.0,
            "speed_mps": 0.0,
            "height_m": 0.0,
            "height_src": "BARO+CLIMB",
        }

        # Mission planner state
        self._mission_plan: List[Dict[str, Any]] = []
        self._mission_state: str = "IDLE"   # IDLE|RUNNING|PAUSED|STOPPED|DONE|ERROR
        self._mission_index: int = 0
        self._mission_completed: List[Dict[str, Any]] = []
        self._mission_thread: Optional[threading.Thread] = None
        self._mission_stop_flag = threading.Event()
        self._mission_pause_flag = threading.Event()
        self._mission_lock = threading.Lock()

    # -------- MAV helpers (safe when disconnected) --------
    def _master(self):
        if not self.connector.is_connected():
            raise RuntimeError("Not connected")
        return self.connector.get_connection()

    def _read_vfr_hud(self, timeout=0.3):
        if not self.connector.is_connected():
            return None
        return self._master().recv_match(type=["VFR_HUD"], blocking=True, timeout=timeout)

    def _read_attitude(self, timeout=0.3):
        if not self.connector.is_connected():
            return None
        return self._master().recv_match(type=["ATTITUDE"], blocking=True, timeout=timeout)

    def _read_scaled_pressure(self, timeout=0.3):
        if not self.connector.is_connected():
            return None
        return self._master().recv_match(type=["SCALED_PRESSURE"], blocking=True, timeout=timeout)

    def _read_gps_raw(self, timeout=0.3):
        if not self.connector.is_connected():
            return None
        return self._master().recv_match(type=["GPS_RAW_INT"], blocking=True, timeout=timeout)

    def _read_global_position(self, timeout=0.3):
        if not self.connector.is_connected():
            return None
        return self._master().recv_match(type=["GLOBAL_POSITION_INT"], blocking=True, timeout=timeout)

    def _get_groundspeed(self, timeout=0.3) -> Optional[float]:
        m = self._read_vfr_hud(timeout)
        return None if not m else float(getattr(m, "groundspeed", 0.0))

    # -------- Height estimation (baro+climb primary; optional GPS blend if sats>=6) --------
    def _pressure_to_alt(self, press_hpa: float) -> float:
        return 44330.0 * (1.0 - pow(max(1e-6, press_hpa) / self._qnh_hpa, 1.0 / 5.255))

    def _get_gps_sats(self) -> int:
        m = self._read_gps_raw(timeout=0.1)
        return int(getattr(m, "satellites_visible", 0)) if m else 0

    def _get_gps_rel_alt(self) -> Optional[float]:
        gp = self._read_global_position(timeout=0.15)
        if not gp:
            return None
        return float(getattr(gp, "relative_alt", 0)) / 1000.0

    def _get_climb_rate(self) -> float:
        vh = self._read_vfr_hud(timeout=0.15)
        return float(getattr(vh, "climb", 0.0)) if vh else 0.0

    def _get_current_height(self) -> Optional[float]:
        if not self.connector.is_connected():
            self._height_source = "DISCONNECTED"
            return None
        now = time.time()
        sp = self._read_scaled_pressure(timeout=0.05)
        press_hpa = float(getattr(sp, "press_abs", 0.0)) if sp else 0.0
        baro_alt = self._pressure_to_alt(press_hpa) if press_hpa > 0.0 else None
        if baro_alt is not None and self._h0_baro is None:
            self._h0_baro = baro_alt
        baro_rel = (baro_alt - self._h0_baro) if (baro_alt is not None and self._h0_baro is not None) else None
        climb = self._get_climb_rate()
        if self._last_h_t is None:
            self._h_est = baro_rel if baro_rel is not None else 0.0
            self._height_source = "BARO+CLIMB" if baro_rel is not None else "CLIMB_ONLY"
            self._last_h_t = now
            return self._h_est
        dt = max(1e-3, now - self._last_h_t)
        self._last_h_t = now
        h_pred = self._h_est + climb * dt
        if baro_rel is not None:
            alpha_baro = 0.2
            self._h_est = (1.0 - alpha_baro) * h_pred + alpha_baro * baro_rel
            self._height_source = "BARO+CLIMB"
        else:
            self._h_est = h_pred
            self._height_source = "CLIMB_ONLY"
        if self._allow_gps_height and self._get_gps_sats() >= 6:
            h_gps = self._get_gps_rel_alt()
            if h_gps is not None:
                alpha_gps = 0.15
                self._h_est = (1.0 - alpha_gps) * self._h_est + alpha_gps * h_gps
                self._height_source = "BARO+CLIMB(+GPS)"
        return self._h_est

    # -------- Core primitives --------
    def _arm_and_mode(self, mode: str) -> Dict[str, Any]:
        a = self.armer.smart_arm()
        if a.get("status") != "success":
            a = self.armer.simple_arm()
        if a.get("status") != "success":
            self._last_error = a.get("message", "Arming failed")
            return {"status": "error", "message": self._last_error}
        m = self.mode.set_mode(mode)
        if m.get("status") != "success":
            msg = (m.get("message") or "").lower()
            if "already" in msg and mode.lower() in msg:
                m = {"status": "success", "message": m.get("message", "")}
        if m.get("status") != "success":
            self._last_error = m.get("message", f"Mode {mode} failed")
            return {"status": "error", "message": self._last_error}
        return {"status": "success", "message": m.get("message", "")}

    def _takeoff_ramp_to(self, alt_m: float, max_time: float = 30.0) -> Dict[str, Any]:
        if not self.connector.is_connected():
            return {"status": "error", "message": "Not connected"}
        pwm = 1300
        start = time.time()
        self.throttle.auto_ramp_enabled = True
        self.throttle.set_throttle(pwm)
        time.sleep(1.0)
        last_alt = self._get_current_height() or 0.0
        self._progress.update({"phase": "TAKEOFF", "height_m": last_alt, "height_src": self._height_source})
        while time.time() - start < max_time:
            alt = self._get_current_height() or last_alt
            last_alt = alt
            self._progress.update({"height_m": alt, "height_src": self._height_source})
            if alt >= alt_m:
                self._hover_pwm = max(1450, min(1700, pwm - 20))
                self.throttle.set_throttle(self._hover_pwm)
                return {"status": "success", "altitude": alt}
            pwm = min(1750, pwm + 25)
            self.throttle.set_throttle(pwm)
            time.sleep(0.4)
        return {"status": "error", "message": "Takeoff timeout"}

    # -------- Velocity moves (kept) --------
    def _velocity_move_guided_body(self, vx: float, vy: float, vz: float, duration_s: float, rate_hz: int = 10) -> Dict[str, Any]:
        if not self.connector.is_connected():
            return {"status": "error", "message": "Not connected"}
        m = self._master()
        frame = mavutil.mavlink.MAV_FRAME_BODY_NED
        type_mask = 0b0000111111000111  # velocity-only
        t_end = time.time() + max(0.0, duration_s)
        period = 1.0 / max(1, rate_hz)
        while time.time() < t_end:
            m.mav.set_position_target_local_ned_send(
                0, m.target_system, m.target_component, frame, type_mask,
                0, 0, 0, float(vx), float(vy), float(vz), 0, 0, 0, 0, 0
            )
            time.sleep(period)
        for _ in range(3):
            m.mav.set_position_target_local_ned_send(
                0, m.target_system, m.target_component, frame, type_mask,
                0, 0, 0, 0.0, 0.0, 0.0, 0, 0, 0, 0, 0
            )
            time.sleep(period)
        return {"status": "success", "message": f"Velocity command completed ({vx:.2f},{vy:.2f},{vz:.2f}) m/s for {duration_s:.2f}s"}

    def _velocity_move_rc_integrated(self, forward_m: float, pitch_norm: float, speed_mps: float, hold_alt: bool, timeout_s: float = 20.0) -> Dict[str, Any]:
        if not self.connector.is_connected():
            return {"status": "error", "message": "Not connected"}
        self.rc.set_rc(0.0, pitch_norm, 0.0, auto_ramp=True, is_pwm=False)
        traveled = 0.0
        last_t = time.time()
        start_t = last_t
        while True:
            now = time.time()
            if now - start_t > timeout_s:
                break
            gs = self._get_groundspeed() or 0.0
            dt = now - last_t
            last_t = now
            use_speed = speed_mps if speed_mps > 0 else gs
            traveled += max(0.0, use_speed) * dt
            if hold_alt:
                try:
                    self.throttle.set_throttle(self._hover_pwm)
                except Exception:
                    pass
            self._progress.update({"traveled_m": round(traveled, 2), "speed_mps": round(gs, 2), "height_m": self._get_current_height() or 0.0, "height_src": self._height_source})
            if traveled >= forward_m:
                break
            time.sleep(0.05)
        self.rc.center_rc()
        status = "success" if traveled >= 0.9 * forward_m else "warning"
        return {"status": status, "message": f"Integrated {traveled:.1f} m (target {forward_m:.1f})", "distance": round(traveled, 2)}

    # -------- Relative N/E/S/W (GUIDED exact offsets; STABILIZE/ACRO emulate) --------
    def _goto_offset_local_ned(self, north_m: float, east_m: float, down_m: float = 0.0) -> Dict[str, Any]:
        if not self.connector.is_connected():
            return {"status": "error", "message": "Not connected"}
        m = self._master()
        frame = mavutil.mavlink.MAV_FRAME_LOCAL_OFFSET_NED
        type_mask = 0b0000111111111000  # positions only
        for _ in range(5):
            m.mav.set_position_target_local_ned_send(
                0, m.target_system, m.target_component, frame, type_mask,
                float(north_m), float(east_m), float(down_m),
                0, 0, 0, 0, 0, 0, 0, 0
            )
            time.sleep(0.05)
        return {"status": "success", "message": f"Offset NED sent N={north_m:.2f} E={east_m:.2f} D={down_m:.2f}"}

    def _relative_rc_integrated(self, direction: str, meters: float, speed_mps: float, hold_alt: bool, timeout_scale: float = 2.5) -> Dict[str, Any]:
        if not self.connector.is_connected():
            return {"status": "error", "message": "Not connected"}

        d = direction.lower()
        if d not in ("north", "east", "south", "west"):
            return {"status": "error", "message": f"Invalid direction: {direction}"}

        pitch_cmd = 0.0
        roll_cmd = 0.0
        axis_sign = 1.0

        if d == "north":
            pitch_cmd = -0.20; axis_sign = +1.0
        elif d == "south":
            pitch_cmd = +0.20; axis_sign = -1.0
        elif d == "east":
            roll_cmd = +0.20; axis_sign = +1.0
        elif d == "west":
            roll_cmd = -0.20; axis_sign = -1.0

        self.rc.set_rc(roll_cmd, pitch_cmd, 0.0, auto_ramp=True, is_pwm=False)

        traveled_axis = 0.0
        last_t = time.time()
        start_t = last_t
        max_time = meters / max(0.2, speed_mps) * timeout_scale + 5.0

        while time.time() - start_t < max_time and traveled_axis < meters:
            now = time.time()
            dt = now - last_t
            last_t = now

            gs = self._get_groundspeed() or 0.0
            att = self._read_attitude(timeout=0.05)
            yaw = float(getattr(att, "yaw", 0.0)) if att else 0.0

            if d in ("north", "south"):
                comp = math.cos(yaw) * axis_sign
            else:
                comp = math.sin(yaw) * axis_sign

            v_axis = max(0.0, speed_mps if speed_mps > 0 else gs) * max(-1.0, min(1.0, comp))
            traveled_axis += max(0.0, v_axis) * dt

            if hold_alt:
                try:
                    self.throttle.set_throttle(self._hover_pwm)
                except Exception:
                    pass

            self._progress.update({
                "phase": "RELATIVE",
                "dir": d,
                "target_m": round(meters, 2),
                "traveled_m": round(traveled_axis, 2),
                "speed_mps": round(gs, 2),
                "height_m": self._get_current_height() or 0.0,
                "height_src": self._height_source
            })

            time.sleep(0.05)

        self.rc.center_rc()
        status = "success" if traveled_axis >= 0.9 * meters else "warning"
        return {"status": status, "message": f"Relative {d} ~{traveled_axis:.2f} m (target {meters:.2f})", "distance": round(traveled_axis, 2)}

    def go_relative_direction(self, direction: str, meters: float = 5.0, hold_alt: bool = True) -> Dict[str, Any]:
        d = direction.lower()
        if d not in ("north", "east", "south", "west"):
            return {"status": "error", "message": f"Invalid direction: {direction}"}
        north, east = 0.0, 0.0
        if d == "north":
            north = +meters
        elif d == "south":
            north = -meters
        elif d == "east":
            east = +meters
        else:
            east = -meters
        down = 0.0 if hold_alt else 0.0
        self._progress.update({"phase": "RELATIVE", "dir": d, "target_m": meters})
        return self._goto_offset_local_ned(north, east, down)

    # -------- Turn helpers --------
    def _rc_turn_angle(self, angle_deg: float, yaw_rate_deg_s: float = 30.0) -> Dict[str, Any]:
        if not self.connector.is_connected():
            return {"status": "error", "message": "Not connected"}
        yaw0 = None
        try:
            att = self._read_attitude(timeout=0.5)
            if att:
                yaw0 = float(att.yaw)
        except Exception:
            yaw0 = None

        direction = 1 if angle_deg > 0 else -1
        yaw_norm = 0.25 * direction
        self.rc.set_rc(0.0, 0.0, yaw_norm, auto_ramp=True, is_pwm=False)

        max_time = abs(angle_deg) / max(5.0, yaw_rate_deg_s) * 2.0 + 2.0
        start = time.time()

        if yaw0 is None:
            time.sleep(max_time)
        else:
            while time.time() - start < max_time:
                att = self._read_attitude(timeout=0.2)
                if att:
                    dy = abs((float(att.yaw) - yaw0 + math.pi) % (2 * math.pi) - math.pi)
                    if math.degrees(dy) >= abs(angle_deg):
                        break

        self.rc.center_rc()
        self._progress.update({"phase": "TURN"})
        return {"status": "success", "message": f"Turned ~{angle_deg} deg (rc)"}

    def _guided_turn_angle(self, angle_deg: float, yaw_rate_deg_s: float = 30.0) -> Dict[str, Any]:
        if not self.connector.is_connected():
            return {"status": "error", "message": "Not connected"}
        m = self._master()
        direction = 1 if angle_deg >= 0 else -1
        m.mav.command_long_send(
            m.target_system, m.target_component,
            mavutil.mavlink.MAV_CMD_CONDITION_YAW, 0,
            abs(float(angle_deg)), float(yaw_rate_deg_s), direction, 1, 0, 0, 0
        )
        time.sleep(abs(angle_deg) / max(5.0, yaw_rate_deg_s) + 1.0)
        self._progress.update({"phase": "TURN"})
        return {"status": "success", "message": f"Turned ~{angle_deg} deg (guided)"}

    # -------- Public profile APIs (velocity-based) --------
    def run_mission(self, mode: str = "STABILIZE", takeoff_m: float = 5.0, distance_m: float = 5.0, speed_mps: float = 1.5) -> Dict[str, Any]:
        if not self.connector.is_connected():
            return {"status": "error", "message": "Not connected"}
        self._active = True
        self._progress.update({"phase": "IDLE", "dir": None, "target_m": distance_m, "traveled_m": 0.0})
        try:
            m = mode.upper()
            ok = self._arm_and_mode(m)
            if ok["status"] != "success":
                return ok

            if m == "GUIDED":
                self._guided_takeoff(takeoff_m)
                dur = max(0.1, distance_m / max(0.2, speed_mps))
                self._progress.update({"phase": "FORWARD", "dir": "forward", "target_m": distance_m, "traveled_m": 0.0})
                fwd = self._velocity_move_guided_body(vx=speed_mps, vy=0.0, vz=0.0, duration_s=dur, rate_hz=10)
                self._progress.update({"phase": "BACKWARD", "dir": "backward", "target_m": distance_m, "traveled_m": 0.0})
                back = self._velocity_move_guided_body(vx=-speed_mps, vy=0.0, vz=0.0, duration_s=dur, rate_hz=10)
            else:
                to = self._takeoff_ramp_to(takeoff_m)
                if to["status"] != "success":
                    return to
                hold_alt = m in ("STABILIZE", "ACRO")
                pf, pb = (-0.25, +0.25) if m == "STABILIZE" else (-0.15, +0.15) if m == "ACRO" else (-0.20, +0.20)
                self._progress.update({"phase": "FORWARD", "dir": "forward", "target_m": distance_m, "traveled_m": 0.0})
                fwd = self._velocity_move_rc_integrated(distance_m, pitch_norm=pf, speed_mps=speed_mps, hold_alt=hold_alt, timeout_s=distance_m / max(0.2, speed_mps) * 2.5 + 5.0)
                self._progress.update({"phase": "BACKWARD", "dir": "backward", "target_m": distance_m, "traveled_m": 0.0})
                back = self._velocity_move_rc_integrated(distance_m, pitch_norm=pb, speed_mps=speed_mps, hold_alt=hold_alt, timeout_s=distance_m / max(0.2, speed_mps) * 2.5 + 5.0)

            self._last_result = {
                "status": "success" if fwd.get("status") == "success" and back.get("status") == "success" else "warning",
                "forward": fwd,
                "back": back,
            }
            self._progress.update({"phase": "DONE"})
            return self._last_result
        except Exception as e:
            self._last_error = str(e)
            self._progress.update({"phase": "DONE"})
            return {"status": "error", "message": f"Mission failed: {e}"}
        finally:
            try:
                self.rc.center_rc()
            except Exception:
                pass
            self._active = False

    def _guided_takeoff(self, alt_m: float) -> None:
        if not self.connector.is_connected():
            return
        m = self._master()
        m.mav.command_long_send(
            m.target_system, m.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0,
            0, 0, 0, 0, 0, 0, float(alt_m)
        )
        t0 = time.time()
        self._progress.update({"phase": "TAKEOFF"})
        while time.time() - t0 < 25.0:
            alt = self._get_current_height() or 0.0
            self._progress.update({"height_m": alt, "height_src": self._height_source})
            if alt >= alt_m * 0.95:
                break
            time.sleep(0.5)

    # Single-direction APIs
    def go_forward(self, mode: str, distance_m: float, takeoff_m: float = 5.0, speed_mps: float = 1.5) -> Dict[str, Any]:
        m = mode.upper()
        ok = self._arm_and_mode(m)
        if ok["status"] != "success":
            return ok
        if m == "GUIDED":
            self._guided_takeoff(takeoff_m)
            dur = max(0.1, distance_m / max(0.2, speed_mps))
            self._progress.update({"phase": "FORWARD", "dir": "forward", "target_m": distance_m, "traveled_m": 0.0})
            return self._velocity_move_guided_body(vx=speed_mps, vy=0.0, vz=0.0, duration_s=dur, rate_hz=10)
        to = self._takeoff_ramp_to(takeoff_m)
        if to["status"] != "success":
            return to
        pf = -0.25 if m == "STABILIZE" else -0.15 if m == "ACRO" else -0.20
        hold_alt = m in ("STABILIZE", "ACRO")
        self._progress.update({"phase": "FORWARD", "dir": "forward", "target_m": distance_m, "traveled_m": 0.0})
        return self._velocity_move_rc_integrated(distance_m, pitch_norm=pf, speed_mps=speed_mps, hold_alt=hold_alt, timeout_s=distance_m / max(0.2, speed_mps) * 2.5 + 5.0)

    def go_backward(self, mode: str, distance_m: float, takeoff_m: float = 5.0, speed_mps: float = 1.5) -> Dict[str, Any]:
        m = mode.upper()
        ok = self._arm_and_mode(m)
        if ok["status"] != "success":
            return ok
        if m == "GUIDED":
            self._guided_takeoff(takeoff_m)
            dur = max(0.1, distance_m / max(0.2, speed_mps))
            self._progress.update({"phase": "BACKWARD", "dir": "backward", "target_m": distance_m, "traveled_m": 0.0})
            return self._velocity_move_guided_body(vx=-speed_mps, vy=0.0, vz=0.0, duration_s=dur, rate_hz=10)
        to = self._takeoff_ramp_to(takeoff_m)
        if to["status"] != "success":
            return to
        pb = +0.25 if m == "STABILIZE" else +0.15 if m == "ACRO" else +0.20
        hold_alt = m in ("STABILIZE", "ACRO")
        self._progress.update({"phase": "BACKWARD", "dir": "backward", "target_m": distance_m, "traveled_m": 0.0})
        return self._velocity_move_rc_integrated(distance_m, pitch_norm=pb, speed_mps=speed_mps, hold_alt=hold_alt, timeout_s=distance_m / max(0.2, speed_mps) * 2.5 + 5.0)

    def go_relative(self, mode: str, direction: str, meters: float = 5.0, takeoff_m: float = 5.0, speed_mps: float = 1.0) -> Dict[str, Any]:
        m = mode.upper()
        if m == "GUIDED":
            ok = self._arm_and_mode("GUIDED")
            if ok["status"] != "success":
                return ok
            self._guided_takeoff(takeoff_m)
            return self.go_relative_direction(direction, meters, hold_alt=True)
        ok = self._arm_and_mode(m)
        if ok["status"] != "success":
            return ok
        to = self._takeoff_ramp_to(takeoff_m)
        if to["status"] != "success":
            return to
        hold_alt = m in ("STABILIZE", "ACRO")
        return self._relative_rc_integrated(direction, meters, speed_mps, hold_alt, timeout_scale=2.5)

    def turn_angle(self, mode: str, angle_deg: float, yaw_rate_deg_s: float = 30.0, takeoff_m: float = 5.0) -> Dict[str, Any]:
        m = mode.upper()
        ok = self._arm_and_mode(m)
        if ok["status"] != "success":
            return ok
        if m == "GUIDED":
            self._guided_takeoff(takeoff_m)
            return self._guided_turn_angle(angle_deg, yaw_rate_deg_s)
        to = self._takeoff_ramp_to(takeoff_m)
        if to["status"] != "success":
            return to
        return self._rc_turn_angle(angle_deg, yaw_rate_deg_s)

    def abort(self) -> Dict[str, Any]:
        try:
            self.rc.center_rc()
            self.rc.stop_rc_override()
            self.throttle.stop_throttle_override()
            res = self.mode.set_mode("LOITER")
            self._progress.update({"phase": "DONE"})
            return {"status": "success", "message": "Aborted to LOITER", "mode_result": res}
        except Exception as e:
            return {"status": "error", "message": f"Abort failed: {e}"}

    # -------- Mission planner (queue) --------
    def _execute_action(self, plan_mode: str, takeoff_m: float, action: Dict[str, Any]) -> Dict[str, Any]:
        kind = action.get("kind", "").lower()
        if kind == "forward":
            dist = float(action.get("distance_m", 5.0))
            speed = float(action.get("speed_mps", 1.5))
            return self.go_forward(plan_mode, dist, takeoff_m, speed)
        if kind == "backward":
            dist = float(action.get("distance_m", 5.0))
            speed = float(action.get("speed_mps", 1.5))
            return self.go_backward(plan_mode, dist, takeoff_m, speed)
        if kind == "relative":
            direction = action.get("dir", "north")
            meters = float(action.get("meters", 5.0))
            speed = float(action.get("speed_mps", 1.0))
            return self.go_relative(plan_mode, direction, meters, takeoff_m, speed)
        if kind == "turn":
            angle = float(action.get("angle_deg", 90.0))
            rate = float(action.get("yaw_rate_deg_s", 30.0))
            return self.turn_angle(plan_mode, angle, rate, takeoff_m)
        if kind == "wait":
            secs = float(action.get("seconds", 2.0))
            self._progress.update({"phase": "RUN", "dir": None})
            t0 = time.time()
            while time.time() - t0 < secs:
                if self._mission_stop_flag.is_set():
                    return {"status": "warning", "message": "Wait interrupted"}
                if self._mission_pause_flag.is_set():
                    time.sleep(0.1)
                    continue
                time.sleep(0.05)
            return {"status": "success", "message": f"Waited {secs:.1f}s"}
        if kind == "abort":
            return self.abort()
        return {"status": "error", "message": f"Unknown action kind: {kind}"}

    def _mission_worker(self, plan_mode: str, takeoff_m: float):
        self._mission_state = "RUNNING"
        self._progress.update({"phase": "RUN"})
        try:
            for idx in range(self._mission_index, len(self._mission_plan)):
                with self._mission_lock:
                    if self._mission_stop_flag.is_set():
                        self._mission_state = "STOPPED"
                        return
                    while self._mission_pause_flag.is_set():
                        self._mission_state = "PAUSED"
                        time.sleep(0.1)
                        if self._mission_stop_flag.is_set():
                            self._mission_state = "STOPPED"
                            return
                        # keep updating height/speed during pause
                        h = self._get_current_height() or 0.0
                        spd = self._get_groundspeed() or 0.0
                        self._progress.update({"height_m": h, "height_src": self._height_source, "speed_mps": spd})

                    self._mission_state = "RUNNING"
                    self._mission_index = idx
                    action = self._mission_plan[idx]
                # Update progress for current action
                self._progress.update({"phase": action.get("kind", "RUN").upper()[:10], "dir": action.get("dir", None)})
                # Execute action
                res = self._execute_action(plan_mode, takeoff_m, action)
                # Record result
                with self._mission_lock:
                    self._mission_completed.append({"index": idx, "action": action, "result": res})
                if res.get("status") == "error":
                    self._mission_state = "ERROR"
                    self._last_error = res.get("message")
                    break
                if self._mission_stop_flag.is_set():
                    self._mission_state = "STOPPED"
                    break
            else:
                self._mission_state = "DONE"
        except Exception as e:
            self._mission_state = "ERROR"
            self._last_error = str(e)
        finally:
            self._progress.update({"phase": "DONE"})
            # Center RC for safety
            try:
                self.rc.center_rc()
            except Exception:
                pass

    # -------- Status --------
    def status(self) -> Dict[str, Any]:
        if not self.connector.is_connected():
            self._progress.update({
                "phase": "DISCONNECTED",
                "dir": None,
                "target_m": 0.0,
                "traveled_m": 0.0,
                "speed_mps": 0.0,
                "height_m": None,
                "height_src": "DISCONNECTED"
            })
            return {
                "active": False,
                "hover_pwm": self._hover_pwm,
                "progress": dict(self._progress),
                "mission": {
                    "state": self._mission_state,
                    "index": self._mission_index,
                    "plan_count": len(self._mission_plan),
                    "completed_count": len(self._mission_completed),
                    "current_action": None if self._mission_index >= len(self._mission_plan) else self._mission_plan[self._mission_index],
                    "completed": list(self._mission_completed),
                },
                "last_error": None,
                "last_result": self._last_result,
            }

        h = self._get_current_height()
        spd = self._get_groundspeed() or 0.0
        self._progress.update({"height_m": h if h is not None else 0.0, "height_src": self._height_source, "speed_mps": spd})
        return {
            "active": self._active,
            "hover_pwm": self._hover_pwm,
            "progress": dict(self._progress),
            "mission": {
                "state": self._mission_state,
                "index": self._mission_index,
                "plan_count": len(self._mission_plan),
                "completed_count": len(self._mission_completed),
                "current_action": None if self._mission_index >= len(self._mission_plan) else self._mission_plan[self._mission_index],
                "completed": list(self._mission_completed),
            },
            "last_error": self._last_error,
            "last_result": self._last_result,
        }

    # -------- Inline FastAPI --------
    def build_router(self) -> "APIRouter":
        if not FASTAPI_AVAILABLE:
            raise RuntimeError("fastapi is not installed; cannot build router")

        router = APIRouter(prefix="/mission5", tags=["Common 5m Mission"])

        # Existing request models
        class RunRequest(BaseModel):
            mode: str = Field("STABILIZE", description="STABILIZE|ACRO|LOITER|GUIDED")
            takeoff_m: float = 5.0
            distance_m: float = 5.0
            speed_mps: float = 1.5

        class MoveRequest(BaseModel):
            mode: str = Field("STABILIZE", description="STABILIZE|ACRO|LOITER|GUIDED")
            distance_m: float = 5.0
            takeoff_m: float = 5.0
            speed_mps: float = 1.5

        class TurnRequest(BaseModel):
            mode: str = Field("STABILIZE", description="STABILIZE|ACRO|LOITER|GUIDED")
            angle_deg: float = Field(..., description="Relative yaw +CW / -CCW")
            yaw_rate_deg_s: float = 30.0
            takeoff_m: float = 5.0

        class RelativeReq(BaseModel):
            mode: str = Field("GUIDED", description="GUIDED exact offset, STABILIZE/ACRO emulate")
            dir: str = Field(..., description="north|east|south|west")
            meters: float = 5.0
            takeoff_m: float = 5.0
            speed_mps: float = 1.0

        # Mission planner models
        class Action(BaseModel):
            kind: str = Field(..., description="forward|backward|relative|turn|wait|abort")
            distance_m: Optional[float] = None
            speed_mps: Optional[float] = None
            dir: Optional[str] = Field(None, description="north|east|south|west for relative")
            meters: Optional[float] = None
            angle_deg: Optional[float] = None
            yaw_rate_deg_s: Optional[float] = 30.0
            seconds: Optional[float] = None

        class PlanRequest(BaseModel):
            mode: str = Field("STABILIZE", description="Mode used for the plan where applicable")
            takeoff_m: float = 5.0
            actions: List[Action] = Field(default_factory=list)

        @router.post("/run")
        async def run(req: RunRequest):
            res = self.run_mission(req.mode, req.takeoff_m, req.distance_m, req.speed_mps)
            if res.get("status") == "error":
                raise HTTPException(status_code=400, detail=res.get("message", "Mission failed"))
            return res

        @router.post("/forward")
        async def forward(req: MoveRequest):
            res = self.go_forward(req.mode, req.distance_m, req.takeoff_m, req.speed_mps)
            if res.get("status") not in ("success", "warning"):
                raise HTTPException(status_code=400, detail=res.get("message", "Forward failed"))
            return res

        @router.post("/backward")
        async def backward(req: MoveRequest):
            res = self.go_backward(req.mode, req.distance_m, req.takeoff_m, req.speed_mps)
            if res.get("status") not in ("success", "warning"):
                raise HTTPException(status_code=400, detail=res.get("message", "Backward failed"))
            return res

        @router.post("/turn")
        async def turn(req: TurnRequest):
            res = self.turn_angle(req.mode, req.angle_deg, req.yaw_rate_deg_s, req.takeoff_m)
            if res.get("status") != "success":
                raise HTTPException(status_code=400, detail=res.get("message", "Turn failed"))
            return res

        @router.post("/relative")
        async def relative(req: RelativeReq):
            res = self.go_relative(req.mode, req.dir, req.meters, req.takeoff_m, req.speed_mps)
            if res.get("status") not in ("success", "warning"):
                raise HTTPException(status_code=400, detail=res.get("message", "Relative move failed"))
            return res

        @router.post("/abort")
        async def abort():
            return self.abort()

        @router.get("/status")
        async def get_status():
            return self.status()

        # -------- Mission planner endpoints --------
        @router.post("/plan/set")
        async def plan_set(req: PlanRequest):
            with self._mission_lock:
                if self._mission_state == "RUNNING":
                    raise HTTPException(status_code=409, detail="Mission is running; stop it before setting a new plan")
                self._mission_plan = [a.dict() for a in req.actions]
                self._mission_index = 0
                self._mission_completed.clear()
                self._mission_state = "IDLE"
                self._plan_mode = req.mode
                self._plan_takeoff = req.takeoff_m
            return {"status": "success", "plan_count": len(self._mission_plan), "mode": req.mode, "takeoff_m": req.takeoff_m}

        @router.get("/plan")
        async def plan_get():
            with self._mission_lock:
                return {
                    "mode": getattr(self, "_plan_mode", "STABILIZE"),
                    "takeoff_m": getattr(self, "_plan_takeoff", 5.0),
                    "actions": list(self._mission_plan),
                    "state": self._mission_state,
                    "index": self._mission_index,
                    "completed": list(self._mission_completed),
                }

        @router.post("/plan/add")
        async def plan_add(action: Action):
            with self._mission_lock:
                if self._mission_state == "RUNNING":
                    raise HTTPException(status_code=409, detail="Mission is running; stop it before editing the plan")
                self._mission_plan.append(action.dict())
            return {"status": "success", "plan_count": len(self._mission_plan)}

        @router.delete("/plan/clear")
        async def plan_clear():
            with self._mission_lock:
                if self._mission_state == "RUNNING":
                    raise HTTPException(status_code=409, detail="Mission is running; stop it before clearing the plan")
                self._mission_plan.clear()
                self._mission_completed.clear()
                self._mission_index = 0
                self._mission_state = "IDLE"
            return {"status": "success"}

        @router.post("/plan/start")
        async def plan_start(background_tasks: BackgroundTasks):
            with self._mission_lock:
                if not self._mission_plan:
                    raise HTTPException(status_code=400, detail="No plan set")
                if self._mission_state == "RUNNING":
                    return {"status": "success", "message": "Mission already running"}
                self._mission_stop_flag.clear()
                self._mission_pause_flag.clear()
                self._mission_state = "RUNNING"
                mode = getattr(self, "_plan_mode", "STABILIZE")
                tk = getattr(self, "_plan_takeoff", 5.0)

            # Launch worker after response (non-blocking)
            def launch():
                self._mission_worker(mode, tk)

            background_tasks.add_task(launch)
            self._progress.update({"phase": "RUN"})
            return {"status": "success", "message": "Mission started"}

        @router.post("/plan/stop")
        async def plan_stop():
            with self._mission_lock:
                if self._mission_state != "RUNNING" and self._mission_state != "PAUSED":
                    return {"status": "success", "message": f"Mission not running ({self._mission_state})"}
                self._mission_stop_flag.set()
                self._mission_pause_flag.clear()
                self._mission_state = "STOPPED"
            try:
                self.abort()
            except Exception:
                pass
            self._progress.update({"phase": "STOPPED"})
            return {"status": "success", "message": "Mission stop requested"}

        @router.post("/plan/pause")
        async def plan_pause():
            with self._mission_lock:
                if self._mission_state != "RUNNING":
                    raise HTTPException(status_code=400, detail=f"Mission not running ({self._mission_state})")
                self._mission_pause_flag.set()
                self._mission_state = "PAUSED"
            self._progress.update({"phase": "PAUSED"})
            return {"status": "success", "message": "Mission paused"}

        @router.post("/plan/resume")
        async def plan_resume():
            with self._mission_lock:
                if self._mission_state != "PAUSED":
                    raise HTTPException(status_code=400, detail=f"Mission not paused ({self._mission_state})")
                self._mission_pause_flag.clear()
                self._mission_state = "RUNNING"
            self._progress.update({"phase": "RUN"})
            return {"status": "success", "message": "Mission resumed"}

        return router
