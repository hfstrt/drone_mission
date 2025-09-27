"""
RC Control Module (with inline FastAPI endpoints)

- Safety limits, per-axis rate limiting, smooth ramping
- Inline FastAPI router exposes roll/pitch/yaw endpoints
- Uses RC_CHANNELS_OVERRIDE (Ch1=roll, Ch2=pitch, Ch4=yaw; 1000..2000, 1500 center)
- Added: move_forward, move_backward, turn_angle + endpoints
"""

import time
import math
import threading
from typing import Dict, Any, Optional, Tuple

from pymavlink import mavutil
from connect import DroneConnector  # same connector as ThrottleController

# Optional FastAPI
try:
    from fastapi import APIRouter, HTTPException
    from pydantic import BaseModel, Field
    FASTAPI_AVAILABLE = True
except Exception:
    FASTAPI_AVAILABLE = False


class RCController:
    def __init__(self, connector: DroneConnector):
        self.connector = connector

        # Current and target PWM values for roll/pitch/yaw
        self.current_pwm = {"roll": 1500, "pitch": 1500, "yaw": 1500}
        self.target_pwm = {"roll": 1500, "pitch": 1500, "yaw": 1500}

        # Limits and safety
        self.min_pwm = 1000
        self.max_pwm = 2000
        self.center_pwm = 1500

        # Maximum allowed change per command (per-axis, in PWM units)
        self.max_change_rate = 100

        # Automatic ramping
        self.auto_ramp_enabled = True
        self.ramp_step = 50
        self.ramp_delay = 0.20  # seconds

        # Ramp worker
        self._ramping_active = False
        self._ramp_thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()

    # ------------- Helpers -------------
    def _clamp_pwm(self, v: int) -> int:
        return max(self.min_pwm, min(self.max_pwm, int(v)))

    def _norm_to_pwm(self, v: float) -> int:
        # v in [-1..1] => PWM in [1000..2000], 0 => 1500
        return self._clamp_pwm(int(self.center_pwm + (v * 500)))

    def _send_override(self, roll_pwm: int, pitch_pwm: int, yaw_pwm: int):
        """Send RC override for R/P/Y; throttle and others unchanged."""
        if not self.connector.is_connected():
            raise RuntimeError("Not connected")
        master = self.connector.get_connection()
        # ch1=roll, ch2=pitch, ch3=throttle, ch4=yaw; 0 means 'do not change' for channels we are not touching
        master.mav.rc_channels_override_send(
            master.target_system, master.target_component,
            roll_pwm, pitch_pwm, 0, yaw_pwm, 0, 0, 0, 0
        )

    # --- NEW: state/query helpers for motion ---
    def _get_gps(self, timeout: float = 0.5) -> Optional[Tuple[float, float]]:
        """Return (lat, lon) in degrees from GLOBAL_POSITION_INT."""
        if not self.connector.is_connected():
            return None
        m = self.connector.get_connection().recv_match(
            type=["GLOBAL_POSITION_INT"], blocking=True, timeout=timeout
        )
        if not m:
            return None
        return float(m.lat) / 1e7, float(m.lon) / 1e7

    def _get_yaw_rad(self, timeout: float = 0.5) -> Optional[float]:
        """Return yaw (rad) from ATTITUDE."""
        if not self.connector.is_connected():
            return None
        m = self.connector.get_connection().recv_match(
            type=["ATTITUDE"], blocking=True, timeout=timeout
        )
        return None if not m else float(m.yaw)

    @staticmethod
    def _meters_per_deg(lat_deg: float) -> Tuple[float, float]:
        """Approx local meters per degree lat/lon near latitude."""
        lat = math.radians(lat_deg)
        m_per_deg_lat = 111132.92 - 559.82 * math.cos(2 * lat) + 1.175 * math.cos(4 * lat)
        m_per_deg_lon = 111412.84 * math.cos(lat) - 93.5 * math.cos(3 * lat)
        return m_per_deg_lat, m_per_deg_lon

    @staticmethod
    def _body_dx(lat0, lon0, lat1, lon1, yaw0) -> float:
        """Forward distance in meters along body-X from (lat0,lon0) to (lat1,lon1)."""
        m_lat, m_lon = RCController._meters_per_deg(lat0)
        dn = (lat1 - lat0) * m_lat
        de = (lon1 - lon0) * m_lon
        return math.cos(yaw0) * dn + math.sin(yaw0) * de

    # ------------- Core API -------------
    def set_rc(self, roll: float, pitch: float, yaw: float, *, auto_ramp: Optional[bool] = None, is_pwm: bool = False) -> Dict[str, Any]:
        """
        Set roll/pitch/yaw.
        - If is_pwm=False (default): inputs in [-1..1] mapped to PWM.
        - If is_pwm=True: inputs are direct 1000..2000 PWM.
        """
        if not self.connector.is_connected():
            return {"status": "error", "message": "❌ Not connected to drone", "details": "Cannot set RC without connection"}

        try:
            # Convert inputs to target PWM
            if is_pwm:
                tgt = {
                    "roll": self._clamp_pwm(int(roll)),
                    "pitch": self._clamp_pwm(int(pitch)),
                    "yaw": self._clamp_pwm(int(yaw)),
                }
            else:
                tgt = {
                    "roll": self._norm_to_pwm(float(roll)),
                    "pitch": self._norm_to_pwm(float(pitch)),
                    "yaw": self._norm_to_pwm(float(yaw)),
                }

            with self._lock:
                # Compute per-axis deltas
                deltas = {k: abs(tgt[k] - self.current_pwm[k]) for k in ("roll", "pitch", "yaw")}
                if auto_ramp is None:
                    auto_ramp = self.auto_ramp_enabled

                # If all within limit, send immediately
                if all(d <= self.max_change_rate for d in deltas.values()):
                    self._set_rc_immediate_internal(tgt)
                    return {
                        "status": "success",
                        "message": "✅ RC set (immediate)",
                        "details": {"deltas": deltas},
                        "current_pwm": dict(self.current_pwm),
                        "change_applied": "immediate",
                    }

                # Else ramp if allowed
                if auto_ramp:
                    return self._set_rc_ramped_internal(tgt, deltas)

                # Else reject as unsafe jump
                return {
                    "status": "error",
                    "message": "❌ Unsafe RC change requested",
                    "details": {
                        "deltas": deltas,
                        "max_change_rate": self.max_change_rate,
                    },
                    "recommendations": [
                        "Enable auto_ramp or make smaller changes",
                        f"Current PWM: {self.current_pwm}",
                    ],
                }
        except Exception as e:
            return {"status": "error", "message": "❌ Failed to set RC", "details": str(e)}

    def _set_rc_immediate_internal(self, tgt_pwm: Dict[str, int]):
        self._send_override(tgt_pwm["roll"], tgt_pwm["pitch"], tgt_pwm["yaw"])
        self.current_pwm.update(tgt_pwm)
        self.target_pwm.update(tgt_pwm)

    def _set_rc_ramped_internal(self, tgt_pwm: Dict[str, int], deltas: Dict[str, int]) -> Dict[str, Any]:
        # Stop existing ramp
        self._ramping_active = False
        if self._ramp_thread and self._ramp_thread.is_alive():
            self._ramp_thread.join(timeout=1.0)

        self.target_pwm.update(tgt_pwm)
        self._ramping_active = True
        self._ramp_thread = threading.Thread(target=self._ramp_worker, daemon=True)
        self._ramp_thread.start()

        # Rough estimate (max over axes)
        max_delta = max(deltas.values())
        est_steps = max_delta // self.ramp_step if self.ramp_step > 0 else 0
        estimated_time = est_steps * self.ramp_delay

        return {
            "status": "success",
            "message": "✅ RC ramping started",
            "details": {"from": dict(self.current_pwm), "to": dict(self.target_pwm)},
            "change_applied": "ramping",
            "estimated_time": f"{estimated_time:.1f}s",
            "ramp_step": self.ramp_step,
            "ramp_delay": self.ramp_delay,
        }

    def _ramp_worker(self):
        try:
            while self._ramping_active:
                with self._lock:
                    done = True
                    next_pwm = {}
                    for axis in ("roll", "pitch", "yaw"):
                        cur = self.current_pwm[axis]
                        tgt = self.target_pwm[axis]
                        if cur == tgt:
                            next_pwm[axis] = cur
                            continue
                        done = False
                        step = self.ramp_step if tgt > cur else -self.ramp_step
                        # If within a step, snap to target
                        val = tgt if abs(tgt - cur) <= abs(step) else cur + step
                        next_pwm[axis] = self._clamp_pwm(val)

                if done:
                    break

                # Send and update
                try:
                    self._send_override(next_pwm["roll"], next_pwm["pitch"], next_pwm["yaw"])
                    with self._lock:
                        self.current_pwm.update(next_pwm)
                    print(f"🎛️ RC ramped to {next_pwm}")
                except Exception as e:
                    print(f"❌ RC ramp error: {e}")
                    break

                time.sleep(self.ramp_delay)
        finally:
            self._ramping_active = False
            print(f"✅ RC ramp completed: {self.current_pwm}")

    def center_rc(self) -> Dict[str, Any]:
        """Center roll, pitch, yaw to 1500."""
        try:
            tgt = {"roll": self.center_pwm, "pitch": self.center_pwm, "yaw": self.center_pwm}
            with self._lock:
                self._set_rc_immediate_internal(tgt)
            return {"status": "success", "message": "✅ RC centered", "current_pwm": dict(self.current_pwm)}
        except Exception as e:
            return {"status": "error", "message": "❌ Failed to center RC", "details": str(e)}

    def stop_rc_override(self) -> Dict[str, Any]:
        """Release RC override for all 8 channels."""
        self._ramping_active = False
        if self._ramp_thread and self._ramp_thread.is_alive():
            self._ramp_thread.join(timeout=1.0)
        try:
            if self.connector.is_connected():
                master = self.connector.get_connection()
                master.mav.rc_channels_override_send(
                    master.target_system, master.target_component,
                    65535, 65535, 65535, 65535, 65535, 65535, 65535, 65535
                )
            return {"status": "success", "message": "RC override released"}
        except Exception as e:
            return {"status": "error", "message": "❌ Failed to release RC override", "details": str(e)}

    def get_rc_status(self) -> Dict[str, Any]:
        with self._lock:
            cur = dict(self.current_pwm)
            tgt = dict(self.target_pwm)
            norm = {k: round((cur[k] - self.center_pwm) / 500.0, 3) for k in cur}  # back to [-1..1]
            return {
                "current_pwm": cur,
                "current_normalized": norm,
                "target_pwm": tgt,
                "ramping_active": self._ramping_active,
                "throttle_note": "This class controls only roll/pitch/yaw; use ThrottleController for throttle.",
            }

    def configure_rc(self, config: Dict[str, Any]) -> Dict[str, Any]:
        try:
            if "max_change_rate" in config:
                self.max_change_rate = max(10, min(500, int(config["max_change_rate"])))
            if "auto_ramp_enabled" in config:
                self.auto_ramp_enabled = bool(config["auto_ramp_enabled"])
            if "ramp_step" in config:
                self.ramp_step = max(10, min(200, int(config["ramp_step"])))
            if "ramp_delay" in config:
                self.ramp_delay = max(0.05, min(2.0, float(config["ramp_delay"])))
            return {
                "status": "success",
                "message": "✅ RC configuration updated",
                "current_config": {
                    "max_change_rate": self.max_change_rate,
                    "auto_ramp_enabled": self.auto_ramp_enabled,
                    "ramp_step": self.ramp_step,
                    "ramp_delay": self.ramp_delay,
                },
            }
        except Exception as e:
            return {"status": "error", "message": "❌ RC configuration failed", "details": str(e)}

    # -------- NEW: distance moves and angle turn --------
    def move_forward(self, distance_m: float, pitch_norm: float = -0.20, timeout: float = 15.0) -> Dict[str, Any]:
        """Move forward by distance_m meters using pitch override and GPS feedback."""
        if not self.connector.is_connected():
            return {"status": "error", "message": "Not connected"}
        origin = self._get_gps()
        yaw0 = self._get_yaw_rad()
        if not origin or yaw0 is None:
            return {"status": "error", "message": "GPS/ATT unavailable"}
        lat0, lon0 = origin

        r = self.set_rc(0.0, pitch_norm, 0.0, auto_ramp=True, is_pwm=False)
        if r.get("status") != "success":
            return r

        start = time.time()
        traveled = 0.0
        while time.time() - start < timeout:
            pos = self._get_gps()
            if pos:
                traveled = self._body_dx(lat0, lon0, pos[0], pos[1], yaw0)
                if traveled >= distance_m:
                    break
            time.sleep(0.2)

        self.center_rc()
        return {
            "status": "success" if traveled >= 0.9 * distance_m else "warning",
            "message": f"Forward ~{traveled:.2f} m",
            "distance": round(traveled, 2),
        }

    def move_backward(self, distance_m: float, pitch_norm: float = +0.20, timeout: float = 15.0) -> Dict[str, Any]:
        """Move backward by distance_m meters using positive pitch and GPS feedback."""
        if not self.connector.is_connected():
            return {"status": "error", "message": "Not connected"}
        origin = self._get_gps()
        yaw0 = self._get_yaw_rad()
        if not origin or yaw0 is None:
            return {"status": "error", "message": "GPS/ATT unavailable"}
        lat0, lon0 = origin

        r = self.set_rc(0.0, pitch_norm, 0.0, auto_ramp=True, is_pwm=False)
        if r.get("status") != "success":
            return r

        start = time.time()
        traveled = 0.0
        while time.time() - start < timeout:
            pos = self._get_gps()
            if pos:
                dx = self._body_dx(lat0, lon0, pos[0], pos[1], yaw0)
                traveled = max(traveled, -dx)  # backward is negative body-x
                if traveled >= distance_m:
                    break
            time.sleep(0.2)

        self.center_rc()
        return {
            "status": "success" if traveled >= 0.9 * distance_m else "warning",
            "message": f"Backward ~{traveled:.2f} m",
            "distance": round(traveled, 2),
        }

    def turn_angle(self, angle_deg: float, method: str = "rc", yaw_rate_deg_s: float = 30.0, timeout_scale: float = 2.0) -> Dict[str, Any]:
        """
        Turn by relative angle (deg).
        method="rc"      -> RC yaw override with ATTITUDE feedback (works in manual/poshold modes).
        method="guided"  -> MAV_CMD_CONDITION_YAW (use when vehicle is in GUIDED).
        """
        if not self.connector.is_connected():
            return {"status": "error", "message": "Not connected"}

        if method.lower() == "guided":
            try:
                m = self.connector.get_connection()
                direction = 1 if angle_deg >= 0 else -1
                m.mav.command_long_send(
                    m.target_system, m.target_component,
                    mavutil.mavlink.MAV_CMD_CONDITION_YAW, 0,
                    abs(float(angle_deg)),          # param1: angle
                    float(yaw_rate_deg_s),          # param2: deg/s
                    direction,                      # param3: 1 CW, -1 CCW
                    1,                              # param4: relative
                    0, 0, 0
                )
                # simple wait bounded by expected time
                time.sleep(abs(angle_deg) / max(5.0, yaw_rate_deg_s) + 1.0)
                return {"status": "success", "message": f"Turned ~{angle_deg} deg (guided)"}
            finally:
                self.center_rc()

        # RC-based yaw
        yaw0 = self._get_yaw_rad()
        if yaw0 is None:
            return {"status": "error", "message": "ATT yaw unavailable"}
        direction = 1 if angle_deg > 0 else -1
        yaw_norm = 0.25 * direction
        r = self.set_rc(0.0, 0.0, yaw_norm, auto_ramp=True, is_pwm=False)
        if r.get("status") != "success":
            return r

        start = time.time()
        target = abs(angle_deg)
        while time.time() - start < (target / max(5.0, yaw_rate_deg_s)) * timeout_scale + 5.0:
            y = self._get_yaw_rad()
            if y is not None:
                # shortest angular difference
                dy = abs((y - yaw0 + math.pi) % (2 * math.pi) - math.pi)
                if math.degrees(dy) >= target:
                    break
            time.sleep(0.05)

        self.center_rc()
        return {"status": "success", "message": f"Turned ~{angle_deg} deg (rc)"}

    # ------------- Inline FastAPI endpoints -------------
    def build_router(self) -> "APIRouter":
        """
        Returns an APIRouter bound to this instance under /rc:
          POST /rc/set           -> set_rc
          POST /rc/center        -> center_rc
          POST /rc/stop_override -> stop_rc_override
          GET  /rc/status        -> get_rc_status
          POST /rc/config        -> configure_rc
          POST /rc/forward       -> move_forward
          POST /rc/backward      -> move_backward
          POST /rc/turn          -> turn_angle
        """
        if not FASTAPI_AVAILABLE:
            raise RuntimeError("fastapi is not installed; cannot build router")

        router = APIRouter(prefix="/rc", tags=["RC"])

        class SetRCRequest(BaseModel):
            roll: float = Field(0.0, description="Roll: normalized [-1..1] or PWM if is_pwm=true")
            pitch: float = Field(0.0, description="Pitch: normalized [-1..1] or PWM if is_pwm=true")
            yaw: float = Field(0.0, description="Yaw: normalized [-1..1] or PWM if is_pwm=true")
            auto_ramp: Optional[bool] = Field(None, description="Override auto ramp behavior")
            is_pwm: Optional[bool] = Field(False, description="If true, inputs are raw PWM 1000..2000")

        class RCConfigRequest(BaseModel):
            max_change_rate: Optional[int] = None
            auto_ramp_enabled: Optional[bool] = None
            ramp_step: Optional[int] = None
            ramp_delay: Optional[float] = None

        # NEW request bodies
        class MoveRequest(BaseModel):
            distance_m: float = Field(5.0, description="Target translation in meters (approx)")
            pitch_norm: Optional[float] = Field(None, description="Normalized pitch [-1..1]; defaults used if None")
            timeout: float = 15.0

        class TurnRequest(BaseModel):
            angle_deg: float = Field(..., description="Relative yaw angle (+CW, -CCW)")
            method: str = Field("rc", description="rc | guided")
            yaw_rate_deg_s: float = 30.0
            timeout_scale: float = 2.0

        @router.post("/set")
        async def rc_set(req: SetRCRequest):
            result = self.set_rc(req.roll, req.pitch, req.yaw, auto_ramp=req.auto_ramp, is_pwm=req.is_pwm)
            if result.get("status") != "success":
                raise HTTPException(status_code=400, detail=result.get("message", "Set RC failed"))
            return result

        @router.post("/center")
        async def rc_center():
            result = self.center_rc()
            if result.get("status") != "success":
                raise HTTPException(status_code=400, detail=result.get("message", "RC center failed"))
            return result

        @router.post("/stop_override")
        async def rc_stop_override():
            return self.stop_rc_override()

        @router.get("/status")
        async def rc_status():
            return self.get_rc_status()

        @router.post("/config")
        async def rc_config(req: RCConfigRequest):
            result = self.configure_rc({k: v for k, v in req.dict().items() if v is not None})
            if result.get("status") != "success":
                raise HTTPException(status_code=400, detail=result.get("message", "Config update failed"))
            return result

        @router.post("/forward")
        async def rc_forward(req: MoveRequest):
            pitch = req.pitch_norm if req.pitch_norm is not None else -0.20
            result = self.move_forward(req.distance_m, pitch_norm=pitch, timeout=req.timeout)
            if result.get("status") not in ("success", "warning"):
                raise HTTPException(status_code=400, detail=result.get("message", "Forward failed"))
            return result

        @router.post("/backward")
        async def rc_backward(req: MoveRequest):
            pitch = req.pitch_norm if req.pitch_norm is not None else +0.20
            result = self.move_backward(req.distance_m, pitch_norm=pitch, timeout=req.timeout)
            if result.get("status") not in ("success", "warning"):
                raise HTTPException(status_code=400, detail=result.get("message", "Backward failed"))
            return result

        @router.post("/turn")
        async def rc_turn(req: TurnRequest):
            result = self.turn_angle(req.angle_deg, method=req.method, yaw_rate_deg_s=req.yaw_rate_deg_s, timeout_scale=req.timeout_scale)
            if result.get("status") != "success":
                raise HTTPException(status_code=400, detail=result.get("message", "Turn failed"))
            return result

        return router
