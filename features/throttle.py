"""
Throttle Control Module (with inline FastAPI endpoints)

- Safety limits, rate limiting, smooth ramping
- Inline FastAPI router exposes throttle endpoints
"""

import time
import threading
from typing import Dict, Any, Optional
from pymavlink import mavutil
from connect import DroneConnector

# Optional FastAPI
try:
    from fastapi import APIRouter, HTTPException
    from pydantic import BaseModel
    FASTAPI_AVAILABLE = True
except Exception:
    FASTAPI_AVAILABLE = False


class ThrottleController:
    def __init__(self, connector: DroneConnector):
        self.connector = connector
        self.current_throttle = 1000  # Start at minimum
        self.target_throttle = 1000
        self.min_throttle = 1000
        self.max_throttle = 2000
        self.max_change_rate = 100  # Maximum change per command
        self.auto_ramp_enabled = True  # Enable automatic ramping
        self.ramp_step = 50  # Steps for automatic ramping
        self.ramp_delay = 0.20  # Delay between ramp steps (seconds)
        self.ramping_active = False
        self.ramp_thread = None

    # ---------------- Core API ----------------
    def set_throttle(self, throttle: int, auto_ramp: Optional[bool] = None) -> Dict[str, Any]:
        """Set throttle with safety checks and optional auto-ramping"""
        if auto_ramp is None:
            auto_ramp = self.auto_ramp_enabled

        if not (self.min_throttle <= throttle <= self.max_throttle):
            return {"status": "error", "message": f"❌ Invalid throttle range: {throttle}", "details": f"Must be {self.min_throttle}-{self.max_throttle}"}

        if not self.connector.is_connected():
            return {"status": "error", "message": "❌ Not connected to drone", "details": "Cannot set throttle without connection"}

        throttle_change = abs(throttle - self.current_throttle)

        if throttle_change <= self.max_change_rate:
            return self._set_throttle_immediate(throttle)
        elif auto_ramp:
            return self._set_throttle_ramped(throttle)
        else:
            return {
                "status": "error",
                "message": f"❌ Invalid throttle value: {throttle}",
                "details": f"Change {throttle_change} exceeds safe limit {self.max_change_rate}",
                "recommendations": [
                    "Make gradual changes",
                    f"Current: {self.current_throttle}",
                    f"Max safe change: {self.max_change_rate}",
                    "Or enable auto-ramp"
                ]
            }

    def _set_throttle_immediate(self, throttle: int) -> Dict[str, Any]:
        """Set throttle immediately (within safe rate)"""
        try:
            connection = self.connector.get_connection()
            connection.mav.rc_channels_override_send(
                connection.target_system, connection.target_component,
                0, 0, throttle, 0, 0, 0, 0, 0
            )
            prev = self.current_throttle
            self.current_throttle = throttle
            self.target_throttle = throttle

            return {
                "status": "success",
                "message": f"✅ Throttle set to {throttle}",
                "details": f"Change: {abs(throttle - prev)} (within limit)",
                "current_throttle": throttle,
                "change_applied": "immediate"
            }
        except Exception as e:
            return {"status": "error", "message": "❌ Failed to set throttle", "details": str(e)}

    def _set_throttle_ramped(self, target_throttle: int) -> Dict[str, Any]:
        """Set throttle with automatic ramping"""
        self.ramping_active = False
        if self.ramp_thread and self.ramp_thread.is_alive():
            self.ramp_thread.join(timeout=1.0)

        self.target_throttle = target_throttle
        self.ramping_active = True
        self.ramp_thread = threading.Thread(target=self._ramp_worker, daemon=True)
        self.ramp_thread.start()

        total_change = abs(target_throttle - self.current_throttle)
        estimated_time = (total_change / self.ramp_step) * self.ramp_delay

        return {
            "status": "success",
            "message": f"✅ Throttle ramping to {target_throttle}",
            "details": f"Ramping from {self.current_throttle} to {target_throttle}",
            "current_throttle": self.current_throttle,
            "target_throttle": target_throttle,
            "change_applied": "ramping",
            "estimated_time": f"{estimated_time:.1f}s",
            "ramp_steps": int(total_change / self.ramp_step)
        }

    def _ramp_worker(self):
        """Background worker for throttle ramping"""
        while self.ramping_active and self.current_throttle != self.target_throttle:
            if not self.connector.is_connected():
                print("⚠️ Connection lost during throttle ramp")
                break

            remaining = self.target_throttle - self.current_throttle
            if abs(remaining) <= self.ramp_step:
                next_throttle = self.target_throttle
                self.ramping_active = False
            else:
                next_throttle = self.current_throttle + (self.ramp_step if remaining > 0 else -self.ramp_step)

            try:
                connection = self.connector.get_connection()
                connection.mav.rc_channels_override_send(
                    connection.target_system, connection.target_component,
                    0, 0, next_throttle, 0, 0, 0, 0, 0
                )
                self.current_throttle = next_throttle
                print(f"🎚️ Throttle ramped to {next_throttle}")
            except Exception as e:
                print(f"❌ Error during throttle ramp: {e}")
                break

            time.sleep(self.ramp_delay)

        print(f"✅ Throttle ramp completed: {self.current_throttle}")

    def get_throttle_status(self) -> Dict[str, Any]:
        """Get current throttle status"""
        return {
            "current_throttle": self.current_throttle,
            "target_throttle": self.target_throttle,
            "ramping_active": self.ramping_active,
            "auto_ramp_enabled": self.auto_ramp_enabled,
            "throttle_range": {"min": self.min_throttle, "max": self.max_throttle},
            "safety_limits": {"max_change_rate": self.max_change_rate, "ramp_step": self.ramp_step, "ramp_delay": self.ramp_delay}
        }

    def emergency_throttle_cut(self) -> Dict[str, Any]:
        """Emergency throttle cut to minimum"""
        self.ramping_active = False
        self.target_throttle = self.min_throttle
        return self._set_throttle_immediate(self.min_throttle)

    def configure_throttle(self, config: Dict[str, Any]) -> Dict[str, Any]:
        """Configure throttle controller settings"""
        try:
            if "max_change_rate" in config:
                self.max_change_rate = max(10, min(500, int(config["max_change_rate"])))
            if "auto_ramp_enabled" in config:
                self.auto_ramp_enabled = bool(config["auto_ramp_enabled"])
            if "ramp_step" in config:
                self.ramp_step = max(10, min(200, int(config["ramp_step"])))
            if "ramp_delay" in config:
                self.ramp_delay = max(0.1, min(2.0, float(config["ramp_delay"])))
            return {
                "status": "success",
                "message": "✅ Throttle configuration updated",
                "details": "New settings applied",
                "current_config": {
                    "max_change_rate": self.max_change_rate,
                    "auto_ramp_enabled": self.auto_ramp_enabled,
                    "ramp_step": self.ramp_step,
                    "ramp_delay": self.ramp_delay
                }
            }
        except Exception as e:
            return {"status": "error", "message": "❌ Configuration failed", "details": str(e)}

    def stop_throttle_override(self):
        """Stop throttle override and ramping"""
        self.ramping_active = False
        if self.ramp_thread and self.ramp_thread.is_alive():
            self.ramp_thread.join(timeout=1.0)
        try:
            if self.connector.is_connected():
                connection = self.connector.get_connection()
                connection.mav.rc_channels_override_send(
                    connection.target_system, connection.target_component,
                    65535, 65535, 65535, 65535, 65535, 65535, 65535, 65535
                )
        except Exception as e:
            print(f"Error releasing throttle override: {e}")


    # ---------------- Inline FastAPI endpoints ----------------
    def build_router(self) -> "APIRouter":
        """
        Returns an APIRouter bound to this instance under /throttle:
          POST /throttle/set            -> set_throttle
          POST /throttle/cut            -> emergency_throttle_cut
          POST /throttle/stop_override  -> stop_throttle_override
          GET  /throttle/status         -> get_throttle_status
          POST /throttle/config         -> configure_throttle
        """
        if not FASTAPI_AVAILABLE:
            raise RuntimeError("fastapi is not installed; cannot build router")

        router = APIRouter(prefix="/throttle", tags=["Throttle"])

        class SetThrottleRequest(BaseModel):
            throttle: int
            auto_ramp: Optional[bool] = None

        class ThrottleConfigRequest(BaseModel):
            max_change_rate: Optional[int] = None
            auto_ramp_enabled: Optional[bool] = None
            ramp_step: Optional[int] = None
            ramp_delay: Optional[float] = None

        @router.post("/set")
        async def throttle_set(req: SetThrottleRequest):
            result = self.set_throttle(req.throttle, req.auto_ramp)
            if result.get("status") != "success":
                raise HTTPException(status_code=400, detail=result.get("message", "Set throttle failed"))
            return result

        @router.post("/cut")
        async def throttle_cut():
            result = self.emergency_throttle_cut()
            if result.get("status") != "success":
                raise HTTPException(status_code=400, detail=result.get("message", "Throttle cut failed"))
            return result

        @router.post("/stop_override")
        async def throttle_stop_override():
            self.stop_throttle_override()
            return {"status": "success", "message": "Throttle override released"}

        @router.get("/status")
        async def throttle_status():
            return self.get_throttle_status()

        @router.post("/config")
        async def throttle_config(req: ThrottleConfigRequest):
            result = self.configure_throttle({k: v for k, v in req.dict().items() if v is not None})
            if result.get("status") != "success":
                raise HTTPException(status_code=400, detail=result.get("message", "Config update failed"))
            return result

        return router
