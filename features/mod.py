"""
Flight Mode Control Module - Simplified (with inline FastAPI endpoints)

- Minimal validation; FC handles safety
- Inline FastAPI router exposes endpoints from this file
"""

from pymavlink import mavutil
import time
from typing import Dict, Any, List, Optional
from connect import DroneConnector

# Optional FastAPI
try:
    from fastapi import APIRouter, HTTPException
    from pydantic import BaseModel
    FASTAPI_AVAILABLE = True
except Exception:
    FASTAPI_AVAILABLE = False


class ModeController:
    def __init__(self, connector: DroneConnector):
        self.connector = connector
        self.mode_history = []
        self.current_mode = "UNKNOWN"
        self.last_mode_change = 0.0
        self.mode_change_cooldown = 0.5  # Minimal cooldown

        # Comprehensive flight mode mapping for ArduPilot
        self.mode_map = {
            'STABILIZE': 0,
            'ACRO': 1,
            'ALT_HOLD': 2,
            'AUTO': 3,
            'GUIDED': 4,
            'LOITER': 5,
            'RTL': 6,
            'CIRCLE': 7,
            'LAND': 9,
            'DRIFT': 11,
            'SPORT': 13,
            'FLIP': 14,
            'AUTOTUNE': 15,
            'POSHOLD': 16,
            'BRAKE': 17,
            'THROW': 18,
            'AVOID_ADSB': 19,
            'GUIDED_NOGPS': 20,
            'SMART_RTL': 21,
            'FLOWHOLD': 22,
            'FOLLOW': 23,
            'ZIGZAG': 24,
            'SYSTEMID': 25,
            'AUTOROTATE': 26,
            'AUTO_RTL': 27
        }

        # Mode descriptions
        self.mode_descriptions = {
            'STABILIZE': 'Manual control with automatic self-leveling',
            'ACRO': 'Full manual control without stabilization',
            'ALT_HOLD': 'Maintains altitude automatically',
            'AUTO': 'Follows pre-programmed waypoint mission',
            'GUIDED': 'GPS guided flight via commands',
            'LOITER': 'Holds position using GPS',
            'RTL': 'Returns to launch point automatically',
            'CIRCLE': 'Flies in circles around a point',
            'LAND': 'Automatic landing',
            'DRIFT': 'Like STABILIZE with coordinated turns',
            'SPORT': 'High performance mode',
            'FLIP': 'Automated flip maneuvers',
            'AUTOTUNE': 'Automatic PID tuning',
            'POSHOLD': 'GPS position hold'
        }

    # ---------------- Public API ----------------
    def set_mode(self, mode_name: str) -> Dict[str, Any]:
        """Set flight mode with minimal validation - let FC handle safety"""
        mode_upper = mode_name.upper()

        if not self.connector.is_connected():
            return {"status": "error", "message": "❌ Not connected to drone", "details": "Cannot change flight mode without connection"}

        if time.time() - self.last_mode_change < self.mode_change_cooldown:
            return {"status": "error", "message": "❌ Mode change too frequent", "details": f"Wait {self.mode_change_cooldown}s between changes"}

        if mode_upper not in self.mode_map:
            return {"status": "error", "message": f"❌ Invalid flight mode: {mode_name}", "details": f"Available: {', '.join(list(self.mode_map.keys())[:10])}..."}

        connection = self.connector.get_connection()
        mode_id = self.mode_map[mode_upper]

        try:
            print(f"🎯 Changing to {mode_upper} mode (ID: {mode_id})")

            current_mode_info = self._get_current_mode(connection)
            if current_mode_info["mode"] == mode_upper:
                return {"status": "info", "message": f"ℹ️ Already in {mode_upper} mode", "current_mode": mode_upper}

            success = self._send_mode_command(mode_id, connection)
            if not success:
                return {"status": "error", "message": "❌ Failed to send mode command", "details": "Could not communicate with flight controller"}

            mode_change_result = self._verify_mode_change(mode_upper, connection, timeout=3.0)

            if mode_change_result["success"]:
                self._record_mode_change(current_mode_info["mode"], mode_upper, True)
                self.current_mode = mode_upper
                self.last_mode_change = time.time()

                return {
                    "status": "success",
                    "message": f"✅ Mode changed to {mode_upper}",
                    "details": f"Changed from {current_mode_info['mode']} to {mode_upper}",
                    "previous_mode": current_mode_info["mode"],
                    "current_mode": mode_upper,
                    "description": self.mode_descriptions.get(mode_upper, ""),
                    "change_time": mode_change_result.get("time_taken", 0)
                }
            else:
                self._record_mode_change(current_mode_info["mode"], mode_upper, False)
                self.last_mode_change = time.time()

                return {
                    "status": "error",
                    "message": f"❌ Failed to change to {mode_upper}",
                    "details": mode_change_result["reason"],
                    "current_mode": current_mode_info["mode"],
                    "recommendations": [
                        "Check flight controller status",
                        "Ensure required sensors/modes are available",
                        "Try again"
                    ]
                }

        except Exception as e:
            self._record_mode_change("UNKNOWN", mode_upper, False)
            return {"status": "error", "message": f"❌ Mode change failed", "details": f"Exception: {str(e)}"}

    def emergency_mode_switch(self, emergency_mode: str = 'RTL') -> Dict[str, Any]:
        """Emergency mode switch with no validation"""
        emergency_mode = emergency_mode.upper()

        if not self.connector.is_connected():
            return {"status": "error", "message": "❌ Not connected"}

        if emergency_mode not in self.mode_map:
            emergency_mode = 'RTL'

        try:
            connection = self.connector.get_connection()
            mode_id = self.mode_map[emergency_mode]

            print(f"🚨 EMERGENCY MODE SWITCH to {emergency_mode}")
            for _ in range(5):
                connection.mav.set_mode_send(
                    connection.target_system,
                    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                    mode_id
                )
                time.sleep(0.1)

            return {"status": "success", "message": f"🚨 Emergency mode switch to {emergency_mode}", "emergency_mode": emergency_mode}
        except Exception as e:
            return {"status": "error", "message": "❌ Emergency switch failed", "details": str(e)}

    def force_mode_change(self, mode_name: str) -> Dict[str, Any]:
        """Force mode change without any validation"""
        mode_upper = mode_name.upper()

        if not self.connector.is_connected():
            return {"status": "error", "message": "❌ Not connected"}

        if mode_upper not in self.mode_map:
            return {"status": "error", "message": f"❌ Invalid mode: {mode_name}"}

        try:
            connection = self.connector.get_connection()
            mode_id = self.mode_map[mode_upper]

            print(f"⚡ FORCE MODE CHANGE to {mode_upper}")
            for _ in range(3):
                connection.mav.set_mode_send(
                    connection.target_system,
                    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                    mode_id
                )
                time.sleep(0.1)

            time.sleep(0.5)
            current_mode = self._get_current_mode(connection)["mode"]

            return {
                "status": "success",
                "message": f"⚡ Force mode change attempted",
                "target_mode": mode_upper,
                "current_mode": current_mode,
                "success": current_mode == mode_upper
            }

        except Exception as e:
            return {"status": "error", "message": f"❌ Force mode change failed: {str(e)}"}

    def get_current_mode(self) -> str:
        """Get current mode string"""
        if self.connector.is_connected():
            try:
                connection = self.connector.get_connection()
                mode_info = self._get_current_mode(connection)
                self.current_mode = mode_info["mode"]
                return self.current_mode
            except:
                pass
        return self.current_mode

    def get_supported_modes(self) -> Dict[str, Any]:
        """Get all supported flight modes"""
        return {
            "total_modes": len(self.mode_map),
            "modes": list(self.mode_map.keys()),
            "descriptions": self.mode_descriptions,
            "current_mode": self.current_mode,
            "recent_changes": len(self.mode_history)
        }

    def get_mode_info(self, mode_name: str) -> Dict[str, Any]:
        """Get information about a specific mode"""
        mode_upper = mode_name.upper()
        if mode_upper not in self.mode_map:
            return {"status": "error", "message": f"Mode {mode_name} not found"}
        return {
            "mode": mode_upper,
            "id": self.mode_map[mode_upper],
            "description": self.mode_descriptions.get(mode_upper, "No description"),
            "available": True
        }

    def get_mode_history(self) -> List[Dict[str, Any]]:
        """Get recent mode changes"""
        return self.mode_history.copy()

    # ---------------- Internals ----------------
    def _send_mode_command(self, mode_id: int, connection, retries: int = 3) -> bool:
        """Send mode change command with retries"""
        for attempt in range(retries):
            try:
                connection.mav.set_mode_send(
                    connection.target_system,
                    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                    mode_id
                )
                return True
            except Exception as e:
                print(f"Mode command attempt {attempt + 1} failed: {e}")
                if attempt < retries - 1:
                    time.sleep(0.2)
        return False

    def _get_current_mode(self, connection) -> Dict[str, Any]:
        """Get current flight mode"""
        try:
            msg = connection.recv_match(type='HEARTBEAT', blocking=True, timeout=2.0)
            if msg:
                mode_string = mavutil.mode_string_v10(msg)
                return {
                    "mode": mode_string,
                    "base_mode": msg.base_mode,
                    "custom_mode": msg.custom_mode,
                    "armed": bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                }
            else:
                return {"mode": "UNKNOWN", "error": "No heartbeat"}
        except Exception as e:
            return {"mode": "UNKNOWN", "error": str(e)}

    def _verify_mode_change(self, expected_mode: str, connection, timeout: float = 3.0) -> Dict[str, Any]:
        """Verify mode change with shorter timeout"""
        start_time = time.time()
        last_mode = "UNKNOWN"
        while time.time() - start_time < timeout:
            try:
                msg = connection.recv_match(type='HEARTBEAT', blocking=True, timeout=0.5)
                if msg:
                    current_mode = mavutil.mode_string_v10(msg)
                    last_mode = current_mode
                    if current_mode == expected_mode:
                        return {"success": True, "current_mode": current_mode, "time_taken": round(time.time() - start_time, 2)}
            except:
                pass
            time.sleep(0.1)
        return {"success": False, "reason": f"Mode change timeout - expected {expected_mode}, got {last_mode}", "current_mode": last_mode}

    def _record_mode_change(self, from_mode: str, to_mode: str, success: bool):
        """Record mode change in history"""
        record = {"timestamp": time.time(), "from_mode": from_mode, "to_mode": to_mode, "success": success}
        self.mode_history.append(record)
        if len(self.mode_history) > 20:
            self.mode_history = self.mode_history[-20:]

    # ---------------- Inline FastAPI endpoints ----------------
    def build_router(self) -> "APIRouter":
        """
        Returns an APIRouter bound to this instance under /mode:
          POST /mode/set         -> set_mode
          POST /mode/force       -> force_mode_change
          POST /mode/emergency   -> emergency_mode_switch
          GET  /mode/current     -> get_current_mode
          GET  /mode/supported   -> get_supported_modes
          GET  /mode/info        -> get_mode_info (query: name)
          GET  /mode/history     -> get_mode_history
        """
        if not FASTAPI_AVAILABLE:
            raise RuntimeError("fastapi is not installed; cannot build router")

        router = APIRouter(prefix="/mode", tags=["Mode"])

        class SetModeRequest(BaseModel):
            mode: str

        class ForceModeRequest(BaseModel):
            mode: str

        class EmergencyModeRequest(BaseModel):
            mode: Optional[str] = 'RTL'

        @router.post("/set")
        async def mode_set(req: SetModeRequest):
            result = self.set_mode(req.mode)
            if result.get("status") not in ("success", "info"):
                raise HTTPException(status_code=400, detail=result.get("message", "Mode change failed"))
            return result

        @router.post("/force")
        async def mode_force(req: ForceModeRequest):
            result = self.force_mode_change(req.mode)
            if result.get("status") != "success":
                raise HTTPException(status_code=400, detail=result.get("message", "Force mode change failed"))
            return result

        @router.post("/emergency")
        async def mode_emergency(req: EmergencyModeRequest):
            result = self.emergency_mode_switch(req.mode or 'RTL')
            if result.get("status") != "success":
                raise HTTPException(status_code=400, detail=result.get("message", "Emergency mode switch failed"))
            return result

        @router.get("/current")
        async def mode_current():
            return {"mode": self.get_current_mode()}

        @router.get("/supported")
        async def mode_supported():
            return self.get_supported_modes()

        @router.get("/info")
        async def mode_info(name: str):
            return self.get_mode_info(name)

        @router.get("/history")
        async def mode_history():
            return self.get_mode_history()

        return router
