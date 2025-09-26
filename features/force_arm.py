"""
Force Arming Module - Simplified (with inline FastAPI endpoints)

- Direct force arm using MAV_CMD_COMPONENT_ARM_DISARM with force flag (21196)
- Optional multiple-send path for bypass_all_safety
- Inline FastAPI router exposes endpoints without a separate routes file
"""

from pymavlink import mavutil
import time
from typing import Dict, Any
from connect import DroneConnector

# Optional FastAPI
try:
    from fastapi import APIRouter, HTTPException
    from pydantic import BaseModel
    FASTAPI_AVAILABLE = True
except Exception:
    FASTAPI_AVAILABLE = False


def _ack_text(result: int) -> str:
    return {
        0: "ACCEPTED",
        1: "TEMPORARILY_REJECTED",
        2: "DENIED",
        3: "UNSUPPORTED",
        4: "FAILED",
        5: "IN_PROGRESS",
        6: "CANCELLED"
    }.get(result, f"UNKNOWN({result})")


class ForceArmer:
    def __init__(self, connector: DroneConnector):
        self.connector = connector
        self.force_arm_attempts = []

    # ---------------- Core methods ----------------
    def force_arm(self, bypass_all_safety: bool = False) -> Dict[str, Any]:
        """Force ARM - bypasses safety checks"""
        if not self.connector.is_connected():
            return {"status": "error", "message": "❌ Not connected", "armed": False}

        connection = self.connector.get_connection()
        force_attempt = {
            "timestamp": time.time(),
            "bypass_all": bypass_all_safety
        }
        self.force_arm_attempts.append(force_attempt)

        try:
            print("⚡ FORCE ARM attempt...")

            # Check if already armed
            armed_check = self._check_current_armed_status(connection)
            if armed_check["already_armed"]:
                return {"status": "success", "message": "Already armed", "armed": True}

            # Send force ARM command
            connection.mav.command_long_send(
                connection.target_system,
                connection.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0,      # confirmation
                1,      # arm
                21196,  # force arm magic number
                0, 0, 0, 0, 0
            )

            # If bypassing all safety, send multiple commands
            if bypass_all_safety:
                for _ in range(3):
                    connection.mav.command_long_send(
                        connection.target_system,
                        connection.target_component,
                        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                        0, 1, 21196, 0, 0, 0, 0, 0
                    )
                    time.sleep(0.2)

            # Wait for arming
            arm_timeout = time.time() + 5
            armed_confirmed = False
            status_messages = []

            while time.time() < arm_timeout and not armed_confirmed:
                msg = connection.recv_match(
                    type=['COMMAND_ACK', 'STATUSTEXT', 'HEARTBEAT'],
                    blocking=False,
                    timeout=0.5
                )
                if not msg:
                    continue

                msg_type = msg.get_type()

                if msg_type == 'COMMAND_ACK' and msg.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                    if msg.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
                        status_messages.append(f"Command rejected: {_ack_text(msg.result)}")

                elif msg_type == 'STATUSTEXT':
                    text = msg.text.decode('utf-8') if isinstance(msg.text, bytes) else msg.text
                    status_messages.append(text)

                elif msg_type == 'HEARTBEAT':
                    if msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
                        armed_confirmed = True
                        break

            if armed_confirmed:
                return {
                    "status": "success",
                    "message": "⚡ Force ARM successful",
                    "armed": True,
                    "bypass_all_safety": bypass_all_safety,
                    "warnings": ["Safety checks bypassed", "Monitor drone carefully"]
                }
            else:
                return {
                    "status": "error",
                    "message": "❌ Force ARM failed",
                    "armed": False,
                    "details": "; ".join(status_messages) if status_messages else "No specific reason",
                    "recommendations": ["Check flight controller status", "Some safety issues cannot be bypassed"]
                }

        except Exception as e:
            return {"status": "error", "message": "❌ Force ARM exception", "details": str(e), "armed": False}

    def simple_force_arm(self) -> Dict[str, Any]:
        """Ultra simple force arm - just send command"""
        if not self.connector.is_connected():
            return {"status": "error", "message": "Not connected", "armed": False}

        try:
            connection = self.connector.get_connection()

            # Send force ARM command
            connection.mav.command_long_send(
                connection.target_system,
                connection.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0, 1, 21196, 0, 0, 0, 0, 0
            )

            # Quick check
            time.sleep(1)
            msg = connection.recv_match(type='HEARTBEAT', blocking=True, timeout=2.0)

            if msg and (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
                return {"status": "success", "message": "Force armed", "armed": True}
            else:
                return {"status": "error", "message": "Force ARM rejected", "armed": False}

        except Exception as e:
            return {"status": "error", "message": str(e), "armed": False}

    def emergency_arm(self) -> Dict[str, Any]:
        """Emergency force arm - multiple attempts"""
        if not self.connector.is_connected():
            return {"status": "error", "message": "Not connected", "armed": False}

        try:
            connection = self.connector.get_connection()

            print("🚨 EMERGENCY ARM - Multiple attempts...")

            # Send multiple force ARM commands
            for i in range(5):
                connection.mav.command_long_send(
                    connection.target_system,
                    connection.target_component,
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                    0, 1, 21196, 0, 0, 0, 0, 0
                )
                time.sleep(0.2)

            # Check result
            time.sleep(1)
            msg = connection.recv_match(type='HEARTBEAT', blocking=True, timeout=2.0)

            if msg and (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
                return {
                    "status": "success",
                    "message": "🚨 Emergency ARM successful",
                    "armed": True,
                    "attempts": 5
                }
            else:
                return {
                    "status": "error",
                    "message": "Emergency ARM failed after 5 attempts",
                    "armed": False
                }

        except Exception as e:
            return {"status": "error", "message": str(e), "armed": False}

    # ---------------- Utilities ----------------
    def _check_current_armed_status(self, connection) -> Dict[str, Any]:
        """Check if drone is currently armed"""
        try:
            msg = connection.recv_match(type='HEARTBEAT', blocking=True, timeout=1.0)
            if msg:
                is_armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                return {"already_armed": is_armed}
            return {"already_armed": False}
        except:
            return {"already_armed": False}

    def get_force_arm_history(self) -> Dict[str, Any]:
        """Get force arm attempt history"""
        return {
            "total_attempts": len(self.force_arm_attempts),
            "recent_attempts": self.force_arm_attempts[-5:] if self.force_arm_attempts else [],
            "last_attempt": self.force_arm_attempts[-1] if self.force_arm_attempts else None
        }

    def clear_force_arm_history(self):
        """Clear force arm history"""
        self.force_arm_attempts = []
        print("🗑️ Force arm history cleared")

    # ---------------- Inline FastAPI endpoints ----------------
    def build_router(self) -> "APIRouter":
        """
        Returns an APIRouter bound to this instance under /forcearm:
          POST /forcearm/force            -> force_arm (body: bypass_all_safety: bool)
          POST /forcearm/simple           -> simple_force_arm
          POST /forcearm/emergency        -> emergency_arm
          GET  /forcearm/history          -> get_force_arm_history
          POST /forcearm/clear_history    -> clear_force_arm_history
        """
        if not FASTAPI_AVAILABLE:
            raise RuntimeError("fastapi is not installed; cannot build router")

        router = APIRouter(prefix="/forcearm", tags=["ForceArm"])

        class ForceArmRequest(BaseModel):
            bypass_all_safety: bool = False

        @router.post("/force")
        async def force_arm_endpoint(req: ForceArmRequest):
            result = self.force_arm(bypass_all_safety=req.bypass_all_safety)
            if result.get("status") != "success":
                raise HTTPException(status_code=400, detail=result.get("message", "Force arm failed"))
            return result

        @router.post("/simple")
        async def simple_force_arm_endpoint():
            result = self.simple_force_arm()
            if result.get("status") != "success":
                raise HTTPException(status_code=400, detail=result.get("message", "Simple force arm failed"))
            return result

        @router.post("/emergency")
        async def emergency_arm_endpoint():
            result = self.emergency_arm()
            if result.get("status") != "success":
                raise HTTPException(status_code=400, detail=result.get("message", "Emergency arm failed"))
            return result

        @router.get("/history")
        async def force_arm_history():
            return self.get_force_arm_history()

        @router.post("/clear_history")
        async def clear_force_arm_history_endpoint():
            self.clear_force_arm_history()
            return {"status": "success", "message": "Force arm history cleared"}

        return router
