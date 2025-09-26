"""
Disarm Module (with inline FastAPI endpoints)

- Safe disarm with pre-disarm safety, command ACK monitoring, and cleanup
- Emergency disarm (skips safety sequence, sends repeated disarm and cuts throttle)
- Inline FastAPI router exposes disarm endpoints from this file
"""

from pymavlink import mavutil
import time
from typing import Dict, Any
from connect import DroneConnector

# Optional FastAPI
try:
    from fastapi import APIRouter, HTTPException
    FASTAPI_AVAILABLE = True
except Exception:
    FASTAPI_AVAILABLE = False


def _get_ack_result_text(result: int) -> str:
    """Convert ACK result code to human readable text"""
    result_map = {
        0: "ACCEPTED",
        1: "TEMPORARILY_REJECTED",
        2: "DENIED",
        3: "UNSUPPORTED",
        4: "FAILED",
        5: "IN_PROGRESS",
        6: "CANCELLED"
    }
    return result_map.get(result, f"UNKNOWN({result})")


def _handle_failed_disarm(command_acknowledged: bool) -> Dict[str, Any]:
    """Handle failed disarm attempt"""
    if command_acknowledged:
        return {
            "status": "error",
            "message": "❌ DISARM FAILED - Command rejected",
            "details": "Disarm command was sent but drone remains armed",
            "armed": True,
            "error_code": "DISARM_REJECTED",
            "recommendations": [
                "🔍 Check if drone is in a mode that prevents disarming",
                "🛬 Try landing the drone first if airborne",
                "🎯 Switch to STABILIZE or MANUAL mode",
                "🔄 Try disarm command again",
                "📡 Check for system errors or warnings",
                "🛠️ Manual intervention may be required"
            ]
        }
    else:
        return {
            "status": "error",
            "message": "❌ DISARM FAILED - No acknowledgment",
            "details": "Disarm command was not acknowledged by flight controller",
            "armed": True,
            "error_code": "DISARM_NO_ACK",
            "recommendations": [
                "📡 Check MAVLink connection stability",
                "🔄 Try reconnecting to drone",
                "🔋 Verify flight controller is responding",
                "⚡ Check power supply and connections",
                "🚨 If drone is airborne, prioritize safe landing"
            ]
        }


def _handle_successful_disarm(connection, safety_result: Dict[str, Any]) -> Dict[str, Any]:
    """Handle successful disarm"""
    try:
        # Final cleanup - ensure all overrides are cleared
        print("🧹 Final cleanup...")
        connection.mav.rc_channels_override_send(
            connection.target_system,
            connection.target_component,
            65535, 65535, 65535, 65535, 65535, 65535, 65535, 65535
        )

        # Wait a moment for systems to settle
        time.sleep(1)

        return {
            "status": "success",
            "message": "✅ DRONE SAFELY DISARMED",
            "details": "Complete shutdown sequence executed successfully",
            "armed": False,
            "safety_sequence": safety_result,
            "timestamp": time.time(),
            "recommendations": [
                "✅ Drone is now in safe state",
                "🔧 All motors have stopped",
                "🛡️ Safe to approach drone",
                "🔌 Throttle overrides cleared",
                "📊 System ready for next operation",
                "🔋 Consider disconnecting battery for storage"
            ]
        }

    except Exception as e:
        return {
            "status": "success",
            "message": "✅ DRONE DISARMED (cleanup issues)",
            "details": f"Disarmed successfully but cleanup had issues: {str(e)}",
            "armed": False,
            "warning": "Manual verification recommended"
        }


def _execute_pre_disarm_safety(connection) -> Dict[str, Any]:
    """Execute pre-disarm safety sequence"""
    safety_steps = []

    try:
        # Step 1: Reduce throttle to minimum
        print("🔽 Reducing throttle to minimum...")
        connection.mav.rc_channels_override_send(
            connection.target_system,
            connection.target_component,
            65535, 65535, 1000, 65535, 65535, 65535, 65535, 65535
        )
        safety_steps.append("Throttle reduced to minimum")
        time.sleep(1)

        # Step 2: Try mode stabilize (best-effort)
        print("🎯 Setting stable flight mode...")
        try:
            connection.mav.set_mode_send(
                connection.target_system,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                0  # STABILIZE (firmware-dependent custom number; best-effort)
            )
            safety_steps.append("Mode set to STABILIZE (best-effort)")
            time.sleep(0.5)
        except:
            safety_steps.append("Mode change skipped")

        # Step 3: Clear any RC overrides (best-effort)
        print("🧹 Clearing active overrides...")
        try:
            connection.mav.rc_channels_override_send(
                connection.target_system,
                connection.target_component,
                65535, 65535, 65535, 65535, 65535, 65535, 65535, 65535
            )
            safety_steps.append("RC overrides cleared")
        except:
            safety_steps.append("Override clearing failed")

        return {
            "success": True,
            "steps_completed": safety_steps,
            "message": "Pre-disarm safety sequence completed"
        }

    except Exception as e:
        return {
            "success": False,
            "steps_completed": safety_steps,
            "error": str(e),
            "message": "Pre-disarm safety sequence partially completed"
        }


def _check_armed_status(connection) -> Dict[str, Any]:
    """Check if drone is currently armed"""
    try:
        msg = connection.recv_match(type='HEARTBEAT', blocking=False, timeout=2.0)

        if msg:
            is_armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            return {
                "is_armed": is_armed,
                "base_mode": msg.base_mode,
                "system_status": msg.system_status,
                "mode": msg.custom_mode
            }
        else:
            # If no heartbeat, assume armed for safety
            return {
                "is_armed": True,
                "error": "No heartbeat - assuming armed for safety"
            }

    except Exception as e:
        return {
            "is_armed": True,
            "error": str(e)
        }


class DroneDisarmer:
    def __init__(self, connector: DroneConnector):
        self.connector = connector
        self.disarm_attempts = []

    def disarm(self) -> Dict[str, Any]:
        """Safe disarm sequence with proper shutdown"""
        if not self.connector.is_connected():
            return {
                "status": "error",
                "message": "❌ Not connected to drone",
                "details": "Cannot disarm without connection",
                "armed": False,
                "recommendations": [
                    "Establish connection first",
                    "If drone is actually armed, perform manual shutdown"
                ]
            }

        connection = self.connector.get_connection()
        disarm_attempt = {"timestamp": time.time()}
        self.disarm_attempts.append(disarm_attempt)

        try:
            print("🛑 Starting safe disarm sequence...")

            # Step 1: Check current armed status
            armed_status = _check_armed_status(connection)
            if not armed_status["is_armed"]:
                return {
                    "status": "info",
                    "message": "ℹ️ Drone already disarmed",
                    "details": "No action needed - drone is not currently armed",
                    "armed": False,
                    "recommendations": ["Drone is in safe state"]
                }

            # Step 2: Pre-disarm safety sequence
            print("🔧 Executing pre-disarm safety sequence...")
            safety_result = _execute_pre_disarm_safety(connection)

            # Step 3: Send disarm command
            print("📤 Sending DISARM command...")
            connection.mav.command_long_send(
                connection.target_system,
                connection.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0,  # confirmation
                0,  # disarm (0 = disarm, 1 = arm)
                0, 0, 0, 0, 0, 0
            )

            # Step 4: Monitor disarm confirmation
            disarm_timeout = time.time() + 5  # 5 second timeout
            disarmed_confirmed = False
            command_acknowledged = False

            while time.time() < disarm_timeout and not disarmed_confirmed:
                msg = connection.recv_match(
                    type=['COMMAND_ACK', 'HEARTBEAT', 'STATUSTEXT'],
                    blocking=False,
                    timeout=0.5
                )

                if msg:
                    msg_type = msg.get_type()

                    if msg_type == 'COMMAND_ACK' and msg.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                        command_acknowledged = True
                        if msg.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                            print("✅ DISARM command acknowledged")
                        else:
                            print(f"⚠️ DISARM command result: {_get_ack_result_text(msg.result)}")

                    elif msg_type == 'HEARTBEAT':
                        if not (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
                            disarmed_confirmed = True
                            print("✅ Drone successfully DISARMED!")
                            break

                    elif msg_type == 'STATUSTEXT':
                        text = msg.text.decode('utf-8') if isinstance(msg.text, bytes) else msg.text
                        print(f"📢 Disarm status: {text}")

            # Step 5: Post-disarm verification and cleanup
            if disarmed_confirmed:
                return _handle_successful_disarm(connection, safety_result)
            else:
                return _handle_failed_disarm(command_acknowledged)

        except Exception as e:
            return {
                "status": "error",
                "message": "❌ Disarm sequence failed",
                "details": f"Exception during disarming: {str(e)}",
                "armed": True,
                "error_code": "DISARM_EXCEPTION",
                "recommendations": [
                    "Try disarm command again",
                    "Check connection stability",
                    "Manual intervention may be required",
                    "Verify drone response"
                ]
            }

    def emergency_disarm(self) -> Dict[str, Any]:
        """Emergency disarm - skip safety sequence"""
        if not self.connector.is_connected():
            return {
                "status": "error",
                "message": "❌ Cannot emergency disarm - not connected",
                "recommendations": ["Establish connection or use manual emergency stop"]
            }

        connection = self.connector.get_connection()

        try:
            print("🚨 EMERGENCY DISARM - Skipping safety sequence!")

            # Send immediate disarm command multiple times
            for _ in range(3):
                connection.mav.command_long_send(
                    connection.target_system,
                    connection.target_component,
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                    0, 0, 0, 0, 0, 0, 0, 0
                )
                time.sleep(0.2)

            # Cut throttle immediately
            connection.mav.rc_channels_override_send(
                connection.target_system,
                connection.target_component,
                65535, 65535, 1000, 65535, 65535, 65535, 65535, 65535
            )

            return {
                "status": "success",
                "message": "🚨 EMERGENCY DISARM EXECUTED",
                "details": "Emergency disarm commands sent - verify drone status",
                "recommendations": [
                    "🔍 Verify drone has stopped",
                    "📊 Check system status",
                    "🛡️ Maintain safe distance",
                    "🔋 Consider disconnecting power"
                ]
            }

        except Exception as e:
            return {
                "status": "error",
                "message": "❌ Emergency disarm failed",
                "details": str(e)
            }

    def get_disarm_history(self) -> Dict[str, Any]:
        """Get disarm attempt history"""
        return {
            "total_attempts": len(self.disarm_attempts),
            "recent_attempts": self.disarm_attempts[-5:] if self.disarm_attempts else [],
            "last_attempt": self.disarm_attempts[-1] if self.disarm_attempts else None
        }

    # ---------------- Inline FastAPI endpoints ----------------
    def build_router(self) -> "APIRouter":
        """
        Returns an APIRouter bound to this instance under /disarm:
          POST /disarm/safe        -> disarm
          POST /disarm/emergency   -> emergency_disarm
          GET  /disarm/history     -> get_disarm_history
        """
        if not FASTAPI_AVAILABLE:
            raise RuntimeError("fastapi is not installed; cannot build router")

        router = APIRouter(prefix="/disarm", tags=["Disarm"])

        @router.post("/safe")
        async def disarm_safe():
            result = self.disarm()
            if result.get("status") not in ("success", "info"):
                raise HTTPException(status_code=400, detail=result.get("message", "Disarm failed"))
            return result

        @router.post("/emergency")
        async def disarm_emergency():
            result = self.emergency_disarm()
            if result.get("status") != "success":
                raise HTTPException(status_code=400, detail=result.get("message", "Emergency disarm failed"))
            return result

        @router.get("/history")
        async def disarm_history():
            return self.get_disarm_history()

        return router
