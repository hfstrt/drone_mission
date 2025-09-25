"""
Simple Arming Module

This module handles basic drone arming without extensive checks.
Let the flight controller handle the safety validations.
"""

from pymavlink import mavutil
import time
from typing import Dict, Any
from connect import DroneConnector

class DroneArmer:
    def __init__(self, connector: DroneConnector):
        self.connector = connector
        self.arm_failure_reasons = []
        self.last_arm_attempt = 0

    def smart_arm(self) -> Dict[str, Any]:
        """Simple ARM - just send the command and let FC handle safety"""
        if not self.connector.is_connected():
            return {
                "status": "error",
                "message": "❌ Not connected to drone",
                "details": "Please connect to drone first",
                "armed": False,
                "recommendations": ["Connect to drone first"]
            }

        connection = self.connector.get_connection()
        self.arm_failure_reasons = []
        self.last_arm_attempt = time.time()

        try:
            print("🚁 Sending ARM command...")

            # Send ARM command directly
            connection.mav.command_long_send(
                connection.target_system,
                connection.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0,  # confirmation
                1,  # arm (1 = arm, 0 = disarm)
                0, 0, 0, 0, 0, 0  # unused parameters
            )

            # Wait for ARM response
            arm_timeout = time.time() + 5  # 5 second timeout
            armed_confirmed = False

            while time.time() < arm_timeout and not armed_confirmed:
                msg = connection.recv_match(
                    type=['COMMAND_ACK', 'STATUSTEXT', 'HEARTBEAT'],
                    blocking=False,
                    timeout=0.5
                )

                if msg:
                    msg_type = msg.get_type()

                    if msg_type == 'COMMAND_ACK' and msg.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                        if msg.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                            print("✅ ARM command accepted")
                        else:
                            error_msg = f"ARM rejected: {self._get_ack_result_text(msg.result)}"
                            print(f"❌ {error_msg}")
                            self.arm_failure_reasons.append(error_msg)

                    elif msg_type == 'STATUSTEXT':
                        text = msg.text.decode('utf-8') if isinstance(msg.text, bytes) else msg.text
                        if any(keyword in text.lower() for keyword in ['prearm', 'pre-arm', 'arm']):
                            self.arm_failure_reasons.append(text)

                    elif msg_type == 'HEARTBEAT':
                        if msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
                            armed_confirmed = True
                            print("✅ Drone ARMED!")
                            break

            # Return result
            if armed_confirmed:
                return {
                    "status": "success",
                    "message": "✅ Drone armed successfully",
                    "details": "ARM command accepted and confirmed",
                    "armed": True,
                    "recommendations": [
                        "Drone is now armed and ready",
                        "Use throttle controls carefully",
                        "Monitor drone status"
                    ]
                }
            else:
                failure_reasons = self.arm_failure_reasons if self.arm_failure_reasons else ["No specific reason provided"]
                return {
                    "status": "error",
                    "message": "❌ Arming failed",
                    "details": f"Flight controller rejected ARM: {'; '.join(failure_reasons)}",
                    "armed": False,
                    "error_code": "ARM_REJECTED",
                    "recommendations": [
                        "Check flight controller status messages",
                        "Ensure all safety requirements are met",
                        "Try different flight mode if needed"
                    ]
                }

        except Exception as e:
            return {
                "status": "error",
                "message": "❌ ARM command failed",
                "details": f"Exception during arming: {str(e)}",
                "armed": False,
                "error_code": "ARM_EXCEPTION",
                "recommendations": [
                    "Check connection stability",
                    "Verify drone is responsive",
                    "Try arming again"
                ]
            }

    def force_arm(self) -> Dict[str, Any]:
        """Force ARM - try to bypass some safety checks"""
        if not self.connector.is_connected():
            return {
                "status": "error",
                "message": "❌ Not connected",
                "armed": False
            }

        connection = self.connector.get_connection()

        try:
            print("⚡ FORCE ARM attempt...")

            # Send force ARM command (with force flag)
            connection.mav.command_long_send(
                connection.target_system,
                connection.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0,  # confirmation
                1,  # arm
                21196,  # force arm magic number (some FCs support this)
                0, 0, 0, 0, 0
            )

            # Wait for response
            time.sleep(1)

            # Check if armed
            msg = connection.recv_match(type='HEARTBEAT', blocking=True, timeout=2.0)
            if msg and (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
                return {
                    "status": "success",
                    "message": "⚡ Force ARM successful",
                    "armed": True
                }
            else:
                return {
                    "status": "error",
                    "message": "❌ Force ARM failed",
                    "details": "Flight controller still rejected ARM command",
                    "armed": False,
                    "recommendations": [
                        "Some safety issues cannot be bypassed",
                        "Check critical systems manually"
                    ]
                }

        except Exception as e:
            return {
                "status": "error",
                "message": "❌ Force ARM exception",
                "details": str(e),
                "armed": False
            }

    def simple_arm(self) -> Dict[str, Any]:
        """Ultra simple ARM - just send command and check result"""
        if not self.connector.is_connected():
            return {"status": "error", "message": "Not connected", "armed": False}

        try:
            connection = self.connector.get_connection()

            # Send ARM command
            connection.mav.command_long_send(
                connection.target_system,
                connection.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0, 1, 0, 0, 0, 0, 0, 0
            )

            # Quick check
            time.sleep(1)
            msg = connection.recv_match(type='HEARTBEAT', blocking=True, timeout=2.0)

            if msg and (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
                return {"status": "success", "message": "Armed", "armed": True}
            else:
                return {"status": "error", "message": "ARM rejected", "armed": False}

        except Exception as e:
            return {"status": "error", "message": str(e), "armed": False}

    def _get_ack_result_text(self, result: int) -> str:
        """Convert ACK result code to text"""
        result_map = {
            0: "ACCEPTED",
            1: "TEMPORARILY_REJECTED",
            2: "DENIED",
            3: "UNSUPPORTED",
            4: "FAILED"
        }
        return result_map.get(result, f"RESULT_{result}")

    def get_arming_status(self) -> Dict[str, Any]:
        """Get basic arming status"""
        if not self.connector.is_connected():
            return {"connected": False, "armed": False}

        try:
            connection = self.connector.get_connection()
            msg = connection.recv_match(type='HEARTBEAT', blocking=True, timeout=1.0)

            if msg:
                armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                return {
                    "connected": True,
                    "armed": armed,
                    "last_attempt": self.last_arm_attempt,
                    "recent_failures": len(self.arm_failure_reasons)
                }
            else:
                return {"connected": True, "armed": False, "error": "No heartbeat"}

        except Exception as e:
            return {"connected": False, "armed": False, "error": str(e)}

    def is_armed(self) -> bool:
        """Quick check if drone is armed"""
        if not self.connector.is_connected():
            return False

        try:
            connection = self.connector.get_connection()
            msg = connection.recv_match(type='HEARTBEAT', blocking=True, timeout=1.0)
            return bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED) if msg else False
        except:
            return False
