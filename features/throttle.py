"""
Throttle Control Module

This module handles throttle control with safety limits,
rate limiting, and smooth transitions.
"""

import time
import threading
from typing import Dict, Any
from pymavlink import mavutil
from connect import DroneConnector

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
        self.ramp_delay = 0.20 # Delay between ramp steps (seconds)
        self.ramping_active = False
        self.ramp_thread = None

    def set_throttle(self, throttle: int, auto_ramp: bool = None) -> Dict[str, Any]:
        """Set throttle with safety checks and optional auto-ramping"""

        # Use instance setting if not overridden
        if auto_ramp is None:
            auto_ramp = self.auto_ramp_enabled

        # Validate throttle range
        if not (self.min_throttle <= throttle <= self.max_throttle):
            return {
                "status": "error",
                "message": f"❌ Invalid throttle range: {throttle}",
                "details": f"Throttle must be between {self.min_throttle} and {self.max_throttle}",
                "recommendations": [
                    f"Use throttle value between {self.min_throttle}-{self.max_throttle}",
                    "Check throttle configuration"
                ]
            }

        # Check connection
        if not self.connector.is_connected():
            return {
                "status": "error",
                "message": "❌ Not connected to drone",
                "details": "Cannot set throttle without connection"
            }

        # Calculate throttle change
        throttle_change = abs(throttle - self.current_throttle)

        # If change is within safe rate, apply immediately
        if throttle_change <= self.max_change_rate:
            return self._set_throttle_immediate(throttle)

        # If auto-ramp is enabled, ramp to target gradually
        elif auto_ramp:
            return self._set_throttle_ramped(throttle)

        # Otherwise, reject the change
        else:
            return {
                "status": "error",
                "message": f"❌ Invalid throttle value: {throttle}",
                "details": f"Throttle change of {throttle_change} exceeds safe rate limit {self.max_change_rate}",
                "recommendations": [
                    "Make gradual throttle changes",
                    f"Current throttle: {self.current_throttle}",
                    f"Maximum safe change: {self.max_change_rate}",
                    "Or enable auto-ramp feature"
                ]
            }

    def _set_throttle_immediate(self, throttle: int) -> Dict[str, Any]:
        """Set throttle immediately (within safe rate)"""
        try:
            connection = self.connector.get_connection()

            # Send throttle command via RC_CHANNELS_OVERRIDE
            connection.mav.rc_channels_override_send(
                connection.target_system,
                connection.target_component,
                0, 0, throttle, 0, 0, 0, 0, 0  # Channel 3 is typically throttle
            )

            self.current_throttle = throttle
            self.target_throttle = throttle

            return {
                "status": "success",
                "message": f"✅ Throttle set to {throttle}",
                "details": f"Change: {abs(throttle - self.current_throttle)} (within safe limit)",
                "current_throttle": throttle,
                "change_applied": "immediate"
            }

        except Exception as e:
            return {
                "status": "error",
                "message": "❌ Failed to set throttle",
                "details": str(e)
            }

    def _set_throttle_ramped(self, target_throttle: int) -> Dict[str, Any]:
        """Set throttle with automatic ramping"""

        # Stop any existing ramp
        self.ramping_active = False
        if self.ramp_thread and self.ramp_thread.is_alive():
            self.ramp_thread.join(timeout=1.0)

        # Start new ramp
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

            # Calculate next step
            remaining = self.target_throttle - self.current_throttle

            if abs(remaining) <= self.ramp_step:
                # Final step
                next_throttle = self.target_throttle
                self.ramping_active = False
            else:
                # Intermediate step
                if remaining > 0:
                    next_throttle = self.current_throttle + self.ramp_step
                else:
                    next_throttle = self.current_throttle - self.ramp_step

            # Apply the step
            try:
                connection = self.connector.get_connection()
                connection.mav.rc_channels_override_send(
                    connection.target_system,
                    connection.target_component,
                    0, 0, next_throttle, 0, 0, 0, 0, 0
                )

                self.current_throttle = next_throttle
                print(f"🎚️ Throttle ramped to {next_throttle}")

            except Exception as e:
                print(f"❌ Error during throttle ramp: {e}")
                break

            # Wait before next step
            time.sleep(self.ramp_delay)

        print(f"✅ Throttle ramp completed: {self.current_throttle}")

    def get_throttle_status(self) -> Dict[str, Any]:
        """Get current throttle status"""
        return {
            "current_throttle": self.current_throttle,
            "target_throttle": self.target_throttle,
            "ramping_active": self.ramping_active,
            "auto_ramp_enabled": self.auto_ramp_enabled,
            "throttle_range": {
                "min": self.min_throttle,
                "max": self.max_throttle
            },
            "safety_limits": {
                "max_change_rate": self.max_change_rate,
                "ramp_step": self.ramp_step,
                "ramp_delay": self.ramp_delay
            }
        }

    def emergency_throttle_cut(self) -> Dict[str, Any]:
        """Emergency throttle cut to minimum"""
        self.ramping_active = False  # Stop any ramping
        self.target_throttle = self.min_throttle

        return self._set_throttle_immediate(self.min_throttle)

    def configure_throttle(self, config: Dict[str, Any]) -> Dict[str, Any]:
        """Configure throttle controller settings"""
        try:
            if "max_change_rate" in config:
                self.max_change_rate = max(10, min(500, config["max_change_rate"]))

            if "auto_ramp_enabled" in config:
                self.auto_ramp_enabled = config["auto_ramp_enabled"]

            if "ramp_step" in config:
                self.ramp_step = max(10, min(200, config["ramp_step"]))

            if "ramp_delay" in config:
                self.ramp_delay = max(0.1, min(2.0, config["ramp_delay"]))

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
            return {
                "status": "error",
                "message": "❌ Configuration failed",
                "details": str(e)
            }

    def stop_throttle_override(self):
        """Stop throttle override and ramping"""
        self.ramping_active = False
        if self.ramp_thread and self.ramp_thread.is_alive():
            self.ramp_thread.join(timeout=1.0)

        # Release RC override
        try:
            if self.connector.is_connected():
                connection = self.connector.get_connection()
                connection.mav.rc_channels_override_send(
                    connection.target_system,
                    connection.target_component,
                    65535, 65535, 65535, 65535, 65535, 65535, 65535, 65535  # Release all channels
                )
        except Exception as e:
            print(f"Error releasing throttle override: {e}")
