"""
Status Monitoring Module - Fixed for Real-time ARM and GPS Status

This module handles lightweight drone status monitoring,
with improved connection stability and real-time updates.
"""

from pymavlink import mavutil
import time
import threading
from typing import Dict, Any, Optional
from connect import DroneConnector

# Add this constant definition
INT16_MAX = 32767  # Maximum value for a 16-bit signed integer

class StatusMonitor:
    def __init__(self, connector: DroneConnector):
        self.connector = connector
        self.status_data = self._initialize_status_data()
        self.monitoring_thread = None
        self.monitoring_active = False
        self.last_update = 0
        self.update_interval = 1.0  # Reduced frequency to 1 second
        self.message_timeout = 1.0  # 1 second timeout for messages
        self.last_armed_check = 0
        self.armed_check_interval = 0.5  # Check armed status more frequently

        # Connection health tracking
        self.connection_health = {
            "last_heartbeat": 0,
            "heartbeat_count": 0,
            "missed_heartbeats": 0,
            "connection_stable": False
        }

    def _initialize_status_data(self) -> Dict[str, Any]:
        """Initialize lightweight status data structure"""
        return {
            "system": {
                "connected": False,
                "connection_type": "",
                "target_system": 0,
                "last_heartbeat": 0.0,
                "uptime": 0.0,
                "errors": [],
                "warnings": [],
                "boot_time": time.time(),
                "heartbeat_rate": 0.0,
                "connection_quality": "UNKNOWN"
            },
            "flight": {
                "mode": "UNKNOWN",
                "armed": False,
                "armable": False,
                "ground_speed": 0.0,
                "air_speed": 0.0,
                "climb_rate": 0.0,
                "throttle": 0,
                "max_speed_achieved": 0.0,
                "flight_time": 0.0
            },
            "location": {
                "latitude": 0.0,
                "longitude": 0.0,
                "altitude_relative": 0.0,
                "altitude_msl": 0.0,
                "heading": 0.0,
                "distance_from_home": 0.0,
                "home_latitude": 0.0,
                "home_longitude": 0.0
            },
            "gps": {
                "fix_type": 0,
                "satellites_visible": 0,
                "satellites_used": 0,
                "hdop": 0.0,
                "vdop": 0.0,
                "status": "NO_FIX",
                "last_fix_time": 0.0
            },
            "battery": {
                "voltage": 0.0,
                "current": 0.0,
                "remaining": 100,
                "consumed": 0.0,
                "temperature": 0.0,
                "status": "UNKNOWN",
                "time_remaining": 0
            },
            "sensors": {
                "accelerometer": {"x": 0.0, "y": 0.0, "z": 0.0, "status": "UNKNOWN"},
                "gyroscope": {"x": 0.0, "y": 0.0, "z": 0.0, "status": "UNKNOWN"},
                "magnetometer": {"x": 0.0, "y": 0.0, "z": 0.0, "status": "UNKNOWN"},
                "barometer": {"pressure": 0.0, "altitude": 0.0, "temperature": 0.0, "status": "UNKNOWN"},
                "temperature": 0.0
            },
            "pre_arm_checks": self._initialize_pre_arm_checks(),
            "timestamp": time.time()
        }

    def _initialize_pre_arm_checks(self) -> Dict[str, Dict[str, str]]:
        """Initialize pre-arm check status"""
        check_template = {"status": "UNKNOWN", "message": "Not checked"}
        return {
            "gps": check_template.copy(),
            "battery": check_template.copy(),
            "compass": check_template.copy(),
            "barometer": check_template.copy(),
            "accelerometer": check_template.copy(),
            "gyroscope": check_template.copy(),
            "safety": check_template.copy(),
            "connection": check_template.copy()
        }

    def start_monitoring(self):
        """Start lightweight background status monitoring"""
        if self.monitoring_active:
            return

        self.monitoring_active = True
        self.monitoring_thread = threading.Thread(target=self._monitoring_loop, daemon=True)
        self.monitoring_thread.start()
        print("📡 Lightweight status monitoring started")

    def stop_monitoring(self):
        """Stop background status monitoring"""
        self.monitoring_active = False
        if self.monitoring_thread:
            self.monitoring_thread.join(timeout=2.0)
        print("📡 Status monitoring stopped")

    def _monitoring_loop(self):
        """Lightweight monitoring loop - less aggressive polling"""
        while self.monitoring_active:
            try:
                if self.connector.is_connected():
                    self._update_minimal_status()
                    self.last_update = time.time()
                else:
                    self._update_disconnected_status()

            except Exception as e:
                print(f"Status monitoring error: {e}")

            time.sleep(self.update_interval)

    def _update_minimal_status(self):
        """Update minimal status information without overwhelming the connection"""
        try:
            # Update basic system status
            self._update_system_status()

            # Get armed status more frequently
            current_time = time.time()
            if current_time - self.last_armed_check > self.armed_check_interval:
                self._quick_armed_check()
                self.last_armed_check = current_time

            # Light message processing - only a few messages
            self._process_essential_messages()

            # Update timestamp
            self.status_data["timestamp"] = time.time()

        except Exception as e:
            print(f"Error in minimal status update: {e}")

    def _fetch_fresh_status(self):
        """Fetch fresh status data from drone - REAL-TIME"""
        if not self.connector.is_connected():
            return False

        try:
            connection = self.connector.get_connection()

            # Clear any buffered messages first
            while connection.recv_match(blocking=False, timeout=0.01):
                pass

            print("📡 Fetching fresh status data...")

            # Request fresh status messages
            self._request_status_messages(connection)

            # Wait for and process fresh messages
            fresh_data_received = self._collect_fresh_messages(connection)

            # Update system status
            self._update_system_status()

            # Update timestamp
            self.status_data["timestamp"] = time.time()

            return fresh_data_received

        except Exception as e:
            print(f"Error fetching fresh status: {e}")
            return False

    def _request_status_messages(self, connection):
        """Request specific status messages from drone"""
        try:
            # Request heartbeat
            connection.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_GCS,
                mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                0, 0, 0
            )

            # Request GPS status
            connection.mav.command_long_send(
                connection.target_system,
                connection.target_component,
                mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE,
                0,
                mavutil.mavlink.MAVLINK_MSG_ID_GPS_RAW_INT,
                0, 0, 0, 0, 0, 0
            )

            # Request system status
            connection.mav.command_long_send(
                connection.target_system,
                connection.target_component,
                mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE,
                0,
                mavutil.mavlink.MAVLINK_MSG_ID_SYS_STATUS,
                0, 0, 0, 0, 0, 0
            )

            # Request VFR HUD
            connection.mav.command_long_send(
                connection.target_system,
                connection.target_component,
                mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE,
                0,
                mavutil.mavlink.MAVLINK_MSG_ID_VFR_HUD,
                0, 0, 0, 0, 0, 0
            )

        except Exception as e:
            print(f"Error requesting status messages: {e}")

    def _collect_fresh_messages(self, connection):
        """Collect fresh messages with timeout"""
        start_time = time.time()
        timeout = 2.0  # 2 second timeout
        messages_received = {
            'heartbeat': False,
            'gps_raw': False,
            'sys_status': False,
            'vfr_hud': False
        }

        while (time.time() - start_time) < timeout:
            try:
                msg = connection.recv_match(blocking=False, timeout=0.1)
                if not msg:
                    continue

                msg_type = msg.get_type()

                if msg_type == 'HEARTBEAT':
                    self._process_heartbeat_fresh(msg)
                    messages_received['heartbeat'] = True

                elif msg_type == 'GPS_RAW_INT':
                    self._process_gps_raw_fresh(msg)
                    messages_received['gps_raw'] = True

                elif msg_type == 'SYS_STATUS':
                    self._process_sys_status_fresh(msg)
                    messages_received['sys_status'] = True

                elif msg_type == 'VFR_HUD':
                    self._process_vfr_hud_fresh(msg)
                    messages_received['vfr_hud'] = True

                elif msg_type == 'GLOBAL_POSITION_INT':
                    self._process_global_position_minimal(msg)

                # Break early if we got essential messages
                if messages_received['heartbeat'] and messages_received['gps_raw']:
                    break

            except Exception as e:
                print(f"Error collecting messages: {e}")
                break

        received_count = sum(messages_received.values())
        print(f"📊 Collected {received_count}/4 status messages")

        return received_count > 0

    def _process_heartbeat_fresh(self, msg):
        """Process HEARTBEAT message - fresh data"""
        try:
            armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            mode = mavutil.mode_string_v10(msg)
            armable = msg.system_status == mavutil.mavlink.MAV_STATE_STANDBY

            self.status_data["flight"]["armed"] = armed
            self.status_data["flight"]["mode"] = mode
            self.status_data["flight"]["armable"] = armable

            # Update connection health
            self.connection_health["last_heartbeat"] = time.time()
            self.connection_health["heartbeat_count"] += 1
            self.connection_health["connection_stable"] = True

            print(f"💓 Heartbeat: Armed={armed}, Mode={mode}, Armable={armable}")

        except Exception as e:
            print(f"Error processing heartbeat: {e}")

    def _process_gps_raw_fresh(self, msg):
        """Process GPS_RAW_INT message - fresh data"""
        try:
            fix_type = min(max(getattr(msg, 'fix_type', 0), 0), 8)  # GPS can have fix types up to 8
            satellites = getattr(msg, 'satellites_visible', 0)

            self.status_data["gps"]["fix_type"] = fix_type
            self.status_data["gps"]["satellites_visible"] = satellites
            self.status_data["gps"]["hdop"] = getattr(msg, 'eph', 65535) / 100.0 if getattr(msg, 'eph', 65535) != 65535 else 0.0
            self.status_data["gps"]["vdop"] = getattr(msg, 'epv', 65535) / 100.0 if getattr(msg, 'epv', 65535) != 65535 else 0.0

            # Update GPS status based on fix type
            if fix_type >= 3:
                self.status_data["gps"]["status"] = "3D_FIX"
                self.status_data["gps"]["last_fix_time"] = time.time()
            elif fix_type >= 2:
                self.status_data["gps"]["status"] = "2D_FIX"
            elif fix_type >= 1:
                self.status_data["gps"]["status"] = "NO_FIX"
            else:
                self.status_data["gps"]["status"] = "NO_GPS"

            # Update pre-arm GPS check
            if fix_type >= 3 and satellites >= 6:
                self.status_data["pre_arm_checks"]["gps"] = {
                    "status": "PASS",
                    "message": f"GPS OK: {satellites} sats, 3D fix"
                }
            elif fix_type >= 2 and satellites >= 4:
                self.status_data["pre_arm_checks"]["gps"] = {
                    "status": "WARN",
                    "message": f"GPS 2D: {satellites} sats"
                }
            else:
                self.status_data["pre_arm_checks"]["gps"] = {
                    "status": "FAIL",
                    "message": f"GPS: {satellites} sats, fix type {fix_type}"
                }

            print(f"🛰️ GPS: {satellites} sats, fix type {fix_type}, status: {self.status_data['gps']['status']}")

        except Exception as e:
            print(f"Error processing GPS: {e}")

    def _process_sys_status_fresh(self, msg):
        """Process SYS_STATUS message - fresh data"""
        try:
            voltage = getattr(msg, 'voltage_battery', 0) / 1000.0
            current = getattr(msg, 'current_battery', -1)
            remaining = getattr(msg, 'battery_remaining', 0)

            self.status_data["battery"]["voltage"] = voltage
            self.status_data["battery"]["current"] = current / 100.0 if current != -1 else 0.0
            self.status_data["battery"]["remaining"] = remaining

            # Update battery status
            if voltage > 11.5:
                self.status_data["battery"]["status"] = "GOOD"
            elif voltage > 10.8:
                self.status_data["battery"]["status"] = "LOW"
            else:
                self.status_data["battery"]["status"] = "CRITICAL"

            # Update pre-arm battery check
            self.status_data["pre_arm_checks"]["battery"] = {
                "status": "PASS" if voltage > 11.0 else "FAIL",
                "message": f"Battery: {voltage:.2f}V ({remaining}%)"
            }

            print(f"🔋 Battery: {voltage:.2f}V ({remaining}%), Status: {self.status_data['battery']['status']}")

        except Exception as e:
            print(f"Error processing SYS_STATUS: {e}")

    def _process_vfr_hud_fresh(self, msg):
        """Process VFR_HUD message - fresh data"""
        try:
            self.status_data["flight"]["ground_speed"] = getattr(msg, 'groundspeed', 0.0)
            self.status_data["flight"]["air_speed"] = getattr(msg, 'airspeed', 0.0)
            self.status_data["flight"]["climb_rate"] = getattr(msg, 'climb', 0.0)
            self.status_data["flight"]["throttle"] = getattr(msg, 'throttle', 0)

            print(f"🚁 Flight: Speed={self.status_data['flight']['ground_speed']:.1f} m/s, Throttle={self.status_data['flight']['throttle']}%")

        except Exception as e:
            print(f"Error processing VFR_HUD: {e}")

    def _quick_armed_check(self):
        """Quick check for armed status without heavy message processing"""
        if not self.connector.is_connected():
            return

        try:
            connection = self.connector.get_connection()

            # Request heartbeat to get current armed status
            msg = connection.recv_match(type='HEARTBEAT', blocking=True, timeout=0.5)
            if msg:
                self.status_data["flight"]["armed"] = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                self.status_data["flight"]["mode"] = mavutil.mode_string_v10(msg)
                self.status_data["flight"]["armable"] = msg.system_status == mavutil.mavlink.MAV_STATE_STANDBY

                # Update connection health
                self.connection_health["last_heartbeat"] = time.time()
                self.connection_health["heartbeat_count"] += 1
                self.connection_health["connection_stable"] = True

        except Exception as e:
            print(f"Error in armed check: {e}")
            self.connection_health["missed_heartbeats"] += 1

    def _update_disconnected_status(self):
        """Update status when disconnected"""
        self.status_data["system"]["connected"] = False
        self.status_data["flight"]["armed"] = False
        self.status_data["flight"]["mode"] = "DISCONNECTED"
        self.status_data["timestamp"] = time.time()
        self.connection_health["connection_stable"] = False

    def _update_system_status(self):
        """Update system-level status"""
        self.status_data["system"]["connected"] = self.connector.is_connected()
        self.status_data["system"]["connection_type"] = getattr(self.connector, 'connection_string', 'unknown')
        self.status_data["system"]["target_system"] = getattr(self.connector, 'target_system', 0)
        self.status_data["system"]["last_heartbeat"] = getattr(self.connector, 'last_heartbeat', 0)
        self.status_data["system"]["uptime"] = time.time() - self.status_data["system"]["boot_time"]

        # Calculate heartbeat rate
        if self.connection_health["heartbeat_count"] > 0:
            elapsed = time.time() - self.status_data["system"]["boot_time"]
            self.status_data["system"]["heartbeat_rate"] = self.connection_health["heartbeat_count"] / max(elapsed, 1)

        # Update connection quality
        if self.connection_health["connection_stable"]:
            if self.connection_health["missed_heartbeats"] < 3:
                self.status_data["system"]["connection_quality"] = "EXCELLENT"
            elif self.connection_health["missed_heartbeats"] < 10:
                self.status_data["system"]["connection_quality"] = "GOOD"
            else:
                self.status_data["system"]["connection_quality"] = "POOR"
        else:
            self.status_data["system"]["connection_quality"] = "DISCONNECTED"

    def _process_essential_messages(self):
        """Process only essential messages to avoid overwhelming connection"""
        if not self.connector.is_connected():
            return

        connection = self.connector.get_connection()

        # Process max 3 messages per cycle to avoid blocking
        for _ in range(3):
            try:
                msg = connection.recv_match(blocking=False, timeout=0.05)
                if not msg:
                    break

                msg_type = msg.get_type()

                # Only process essential message types
                if msg_type == 'VFR_HUD':
                    self._process_vfr_hud_fresh(msg)
                elif msg_type == 'GPS_RAW_INT':
                    self._process_gps_raw_fresh(msg)
                elif msg_type == 'SYS_STATUS':
                    self._process_sys_status_fresh(msg)
                elif msg_type == 'GLOBAL_POSITION_INT':
                    self._process_global_position_minimal(msg)

            except Exception as e:
                print(f"Error processing message: {e}")
                break

    def _process_global_position_minimal(self, msg):
        """Process GLOBAL_POSITION_INT message - minimal version"""
        try:
            self.status_data["location"]["latitude"] = getattr(msg, 'lat', 0) / 1e7
            self.status_data["location"]["longitude"] = getattr(msg, 'lon', 0) / 1e7
            self.status_data["location"]["altitude_relative"] = getattr(msg, 'relative_alt', 0) / 1000.0
            self.status_data["location"]["altitude_msl"] = getattr(msg, 'alt', 0) / 1000.0
        except Exception as e:
            print(f"Error processing GLOBAL_POSITION: {e}")

    # Public API methods - UPDATED with real-time fetching
    def get_complete_status(self) -> Dict[str, Any]:
        """Get complete status information with FRESH data"""
        print("📊 Getting complete status with fresh data...")

        # Always fetch fresh data
        self._fetch_fresh_status()

        # Always update connection status
        self.status_data["pre_arm_checks"]["connection"] = {
            "status": "PASS" if self.connector.is_connected() else "FAIL",
            "message": f"Connection: {self.status_data['system']['connection_quality']}"
        }

        return self.status_data.copy()

    def get_flight_status(self) -> Dict[str, Any]:
        """Get flight-specific status with real-time armed check"""
        print("🚁 Getting flight status with real-time check...")

        # Force a quick armed status check
        self._quick_armed_check()
        return self.status_data["flight"].copy()

    def get_gps_status(self) -> Dict[str, Any]:
        """Get GPS status with fresh data"""
        print("🛰️ Getting GPS status with fresh data...")

        if self.connector.is_connected():
            try:
                connection = self.connector.get_connection()
                msg = connection.recv_match(type='GPS_RAW_INT', blocking=True, timeout=1.0)
                if msg:
                    self._process_gps_raw_fresh(msg)
            except Exception as e:
                print(f"Error getting fresh GPS data: {e}")

        return self.status_data["gps"].copy()

    def get_battery_status(self) -> Dict[str, Any]:
        """Get battery status with fresh data"""
        print("🔋 Getting battery status with fresh data...")

        if self.connector.is_connected():
            try:
                connection = self.connector.get_connection()
                msg = connection.recv_match(type='SYS_STATUS', blocking=True, timeout=1.0)
                if msg:
                    self._process_sys_status_fresh(msg)
            except Exception as e:
                print(f"Error getting fresh battery data: {e}")

        return self.status_data["battery"].copy()

    def get_pre_arm_checks(self) -> Dict[str, Any]:
        """Get pre-arm check status with fresh data"""
        print("🔍 Getting pre-arm checks with fresh data...")

        # Fetch fresh status data
        self._fetch_fresh_status()

        # Update connection check
        self.status_data["pre_arm_checks"]["connection"] = {
            "status": "PASS" if self.connector.is_connected() else "FAIL",
            "message": "Connected" if self.connector.is_connected() else "Disconnected"
        }

        return self.status_data["pre_arm_checks"].copy()

    def get_current_mode(self) -> str:
        """Get current flight mode with real-time check"""
        print("🎯 Getting current mode with real-time check...")

        # Force a quick check for current mode
        self._quick_armed_check()
        return self.status_data["flight"]["mode"]

    def is_armed(self) -> bool:
        """Check if drone is armed with real-time check"""
        print("⚡ Checking armed status in real-time...")

        # Force a quick armed status check
        self._quick_armed_check()
        return self.status_data["flight"]["armed"]

    def get_connection_health(self) -> Dict[str, Any]:
        """Get connection health information"""
        return {
            "stable": self.connection_health["connection_stable"],
            "heartbeat_count": self.connection_health["heartbeat_count"],
            "missed_heartbeats": self.connection_health["missed_heartbeats"],
            "heartbeat_rate": self.status_data["system"]["heartbeat_rate"],
            "quality": self.status_data["system"]["connection_quality"],
            "last_heartbeat_age": time.time() - self.connection_health["last_heartbeat"] if self.connection_health["last_heartbeat"] > 0 else 0
        }

    def get_health_summary(self) -> Dict[str, Any]:
        """Get health summary"""
        health = {
            "overall": "UNKNOWN",
            "systems": {
                "connection": "PASS" if self.connector.is_connected() else "FAIL",
                "gps": self.status_data["pre_arm_checks"]["gps"]["status"],
                "battery": self.status_data["pre_arm_checks"]["battery"]["status"],
                "armed_status": "ARMED" if self.status_data["flight"]["armed"] else "DISARMED"
            },
            "errors": len(self.status_data["system"]["errors"]),
            "warnings": len(self.status_data["system"]["warnings"]),
            "last_update": self.last_update,
            "connection_health": self.get_connection_health()
        }

        # Determine overall health
        if health["systems"]["connection"] == "FAIL":
            health["overall"] = "CRITICAL"
        elif any(status == "FAIL" for status in health["systems"].values() if status != "DISARMED"):
            health["overall"] = "WARNING"
        elif health["errors"] > 0:
            health["overall"] = "WARNING"
        else:
            health["overall"] = "HEALTHY"

        return health

    def force_status_update(self) -> Dict[str, Any]:
        """Force an immediate status update with fresh data"""
        print("🔄 Forcing fresh status update...")

        try:
            # Fetch completely fresh data
            fresh_data_received = self._fetch_fresh_status()

            return {
                "status": "success",
                "message": "Fresh status updated",
                "timestamp": time.time(),
                "armed": self.status_data["flight"]["armed"],
                "mode": self.status_data["flight"]["mode"],
                "connected": self.status_data["system"]["connected"],
                "gps_sats": self.status_data["gps"]["satellites_visible"],
                "battery_voltage": self.status_data["battery"]["voltage"],
                "fresh_data_received": fresh_data_received
            }
        except Exception as e:
            return {
                "status": "error",
                "message": f"Status update failed: {e}",
                "timestamp": time.time()
            }

    def reset_connection_health(self):
        """Reset connection health counters"""
        self.connection_health = {
            "last_heartbeat": 0,
            "heartbeat_count": 0,
            "missed_heartbeats": 0,
            "connection_stable": False
        }
        print("🔄 Connection health counters reset")

    def get_quick_status(self) -> Dict[str, Any]:
        """Get quick essential status - optimized for speed"""
        if not self.connector.is_connected():
            return {
                "connected": False,
                "armed": False,
                "mode": "DISCONNECTED",
                "timestamp": time.time()
            }

        try:
            # Quick armed check
            self._quick_armed_check()

            return {
                "connected": True,
                "armed": self.status_data["flight"]["armed"],
                "mode": self.status_data["flight"]["mode"],
                "armable": self.status_data["flight"]["armable"],
                "gps_sats": self.status_data["gps"]["satellites_visible"],
                "battery_voltage": self.status_data["battery"]["voltage"],
                "timestamp": time.time()
            }

        except Exception as e:
            print(f"Quick status error: {e}")
            return {
                "connected": True,
                "armed": False,
                "mode": "ERROR",
                "error": str(e),
                "timestamp": time.time()
            }
