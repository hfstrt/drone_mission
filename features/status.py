# features/status_monitor.py
"""
Status Monitoring Module - Real-time ARM, GPS, Baro, and Compass
(with inline FastAPI endpoints)

- Lightweight background monitoring
- On-demand fresh pulls using MAV_CMD_REQUEST_MESSAGE
- Reliable current height using GLOBAL_POSITION_INT.relative_alt (AGL)
- Barometer status via SCALED_PRESSURE with derived baro altitude
- Compass health from SYS_STATUS and heading fallback via ATTITUDE
"""

import math
import time
import threading
from typing import Dict, Any, Optional

from pymavlink import mavutil
from connect import DroneConnector

# Optional FastAPI
try:
    from fastapi import APIRouter, HTTPException
    FASTAPI_AVAILABLE = True
except Exception:
    FASTAPI_AVAILABLE = False

UINT16_MAX = 65535  # For GLOBAL_POSITION_INT.hdg unknown


class StatusMonitor:
    def __init__(self, connector: DroneConnector):
        self.connector = connector
        self.status_data = self._initialize_status_data()
        self.monitoring_thread: Optional[threading.Thread] = None
        self.monitoring_active = False
        self.last_update = 0.0
        self.update_interval = 1.0
        self.message_timeout = 1.0
        self.last_armed_check = 0.0
        self.armed_check_interval = 0.5

        # Connection health tracking
        self.connection_health = {
            "last_heartbeat": 0.0,
            "heartbeat_count": 0,
            "missed_heartbeats": 0,
            "connection_stable": False,
        }

        # Freshness timestamps
        self._t_last_scaled_pressure = 0.0
        self._t_last_global_position = 0.0
        self._t_last_attitude = 0.0
        self._t_last_sys_status = 0.0

    # ---------------- Internal state ----------------
    def _initialize_status_data(self) -> Dict[str, Any]:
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
                "connection_quality": "UNKNOWN",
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
                "flight_time": 0.0,
            },
            "location": {
                "latitude": 0.0,
                "longitude": 0.0,
                "altitude_relative": 0.0,  # meters AGL (GLOBAL_POSITION_INT.relative_alt)
                "altitude_msl": 0.0,       # meters MSL (GLOBAL_POSITION_INT.alt)
                "heading_deg": 0.0,        # prefers GLOBAL_POSITION_INT.hdg, fallback ATTITUDE.yaw
                "distance_from_home": 0.0,
                "home_latitude": 0.0,
                "home_longitude": 0.0,
                "current_height_m": 0.0,   # same as altitude_relative when available
                "height_source": "UNKNOWN",
            },
            "gps": {
                "fix_type": 0,
                "satellites_visible": 0,
                "satellites_used": 0,
                "hdop": 0.0,
                "vdop": 0.0,
                "status": "NO_FIX",
                "last_fix_time": 0.0,
            },
            "battery": {
                "voltage": 0.0,
                "current": 0.0,
                "remaining": 100,
                "consumed": 0.0,
                "temperature": 0.0,
                "status": "UNKNOWN",
                "time_remaining": 0,
            },
            "sensors": {
                "accelerometer": {"x": 0.0, "y": 0.0, "z": 0.0, "status": "UNKNOWN"},
                "gyroscope": {"x": 0.0, "y": 0.0, "z": 0.0, "status": "UNKNOWN"},
                "magnetometer": {
                    "x": 0.0, "y": 0.0, "z": 0.0,
                    "status": "UNKNOWN",
                    "healthy": False
                },
                "barometer": {
                    "pressure_hpa": 0.0,
                    "temperature_c": 0.0,
                    "altitude_baro_m": 0.0,
                    "status": "UNKNOWN",
                    "healthy": False
                },
                "temperature": 0.0,
            },
            "pre_arm_checks": self._initialize_pre_arm_checks(),
            "timestamp": time.time(),
        }

    def _initialize_pre_arm_checks(self) -> Dict[str, Dict[str, str]]:
        check_template = {"status": "UNKNOWN", "message": "Not checked"}
        return {
            "gps": check_template.copy(),
            "battery": check_template.copy(),
            "compass": check_template.copy(),
            "barometer": check_template.copy(),
            "accelerometer": check_template.copy(),
            "gyroscope": check_template.copy(),
            "safety": check_template.copy(),
            "connection": check_template.copy(),
        }

    # ---------------- Monitoring control ----------------
    def start_monitoring(self):
        if self.monitoring_active:
            return
        self.monitoring_active = True
        self.monitoring_thread = threading.Thread(target=self._monitoring_loop, daemon=True)
        self.monitoring_thread.start()
        print("📡 Lightweight status monitoring started")

    def stop_monitoring(self):
        self.monitoring_active = False
        if self.monitoring_thread:
            self.monitoring_thread.join(timeout=2.0)
        print("📡 Status monitoring stopped")

    def _monitoring_loop(self):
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

    # ---------------- Minimal update ----------------
    def _update_minimal_status(self):
        try:
            self._update_system_status()

            now = time.time()
            if now - self.last_armed_check > self.armed_check_interval:
                self._quick_armed_check()
                self.last_armed_check = now

            self._process_essential_messages()
            self.status_data["timestamp"] = time.time()

        except Exception as e:
            print(f"Error in minimal status update: {e}")

    # ---------------- Fresh on-demand pulls ----------------
    def _fetch_fresh_status(self) -> bool:
        if not self.connector.is_connected():
            return False

        try:
            con = self.connector.get_connection()
            # Drain small buffer
            while con.recv_match(blocking=False, timeout=0.01):
                pass

            # Request one-shot messages for fresh snapshot
            self._request_status_messages(con)
            fresh = self._collect_fresh_messages(con)
            self._update_system_status()
            self.status_data["timestamp"] = time.time()
            return fresh

        except Exception as e:
            print(f"Error fetching fresh status: {e}")
            return False

    def _request_status_messages(self, con):
        try:
            # Gentle heartbeat back to autopilot
            con.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_GCS,
                mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                0, 0, 0
            )
            # GPS info
            con.mav.command_long_send(
                con.target_system, con.target_component,
                mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
                mavutil.mavlink.MAVLINK_MSG_ID_GPS_RAW_INT, 0, 0, 0, 0, 0, 0
            )
            # Sys status (battery + sensor flags)
            con.mav.command_long_send(
                con.target_system, con.target_component,
                mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
                mavutil.mavlink.MAVLINK_MSG_ID_SYS_STATUS, 0, 0, 0, 0, 0, 0
            )
            # Flight HUD (throttle/climb)
            con.mav.command_long_send(
                con.target_system, con.target_component,
                mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
                mavutil.mavlink.MAVLINK_MSG_ID_VFR_HUD, 0, 0, 0, 0, 0, 0
            )
            # Global position (relative_alt + heading)
            con.mav.command_long_send(
                con.target_system, con.target_component,
                mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
                mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 0, 0, 0, 0, 0, 0
            )
            # Barometer
            con.mav.command_long_send(
                con.target_system, con.target_component,
                mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
                mavutil.mavlink.MAVLINK_MSG_ID_SCALED_PRESSURE, 0, 0, 0, 0, 0, 0
            )
            # Attitude (yaw fallback for heading)
            con.mav.command_long_send(
                con.target_system, con.target_component,
                mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
                mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE, 0, 0, 0, 0, 0, 0
            )
        except Exception as e:
            print(f"Error requesting status messages: {e}")

    def _collect_fresh_messages(self, con) -> bool:
        start = time.time()
        timeout = 2.0
        got = {"heartbeat": False, "gps_raw": False, "sys_status": False, "vfr_hud": False,
               "gpos": False, "press": False, "att": False}

        while time.time() - start < timeout:
            try:
                msg = con.recv_match(blocking=False, timeout=0.1)
                if not msg:
                    continue
                t = msg.get_type()
                if t == "HEARTBEAT":
                    self._process_heartbeat_fresh(msg); got["heartbeat"] = True
                elif t == "GPS_RAW_INT":
                    self._process_gps_raw_fresh(msg); got["gps_raw"] = True
                elif t == "SYS_STATUS":
                    self._process_sys_status_fresh(msg); got["sys_status"] = True
                elif t == "VFR_HUD":
                    self._process_vfr_hud_fresh(msg); got["vfr_hud"] = True
                elif t == "GLOBAL_POSITION_INT":
                    self._process_global_position_fresh(msg); got["gpos"] = True
                elif t == "SCALED_PRESSURE":
                    self._process_scaled_pressure_fresh(msg); got["press"] = True
                elif t == "ATTITUDE":
                    self._process_attitude_fresh(msg); got["att"] = True

                if got["gpos"] and got["press"] and got["sys_status"]:
                    break
            except Exception as e:
                print(f"Error collecting messages: {e}")
                break

        return any(got.values())

    # ---------------- Message processors ----------------
    def _process_heartbeat_fresh(self, msg):
        try:
            armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            mode = mavutil.mode_string_v10(msg)
            armable = msg.system_status == mavutil.mavlink.MAV_STATE_STANDBY

            self.status_data["flight"]["armed"] = armed
            self.status_data["flight"]["mode"] = mode
            self.status_data["flight"]["armable"] = armable

            self.connection_health["last_heartbeat"] = time.time()
            self.connection_health["heartbeat_count"] += 1
            self.connection_health["connection_stable"] = True
        except Exception as e:
            print(f"Error processing heartbeat: {e}")

    def _process_gps_raw_fresh(self, msg):
        try:
            fix_type = min(max(getattr(msg, "fix_type", 0), 0), 8)
            sats = getattr(msg, "satellites_visible", 0)
            eph = getattr(msg, "eph", 65535)
            epv = getattr(msg, "epv", 65535)

            hdop = 0.0 if eph == 65535 else float(eph) / 100.0
            vdop = 0.0 if epv == 65535 else float(epv) / 100.0

            gps = self.status_data["gps"]
            gps["fix_type"] = fix_type
            gps["satellites_visible"] = sats
            gps["hdop"] = hdop
            gps["vdop"] = vdop

            if fix_type >= 3:
                gps["status"] = "3D_FIX"; gps["last_fix_time"] = time.time()
            elif fix_type == 2:
                gps["status"] = "2D_FIX"
            elif fix_type == 1:
                gps["status"] = "NO_FIX"
            else:
                gps["status"] = "NO_GPS"

            # Pre-arm assessment
            if fix_type >= 3 and sats >= 6:
                self.status_data["pre_arm_checks"]["gps"] = {"status": "PASS", "message": f"GPS OK: {sats} sats, 3D"}
            elif fix_type >= 2 and sats >= 4:
                self.status_data["pre_arm_checks"]["gps"] = {"status": "WARN", "message": f"GPS 2D: {sats} sats"}
            else:
                self.status_data["pre_arm_checks"]["gps"] = {"status": "FAIL", "message": f"GPS: {sats} sats, fix {fix_type}"}
        except Exception as e:
            print(f"Error processing GPS: {e}")

    def _process_sys_status_fresh(self, msg):
        try:
            # Battery
            vbatt_mv = int(getattr(msg, "voltage_battery", 0))
            ibatt_cA = int(getattr(msg, "current_battery", -1))
            remain_pct = int(getattr(msg, "battery_remaining", 0))

            voltage = float(vbatt_mv) / 1000.0
            current = 0.0 if ibatt_cA == -1 else float(ibatt_cA) / 100.0
            remaining = remain_pct

            batt = self.status_data["battery"]
            batt["voltage"] = voltage
            batt["current"] = current
            batt["remaining"] = remaining
            batt["status"] = "GOOD" if voltage > 11.5 else ("LOW" if voltage > 10.8 else "CRITICAL")

            # SYS_STATUS sensor bitfields
            present = int(getattr(msg, "onboard_control_sensors_present", 0))
            enabled = int(getattr(msg, "onboard_control_sensors_enabled", 0))
            health  = int(getattr(msg, "onboard_control_sensors_health", 0))

            # ---- Gyroscope ----
            gyro_ok = bool(health & mavutil.mavlink.MAV_SYS_STATUS_SENSOR_3D_GYRO)
            self.status_data["sensors"]["gyroscope"]["status"] = "OK" if gyro_ok else "FAIL"
            self.status_data["pre_arm_checks"]["gyroscope"] = {
                "status": "PASS" if gyro_ok else "FAIL",
                "message": "Gyro healthy" if gyro_ok else "Gyro not healthy",
            }

            # ---- Accelerometer (fix UNKNOWN) ----
            accel_present = bool(present & mavutil.mavlink.MAV_SYS_STATUS_SENSOR_3D_ACCEL)
            accel_enabled = bool(enabled & mavutil.mavlink.MAV_SYS_STATUS_SENSOR_3D_ACCEL)
            accel_ok      = bool(health  & mavutil.mavlink.MAV_SYS_STATUS_SENSOR_3D_ACCEL)

            # Sensor record
            self.status_data["sensors"]["accelerometer"]["status"] = "OK" if accel_ok else ("WARN" if (accel_present and not accel_enabled) else "FAIL")

            # Pre-arm view
            if accel_ok:
                self.status_data["pre_arm_checks"]["accelerometer"] = {"status": "PASS", "message": "Accel healthy"}
            elif accel_present and not accel_enabled:
                self.status_data["pre_arm_checks"]["accelerometer"] = {"status": "WARN", "message": "Accel present but not enabled"}
            else:
                self.status_data["pre_arm_checks"]["accelerometer"] = {"status": "FAIL", "message": "Accel not healthy or missing"}

            # ---- Compass ----
            mag_ok = bool(health & mavutil.mavlink.MAV_SYS_STATUS_SENSOR_3D_MAG)
            self.status_data["sensors"]["magnetometer"]["healthy"] = mag_ok
            self.status_data["sensors"]["magnetometer"]["status"] = "OK" if mag_ok else "FAIL"
            self.status_data["pre_arm_checks"]["compass"] = {
                "status": "PASS" if mag_ok else "FAIL",
                "message": "Compass healthy" if mag_ok else "Compass not healthy",
            }

            # ---- Barometer ----
            abs_press_ok = bool(health & mavutil.mavlink.MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE)
            self.status_data["sensors"]["barometer"]["healthy"] = abs_press_ok
            if self.status_data["sensors"]["barometer"]["status"] == "UNKNOWN":
                self.status_data["sensors"]["barometer"]["status"] = "GOOD" if abs_press_ok else "FAIL"
            self.status_data["pre_arm_checks"]["barometer"] = {
                "status": "PASS" if abs_press_ok else "FAIL",
                "message": "Barometer healthy" if abs_press_ok else "Barometer not healthy",
            }

            # ---- Safety (motor outputs bit reflects safety switch) ----
            motors_present = bool(present & mavutil.mavlink.MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS)
            motors_enabled = bool(enabled & mavutil.mavlink.MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS)
            if motors_present:
                safety_ok = motors_enabled
                self.status_data["pre_arm_checks"]["safety"] = {
                    "status": "PASS" if safety_ok else "FAIL",
                    "message": "Safety unlocked" if safety_ok else "Safety switch engaged",
                }
            else:
                self.status_data["pre_arm_checks"]["safety"] = {"status": "WARN", "message": "Motor outputs not reported"}

            # Battery pre-arm gate
            self.status_data["pre_arm_checks"]["battery"] = {
                "status": "PASS" if voltage > 11.0 else "FAIL",
                "message": f"Battery: {voltage:.2f}V ({remaining}%)",
            }

            self._t_last_sys_status = time.time()
        except Exception as e:
            print(f"Error processing SYS_STATUS: {e}")


    def _process_vfr_hud_fresh(self, msg):
        try:
            self.status_data["flight"]["ground_speed"] = getattr(msg, "groundspeed", 0.0)
            self.status_data["flight"]["air_speed"] = getattr(msg, "airspeed", 0.0)
            self.status_data["flight"]["climb_rate"] = getattr(msg, "climb", 0.0)
            self.status_data["flight"]["throttle"] = getattr(msg, "throttle", 0)
            self._t_last_sys_status = time.time()
        except Exception as e:
            print(f"Error processing VFR_HUD: {e}")

    def _process_global_position_fresh(self, msg):
        try:
            lat = getattr(msg, "lat", 0) / 1e7
            lon = getattr(msg, "lon", 0) / 1e7
            rel_alt = getattr(msg, "relative_alt", 0) / 1000.0  # meters AGL
            msl_alt = getattr(msg, "alt", 0) / 1000.0           # meters MSL
            hdg_cdeg = getattr(msg, "hdg", UINT16_MAX)

            loc = self.status_data["location"]
            loc["latitude"] = lat
            loc["longitude"] = lon
            loc["altitude_relative"] = rel_alt
            loc["altitude_msl"] = msl_alt
            loc["current_height_m"] = rel_alt
            loc["height_source"] = "GLOBAL_POSITION_INT.relative_alt"

            # Heading: prefer GLOBAL_POSITION_INT.hdg if valid, else leave for ATTITUDE fallback
            if hdg_cdeg != UINT16_MAX:
                loc["heading_deg"] = float(hdg_cdeg) / 100.0

            self._t_last_global_position = time.time()
        except Exception as e:
            print(f"Error processing GLOBAL_POSITION_INT: {e}")

    def _process_scaled_pressure_fresh(self, msg):
        try:
            # press_abs in hPa, temperature in cdegC (or centi degrees) for some firmwares; handle both
            press_hpa = float(getattr(msg, "press_abs", 0.0))
            temp_c_raw = getattr(msg, "temperature", 0)
            # Some stacks report temperature in cdegC; if outside plausible range, ignore
            temperature_c = float(temp_c_raw) / 100.0 if abs(temp_c_raw) > 50 else float(temp_c_raw)

            baro = self.status_data["sensors"]["barometer"]
            baro["pressure_hpa"] = press_hpa
            baro["temperature_c"] = temperature_c

            # ISA sea-level pressure for simple altitude estimate
            qnh_hpa = 1013.25
            if press_hpa > 0:
                baro_alt = 44330.0 * (1.0 - pow(press_hpa / qnh_hpa, 1.0 / 5.255))
                baro["altitude_baro_m"] = baro_alt
                baro["status"] = "GOOD"
                baro["healthy"] = True
                # If no fresh relative_alt yet, expose baro as current height hint (less reliable)
                if self.status_data["location"]["height_source"] == "UNKNOWN":
                    self.status_data["location"]["current_height_m"] = baro_alt
                    self.status_data["location"]["height_source"] = "SCALED_PRESSURE (baro)"
            else:
                baro["status"] = "UNKNOWN"
                baro["healthy"] = False

            self.status_data["pre_arm_checks"]["barometer"] = {
                "status": "PASS" if baro["healthy"] else "FAIL",
                "message": f"Baro {press_hpa:.1f} hPa",
            }

            self._t_last_scaled_pressure = time.time()
        except Exception as e:
            print(f"Error processing SCALED_PRESSURE: {e}")

    def _process_attitude_fresh(self, msg):
        try:
            yaw_rad = float(getattr(msg, "yaw", 0.0))
            hdg_deg = (math.degrees(yaw_rad) + 360.0) % 360.0
            # Use as heading only if GLOBAL_POSITION_INT.hdg was unknown
            if self.status_data["location"]["heading_deg"] == 0.0:
                self.status_data["location"]["heading_deg"] = hdg_deg
            self._t_last_attitude = time.time()
        except Exception as e:
            print(f"Error processing ATTITUDE: {e}")

    def _process_essential_messages(self):
        if not self.connector.is_connected():
            return
        con = self.connector.get_connection()
        for _ in range(4):
            try:
                msg = con.recv_match(blocking=False, timeout=0.05)
                if not msg:
                    break
                t = msg.get_type()
                if t == "VFR_HUD":
                    self._process_vfr_hud_fresh(msg)
                elif t == "GPS_RAW_INT":
                    self._process_gps_raw_fresh(msg)
                elif t == "SYS_STATUS":
                    self._process_sys_status_fresh(msg)
                elif t == "GLOBAL_POSITION_INT":
                    self._process_global_position_fresh(msg)
                elif t == "SCALED_PRESSURE":
                    self._process_scaled_pressure_fresh(msg)
                elif t == "ATTITUDE":
                    self._process_attitude_fresh(msg)
            except Exception as e:
                print(f"Error processing message: {e}")
                break

    def _quick_armed_check(self):
        if not self.connector.is_connected():
            return
        try:
            con = self.connector.get_connection()
            msg = con.recv_match(type="HEARTBEAT", blocking=True, timeout=0.5)
            if msg:
                self.status_data["flight"]["armed"] = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                self.status_data["flight"]["mode"] = mavutil.mode_string_v10(msg)
                self.status_data["flight"]["armable"] = msg.system_status == mavutil.mavlink.MAV_STATE_STANDBY
                self.connection_health["last_heartbeat"] = time.time()
                self.connection_health["heartbeat_count"] += 1
                self.connection_health["connection_stable"] = True
        except Exception as e:
            print(f"Error in armed check: {e}")
            self.connection_health["missed_heartbeats"] += 1

    def _update_disconnected_status(self):
        self.status_data["system"]["connected"] = False
        self.status_data["flight"]["armed"] = False
        self.status_data["flight"]["mode"] = "DISCONNECTED"
        self.status_data["timestamp"] = time.time()
        self.connection_health["connection_stable"] = False

    def _update_system_status(self):
        self.status_data["system"]["connected"] = self.connector.is_connected()
        self.status_data["system"]["connection_type"] = getattr(self.connector, "connection_string", "unknown")
        self.status_data["system"]["target_system"] = getattr(self.connector, "target_system", 0)
        self.status_data["system"]["last_heartbeat"] = self.connection_health["last_heartbeat"]
        self.status_data["system"]["uptime"] = time.time() - self.status_data["system"]["boot_time"]
        if self.connection_health["heartbeat_count"] > 0:
            elapsed = max(1.0, time.time() - self.status_data["system"]["boot_time"])
            self.status_data["system"]["heartbeat_rate"] = self.connection_health["heartbeat_count"] / elapsed
        if self.connection_health["connection_stable"]:
            if self.connection_health["missed_heartbeats"] < 3:
                self.status_data["system"]["connection_quality"] = "EXCELLENT"
            elif self.connection_health["missed_heartbeats"] < 10:
                self.status_data["system"]["connection_quality"] = "GOOD"
            else:
                self.status_data["system"]["connection_quality"] = "POOR"
        else:
            self.status_data["system"]["connection_quality"] = "DISCONNECTED"

    # ---------------- Public getters ----------------
    def get_complete_status(self) -> Dict[str, Any]:
        self._fetch_fresh_status()
        self.status_data["pre_arm_checks"]["connection"] = {
            "status": "PASS" if self.connector.is_connected() else "FAIL",
            "message": f"Connection: {self.status_data['system']['connection_quality']}",
        }
        return self.status_data.copy()

    def get_flight_status(self) -> Dict[str, Any]:
        self._quick_armed_check()
        return self.status_data["flight"].copy()

    def get_gps_status(self) -> Dict[str, Any]:
        if self.connector.is_connected():
            try:
                con = self.connector.get_connection()
                msg = con.recv_match(type="GPS_RAW_INT", blocking=True, timeout=1.0)
                if msg:
                    self._process_gps_raw_fresh(msg)
            except Exception as e:
                print(f"Error getting fresh GPS data: {e}")
        return self.status_data["gps"].copy()

    def get_battery_status(self) -> Dict[str, Any]:
        if self.connector.is_connected():
            try:
                con = self.connector.get_connection()
                msg = con.recv_match(type="SYS_STATUS", blocking=True, timeout=1.0)
                if msg:
                    self._process_sys_status_fresh(msg)
            except Exception as e:
                print(f"Error getting fresh battery data: {e}")
        return self.status_data["battery"].copy()

    def get_altitude_status(self) -> Dict[str, Any]:
        """Return a consolidated altitude view with sources and timestamps."""
        # Try to force a quick GLOBAL_POSITION_INT pull for current height
        if self.connector.is_connected():
            try:
                con = self.connector.get_connection()
                con.mav.command_long_send(
                    con.target_system, con.target_component,
                    mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
                    mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 0, 0, 0, 0, 0, 0
                )
                msg = con.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=1.0)
                if msg:
                    self._process_global_position_fresh(msg)
            except Exception as e:
                print(f"Error refreshing altitude: {e}")

        loc = self.status_data["location"]
        baro = self.status_data["sensors"]["barometer"]
        return {
            "current_height_m": loc["current_height_m"],
            "height_source": loc["height_source"],
            "relative_alt_m": loc["altitude_relative"],
            "msl_alt_m": loc["altitude_msl"],
            "baro_alt_m": baro["altitude_baro_m"],
            "baro_pressure_hpa": baro["pressure_hpa"],
            "baro_status": baro["status"],
            "timestamps": {
                "global_position": self._t_last_global_position,
                "scaled_pressure": self._t_last_scaled_pressure,
            },
        }

    def get_compass_status(self) -> Dict[str, Any]:
        """Return compass health and heading snapshot."""
        # Ensure we have heading
        if self.connector.is_connected():
            try:
                con = self.connector.get_connection()
                con.mav.command_long_send(
                    con.target_system, con.target_component,
                    mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
                    mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 0, 0, 0, 0, 0, 0
                )
                msg = con.recv_match(type=["GLOBAL_POSITION_INT", "ATTITUDE"], blocking=True, timeout=1.0)
                if msg:
                    if msg.get_type() == "GLOBAL_POSITION_INT":
                        self._process_global_position_fresh(msg)
                    else:
                        self._process_attitude_fresh(msg)
            except Exception as e:
                print(f"Error refreshing compass: {e}")

        mag = self.status_data["sensors"]["magnetometer"]
        return {
            "healthy": mag["healthy"],
            "status": mag["status"],
            "heading_deg": self.status_data["location"]["heading_deg"],
        }

    def get_pre_arm_checks(self) -> Dict[str, Any]:
        self._fetch_fresh_status()
        self.status_data["pre_arm_checks"]["connection"] = {
            "status": "PASS" if self.connector.is_connected() else "FAIL",
            "message": "Connected" if self.connector.is_connected() else "Disconnected",
        }
        return self.status_data["pre_arm_checks"].copy()

    def get_current_mode(self) -> str:
        self._quick_armed_check()
        return self.status_data["flight"]["mode"]

    def is_armed(self) -> bool:
        self._quick_armed_check()
        return self.status_data["flight"]["armed"]

    def get_connection_health(self) -> Dict[str, Any]:
        return {
            "stable": self.connection_health["connection_stable"],
            "heartbeat_count": self.connection_health["heartbeat_count"],
            "missed_heartbeats": self.connection_health["missed_heartbeats"],
            "heartbeat_rate": self.status_data["system"]["heartbeat_rate"],
            "quality": self.status_data["system"]["connection_quality"],
            "last_heartbeat_age": time.time() - self.connection_health["last_heartbeat"] if self.connection_health["last_heartbeat"] > 0 else 0,
        }

    def get_health_summary(self) -> Dict[str, Any]:
        health = {
            "overall": "UNKNOWN",
            "systems": {
                "connection": "PASS" if self.connector.is_connected() else "FAIL",
                "gps": self.status_data["pre_arm_checks"]["gps"]["status"],
                "battery": self.status_data["pre_arm_checks"]["battery"]["status"],
                "barometer": self.status_data["pre_arm_checks"]["barometer"]["status"],
                "compass": self.status_data["pre_arm_checks"]["compass"]["status"],
                "armed_status": "ARMED" if self.status_data["flight"]["armed"] else "DISARMED",
            },
            "errors": len(self.status_data["system"]["errors"]),
            "warnings": len(self.status_data["system"]["warnings"]),
            "last_update": self.last_update,
            "connection_health": self.get_connection_health(),
        }
        if health["systems"]["connection"] == "FAIL":
            health["overall"] = "CRITICAL"
        elif any(status == "FAIL" for k, status in health["systems"].items() if k != "armed_status"):
            health["overall"] = "WARNING"
        elif health["errors"] > 0:
            health["overall"] = "WARNING"
        else:
            health["overall"] = "HEALTHY"
        return health

    def force_status_update(self) -> Dict[str, Any]:
        try:
            fresh = self._fetch_fresh_status()
            return {
                "status": "success",
                "message": "Fresh status updated",
                "timestamp": time.time(),
                "armed": self.status_data["flight"]["armed"],
                "mode": self.status_data["flight"]["mode"],
                "connected": self.status_data["system"]["connected"],
                "gps_sats": self.status_data["gps"]["satellites_visible"],
                "battery_voltage": self.status_data["battery"]["voltage"],
                "fresh_data_received": fresh,
            }
        except Exception as e:
            return {"status": "error", "message": f"Status update failed: {e}", "timestamp": time.time()}

    def reset_connection_health(self):
        self.connection_health = {
            "last_heartbeat": 0.0,
            "heartbeat_count": 0,
            "missed_heartbeats": 0,
            "connection_stable": False,
        }
        print("🔄 Connection health counters reset")

    def get_quick_status(self) -> Dict[str, Any]:
        if not self.connector.is_connected():
            return {"connected": False, "armed": False, "mode": "DISCONNECTED", "timestamp": time.time()}
        try:
            self._quick_armed_check()
            return {
                "connected": True,
                "armed": self.status_data["flight"]["armed"],
                "mode": self.status_data["flight"]["mode"],
                "armable": self.status_data["flight"]["armable"],
                "gps_sats": self.status_data["gps"]["satellites_visible"],
                "battery_voltage": self.status_data["battery"]["voltage"],
                "current_height_m": self.status_data["location"]["current_height_m"],
                "heading_deg": self.status_data["location"]["heading_deg"],
                "timestamp": time.time(),
            }
        except Exception as e:
            print(f"Quick status error: {e}")
            return {"connected": True, "armed": False, "mode": "ERROR", "error": str(e), "timestamp": time.time()}

    # ---------------- Inline FastAPI endpoints ----------------
    def build_router(self) -> "APIRouter":
        """
        Returns an APIRouter bound to this instance under /status:
          GET  /status/quick           -> get_quick_status
          POST /status/complete        -> get_complete_status
          GET  /status/gps             -> get_gps_status
          GET  /status/battery         -> get_battery_status
          GET  /status/altitude        -> get_altitude_status
          GET  /status/compass         -> get_compass_status
          GET  /status/prearm          -> get_pre_arm_checks
          GET  /status/health          -> get_health_summary
          POST /status/force           -> force_status_update
          POST /status/reset_health    -> reset_connection_health
          GET  /status/connection      -> get_connection_health
        """
        if not FASTAPI_AVAILABLE:
            raise RuntimeError("fastapi is not installed; cannot build router")

        router = APIRouter(prefix="/status", tags=["Status"])

        @router.get("/quick")
        async def status_quick():
            return self.get_quick_status()

        @router.post("/complete")
        async def status_complete():
            return self.get_complete_status()

        @router.get("/gps")
        async def status_gps():
            return self.get_gps_status()

        @router.get("/battery")
        async def status_battery():
            return self.get_battery_status()

        @router.get("/altitude")
        async def status_altitude():
            # Always attempt a quick refresh of GLOBAL_POSITION_INT to ensure latest AGL
            return self.get_altitude_status()

        @router.get("/compass")
        async def status_compass():
            # Returns magnetometer health plus best-available heading
            return self.get_compass_status()

        @router.get("/prearm")
        async def status_prearm():
            return self.get_pre_arm_checks()

        @router.get("/health")
        async def status_health():
            return self.get_health_summary()

        @router.post("/force")
        async def status_force():
            return self.force_status_update()

        @router.post("/reset_health")
        async def status_reset_health():
            self.reset_connection_health()
            return {"status": "success", "message": "Connection health counters reset"}

        @router.get("/connection")
        async def status_connection():
            return self.get_connection_health()

        return router
