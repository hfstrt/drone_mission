"""
Guided Mission Controller

Handles guided mode operations with real-time waypoint navigation,
go-to commands, and interactive flight control.
"""

from pymavlink import mavutil
import time
import math
from typing import Dict, Any, List, Optional, Tuple
from connect import DroneConnector

class GuidedMission:
    def __init__(self, connector: DroneConnector):
        self.connector = connector
        self.guided_active = False
        self.current_target = None
        self.target_reached_threshold = 2.0  # meters
        self.target_altitude = 10.0  # default altitude
        self.flight_speed = 5.0  # m/s

        # Navigation history
        self.navigation_history = []
        self.waypoint_queue = []

        # Real-time status
        self.guided_status = "IDLE"  # IDLE, ACTIVE, NAVIGATING, HOLDING, ERROR

    def enter_guided_mode(self) -> Dict[str, Any]:
        """Enter guided mode"""
        if not self.connector.is_connected():
            return {
                "status": "error",
                "message": "Not connected to drone"
            }

        try:
            connection = self.connector.get_connection()

            # Set GUIDED mode
            connection.mav.set_mode_send(
                connection.target_system,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                4  # GUIDED mode
            )

            # Wait for mode confirmation
            time.sleep(1.0)

            self.guided_active = True
            self.guided_status = "ACTIVE"

            return {
                "status": "success",
                "message": "Entered guided mode",
                "guided_status": self.guided_status
            }

        except Exception as e:
            return {
                "status": "error",
                "message": f"Failed to enter guided mode: {e}"
            }

    def exit_guided_mode(self) -> Dict[str, Any]:
        """Exit guided mode"""
        try:
            connection = self.connector.get_connection()

            # Set LOITER mode
            connection.mav.set_mode_send(
                connection.target_system,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                5  # LOITER mode
            )

            self.guided_active = False
            self.guided_status = "IDLE"
            self.current_target = None

            return {
                "status": "success",
                "message": "Exited guided mode",
                "guided_status": self.guided_status
            }

        except Exception as e:
            return {
                "status": "error",
                "message": f"Failed to exit guided mode: {e}"
            }

    def goto_location(self, lat: float, lon: float, alt: float = None) -> Dict[str, Any]:
        """Navigate to specific GPS coordinates"""
        if not self.guided_active:
            return {
                "status": "error",
                "message": "Not in guided mode"
            }

        try:
            connection = self.connector.get_connection()

            # Use current altitude if not specified
            if alt is None:
                alt = self.target_altitude

            # Send position target
            connection.mav.set_position_target_global_int_send(
                0,  # time_boot_ms
                connection.target_system,
                connection.target_component,
                mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                0b0000111111111000,  # position only
                int(lat * 1e7),
                int(lon * 1e7),
                alt,
                0, 0, 0,  # velocity
                0, 0, 0,  # acceleration
                0, 0      # yaw, yaw_rate
            )

            self.current_target = {
                "lat": lat,
                "lon": lon,
                "alt": alt,
                "timestamp": time.time()
            }

            self.guided_status = "NAVIGATING"

            # Add to navigation history
            self.navigation_history.append({
                "target": self.current_target.copy(),
                "command": "GOTO",
                "timestamp": time.time()
            })

            return {
                "status": "success",
                "message": f"Navigating to ({lat:.6f}, {lon:.6f}, {alt}m)",
                "target": self.current_target,
                "guided_status": self.guided_status
            }

        except Exception as e:
            return {
                "status": "error",
                "message": f"Failed to navigate to location: {e}"
            }

    def goto_relative(self, north: float, east: float, down: float) -> Dict[str, Any]:
        """Navigate to relative position (NED coordinates)"""
        if not self.guided_active:
            return {
                "status": "error",
                "message": "Not in guided mode"
            }

        try:
            connection = self.connector.get_connection()

            # Send relative position target
            connection.mav.set_position_target_local_ned_send(
                0,  # time_boot_ms
                connection.target_system,
                connection.target_component,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                0b0000111111111000,  # position only
                north, east, down,   # position
                0, 0, 0,            # velocity
                0, 0, 0,            # acceleration
                0, 0                # yaw, yaw_rate
            )

            self.current_target = {
                "north": north,
                "east": east,
                "down": down,
                "timestamp": time.time(),
                "type": "relative"
            }

            self.guided_status = "NAVIGATING"

            return {
                "status": "success",
                "message": f"Navigating relative: N={north}m, E={east}m, D={down}m",
                "target": self.current_target,
                "guided_status": self.guided_status
            }

        except Exception as e:
            return {
                "status": "error",
                "message": f"Failed to navigate to relative position: {e}"
            }

    def set_velocity(self, vx: float, vy: float, vz: float) -> Dict[str, Any]:
        """Set velocity in body frame"""
        if not self.guided_active:
            return {
                "status": "error",
                "message": "Not in guided mode"
            }

        try:
            connection = self.connector.get_connection()

            # Send velocity target
            connection.mav.set_position_target_local_ned_send(
                0,  # time_boot_ms
                connection.target_system,
                connection.target_component,
                mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
                0b0000111111000111,  # velocity only
                0, 0, 0,            # position (ignored)
                vx, vy, vz,         # velocity
                0, 0, 0,            # acceleration
                0, 0                # yaw, yaw_rate
            )

            return {
                "status": "success",
                "message": f"Velocity set: vx={vx}, vy={vy}, vz={vz}",
                "velocity": {"vx": vx, "vy": vy, "vz": vz}
            }

        except Exception as e:
            return {
                "status": "error",
                "message": f"Failed to set velocity: {e}"
            }

    def hold_position(self) -> Dict[str, Any]:
        """Hold current position"""
        if not self.guided_active:
            return {
                "status": "error",
                "message": "Not in guided mode"
            }

        try:
            connection = self.connector.get_connection()

            # Send zero velocity to hold position
            connection.mav.set_position_target_local_ned_send(
                0,  # time_boot_ms
                connection.target_system,
                connection.target_component,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                0b0000111111000111,  # velocity only
                0, 0, 0,            # position (ignored)
                0, 0, 0,            # zero velocity
                0, 0, 0,            # acceleration
                0, 0                # yaw, yaw_rate
            )

            self.guided_status = "HOLDING"

            return {
                "status": "success",
                "message": "Holding position",
                "guided_status": self.guided_status
            }

        except Exception as e:
            return {
                "status": "error",
                "message": f"Failed to hold position: {e}"
            }

    def takeoff_guided(self, altitude: float = 10.0) -> Dict[str, Any]:
        """Takeoff in guided mode"""
        try:
            connection = self.connector.get_connection()

            # Send takeoff command
            connection.mav.command_long_send(
                connection.target_system,
                connection.target_component,
                mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                0,
                0,        # param1 (pitch)
                0,        # param2
                0,        # param3
                0,        # param4 (yaw)
                0,        # param5 (lat)
                0,        # param6 (lon)
                altitude  # param7 (altitude)
            )

            self.target_altitude = altitude
            self.guided_status = "NAVIGATING"

            return {
                "status": "success",
                "message": f"Taking off to {altitude}m",
                "target_altitude": altitude
            }

        except Exception as e:
            return {
                "status": "error",
                "message": f"Takeoff failed: {e}"
            }

    def land_guided(self) -> Dict[str, Any]:
        """Land in guided mode"""
        try:
            connection = self.connector.get_connection()

            # Send land command
            connection.mav.command_long_send(
                connection.target_system,
                connection.target_component,
                mavutil.mavlink.MAV_CMD_NAV_LAND,
                0,
                0, 0, 0, 0, 0, 0, 0
            )

            self.guided_status = "LANDING"

            return {
                "status": "success",
                "message": "Landing initiated",
                "guided_status": self.guided_status
            }

        except Exception as e:
            return {
                "status": "error",
                "message": f"Landing failed: {e}"
            }

    def set_flight_speed(self, speed: float) -> Dict[str, Any]:
        """Set flight speed for guided mode"""
        try:
            connection = self.connector.get_connection()

            # Send speed command
            connection.mav.command_long_send(
                connection.target_system,
                connection.target_component,
                mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
                0,
                0,      # speed type (0=airspeed, 1=ground speed)
                speed,  # speed value
                -1,     # throttle (-1 = no change)
                0, 0, 0, 0
            )

            self.flight_speed = speed

            return {
                "status": "success",
                "message": f"Flight speed set to {speed} m/s",
                "flight_speed": speed
            }

        except Exception as e:
            return {
                "status": "error",
                "message": f"Failed to set flight speed: {e}"
            }

    def add_to_queue(self, lat: float, lon: float, alt: float = None) -> Dict[str, Any]:
        """Add waypoint to navigation queue"""
        if alt is None:
            alt = self.target_altitude

        waypoint = {
            "lat": lat,
            "lon": lon,
            "alt": alt,
            "timestamp": time.time()
        }

        self.waypoint_queue.append(waypoint)

        return {
            "status": "success",
            "message": f"Waypoint added to queue ({len(self.waypoint_queue)} total)",
            "waypoint": waypoint,
            "queue_length": len(self.waypoint_queue)
        }

    def execute_queue(self) -> Dict[str, Any]:
        """Execute all waypoints in queue"""
        if not self.waypoint_queue:
            return {
                "status": "error",
                "message": "Queue is empty"
            }

        try:
            # Start with first waypoint
            waypoint = self.waypoint_queue.pop(0)
            result = self.goto_location(waypoint["lat"], waypoint["lon"], waypoint["alt"])

            return {
                "status": "success",
                "message": f"Executing queue - {len(self.waypoint_queue)} waypoints remaining",
                "current_target": waypoint,
                "queue_remaining": len(self.waypoint_queue),
                "goto_result": result
            }

        except Exception as e:
            return {
                "status": "error",
                "message": f"Failed to execute queue: {e}"
            }

    def clear_queue(self) -> Dict[str, Any]:
        """Clear waypoint queue"""
        queue_length = len(self.waypoint_queue)
        self.waypoint_queue.clear()

        return {
            "status": "success",
            "message": f"Queue cleared ({queue_length} waypoints removed)",
            "queue_length": 0
        }

    def get_guided_status(self) -> Dict[str, Any]:
        """Get current guided mode status"""
        return {
            "guided_active": self.guided_active,
            "guided_status": self.guided_status,
            "current_target": self.current_target,
            "target_altitude": self.target_altitude,
            "flight_speed": self.flight_speed,
            "waypoint_queue": self.waypoint_queue,
            "queue_length": len(self.waypoint_queue),
            "navigation_history": self.navigation_history[-10:],  # Last 10 entries
            "target_reached_threshold": self.target_reached_threshold
        }

    def calculate_distance_to_target(self, current_lat: float, current_lon: float) -> float:
        """Calculate distance to current target"""
        if not self.current_target or self.current_target.get("type") == "relative":
            return 0.0

        return self._calculate_distance(
            current_lat, current_lon,
            self.current_target["lat"], self.current_target["lon"]
        )

    def _calculate_distance(self, lat1: float, lon1: float, lat2: float, lon2: float) -> float:
        """Calculate distance between two GPS coordinates"""
        R = 6371000  # Earth's radius in meters

        phi1 = math.radians(lat1)
        phi2 = math.radians(lat2)
        delta_phi = math.radians(lat2 - lat1)
        delta_lambda = math.radians(lon2 - lon1)

        a = (math.sin(delta_phi/2) * math.sin(delta_phi/2) +
             math.cos(phi1) * math.cos(phi2) *
             math.sin(delta_lambda/2) * math.sin(delta_lambda/2))
        c = 2 * math.atan2(math.sqrt(a), math.sqrt(1-a))

        return R * c
