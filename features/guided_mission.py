"""
Guided Mission Controller (with inline FastAPI endpoints)

- Real-time waypoint navigation, go-to commands, velocity and hold
- Inline FastAPI router exposes guided endpoints without a separate routes file
"""

from pymavlink import mavutil
import time
import math
from typing import Dict, Any, List, Optional, Tuple
from connect import DroneConnector

# Optional FastAPI
try:
    from fastapi import APIRouter, HTTPException
    from pydantic import BaseModel
    FASTAPI_AVAILABLE = True
except Exception:
    FASTAPI_AVAILABLE = False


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
        self.guided_status = "IDLE"  # IDLE, ACTIVE, NAVIGATING, HOLDING, LANDING, ERROR

    # ---------------- Core guided control ----------------
    def enter_guided_mode(self) -> Dict[str, Any]:
        if not self.connector.is_connected():
            return {"status": "error", "message": "Not connected to drone"}

        try:
            connection = self.connector.get_connection()
            connection.mav.set_mode_send(
                connection.target_system,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                4  # GUIDED mode
            )
            time.sleep(1.0)
            self.guided_active = True
            self.guided_status = "ACTIVE"
            return {"status": "success", "message": "Entered guided mode", "guided_status": self.guided_status}
        except Exception as e:
            return {"status": "error", "message": f"Failed to enter guided mode: {e}"}

    def exit_guided_mode(self) -> Dict[str, Any]:
        try:
            connection = self.connector.get_connection()
            connection.mav.set_mode_send(
                connection.target_system,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                5  # LOITER mode
            )
            self.guided_active = False
            self.guided_status = "IDLE"
            self.current_target = None
            return {"status": "success", "message": "Exited guided mode", "guided_status": self.guided_status}
        except Exception as e:
            return {"status": "error", "message": f"Failed to exit guided mode: {e}"}

    # ---------------- Navigation ----------------
    def goto_location(self, lat: float, lon: float, alt: Optional[float] = None) -> Dict[str, Any]:
        if not self.guided_active:
            return {"status": "error", "message": "Not in guided mode"}

        try:
            connection = self.connector.get_connection()
            if alt is None:
                alt = self.target_altitude

            connection.mav.set_position_target_global_int_send(
                0,
                connection.target_system,
                connection.target_component,
                mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                0b0000111111111000,  # position only
                int(lat * 1e7),
                int(lon * 1e7),
                float(alt),
                0, 0, 0,
                0, 0, 0,
                0, 0
            )

            self.current_target = {"lat": lat, "lon": lon, "alt": float(alt), "timestamp": time.time()}
            self.guided_status = "NAVIGATING"
            self.navigation_history.append({"target": self.current_target.copy(), "command": "GOTO", "timestamp": time.time()})
            return {"status": "success", "message": f"Navigating to ({lat:.6f}, {lon:.6f}, {alt}m)", "target": self.current_target, "guided_status": self.guided_status}
        except Exception as e:
            return {"status": "error", "message": f"Failed to navigate to location: {e}"}

    def goto_relative(self, north: float, east: float, down: float) -> Dict[str, Any]:
        if not self.guided_active:
            return {"status": "error", "message": "Not in guided mode"}

        try:
            connection = self.connector.get_connection()
            connection.mav.set_position_target_local_ned_send(
                0,
                connection.target_system,
                connection.target_component,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                0b0000111111111000,  # position only
                float(north), float(east), float(down),
                0, 0, 0,
                0, 0, 0,
                0, 0
            )
            self.current_target = {"north": float(north), "east": float(east), "down": float(down), "timestamp": time.time(), "type": "relative"}
            self.guided_status = "NAVIGATING"
            return {"status": "success", "message": f"Navigating relative: N={north}m, E={east}m, D={down}m", "target": self.current_target, "guided_status": self.guided_status}
        except Exception as e:
            return {"status": "error", "message": f"Failed to navigate to relative position: {e}"}

    def set_velocity(self, vx: float, vy: float, vz: float) -> Dict[str, Any]:
        if not self.guided_active:
            return {"status": "error", "message": "Not in guided mode"}

        try:
            connection = self.connector.get_connection()
            connection.mav.set_position_target_local_ned_send(
                0,
                connection.target_system,
                connection.target_component,
                mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
                0b0000111111000111,  # velocity only
                0, 0, 0,
                float(vx), float(vy), float(vz),
                0, 0, 0,
                0, 0
            )
            return {"status": "success", "message": f"Velocity set: vx={vx}, vy={vy}, vz={vz}", "velocity": {"vx": vx, "vy": vy, "vz": vz}}
        except Exception as e:
            return {"status": "error", "message": f"Failed to set velocity: {e}"}

    def hold_position(self) -> Dict[str, Any]:
        if not self.guided_active:
            return {"status": "error", "message": "Not in guided mode"}

        try:
            connection = self.connector.get_connection()
            connection.mav.set_position_target_local_ned_send(
                0,
                connection.target_system,
                connection.target_component,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                0b0000111111000111,  # velocity only
                0, 0, 0,
                0, 0, 0,
                0, 0
            )
            self.guided_status = "HOLDING"
            return {"status": "success", "message": "Holding position", "guided_status": self.guided_status}
        except Exception as e:
            return {"status": "error", "message": f"Failed to hold position: {e}"}

    # ---------------- Flight operations ----------------
    def takeoff_guided(self, altitude: float = 10.0) -> Dict[str, Any]:
        try:
            connection = self.connector.get_connection()
            connection.mav.command_long_send(
                connection.target_system,
                connection.target_component,
                mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                0,
                0, 0, 0, 0,
                0, 0,
                float(altitude)
            )
            self.target_altitude = float(altitude)
            self.guided_status = "NAVIGATING"
            return {"status": "success", "message": f"Taking off to {altitude}m", "target_altitude": self.target_altitude}
        except Exception as e:
            return {"status": "error", "message": f"Takeoff failed: {e}"}

    def land_guided(self) -> Dict[str, Any]:
        try:
            connection = self.connector.get_connection()
            connection.mav.command_long_send(
                connection.target_system,
                connection.target_component,
                mavutil.mavlink.MAV_CMD_NAV_LAND,
                0, 0, 0, 0, 0, 0, 0, 0
            )
            self.guided_status = "LANDING"
            return {"status": "success", "message": "Landing initiated", "guided_status": self.guided_status}
        except Exception as e:
            return {"status": "error", "message": f"Landing failed: {e}"}

    def set_flight_speed(self, speed: float) -> Dict[str, Any]:
        try:
            connection = self.connector.get_connection()
            connection.mav.command_long_send(
                connection.target_system,
                connection.target_component,
                mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
                0, 1, float(speed), -1, 0, 0, 0, 0
            )
            self.flight_speed = float(speed)
            return {"status": "success", "message": f"Flight speed set to {speed} m/s", "flight_speed": self.flight_speed}
        except Exception as e:
            return {"status": "error", "message": f"Failed to set flight speed: {e}"}

    # ---------------- Queue ----------------
    def add_to_queue(self, lat: float, lon: float, alt: Optional[float] = None) -> Dict[str, Any]:
        if alt is None:
            alt = self.target_altitude
        waypoint = {"lat": float(lat), "lon": float(lon), "alt": float(alt), "timestamp": time.time()}
        self.waypoint_queue.append(waypoint)
        return {"status": "success", "message": f"Waypoint added to queue ({len(self.waypoint_queue)} total)", "waypoint": waypoint, "queue_length": len(self.waypoint_queue)}

    def execute_queue(self) -> Dict[str, Any]:
        if not self.waypoint_queue:
            return {"status": "error", "message": "Queue is empty"}
        try:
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
            return {"status": "error", "message": f"Failed to execute queue: {e}"}

    def clear_queue(self) -> Dict[str, Any]:
        count = len(self.waypoint_queue)
        self.waypoint_queue.clear()
        return {"status": "success", "message": f"Queue cleared ({count} waypoints removed)", "queue_length": 0}

    # ---------------- Status helpers ----------------
    def get_guided_status(self) -> Dict[str, Any]:
        return {
            "guided_active": self.guided_active,
            "guided_status": self.guided_status,
            "current_target": self.current_target,
            "target_altitude": self.target_altitude,
            "flight_speed": self.flight_speed,
            "waypoint_queue": self.waypoint_queue,
            "queue_length": len(self.waypoint_queue),
            "navigation_history": self.navigation_history[-10:],
            "target_reached_threshold": self.target_reached_threshold
        }

    def calculate_distance_to_target(self, current_lat: float, current_lon: float) -> float:
        if not self.current_target or self.current_target.get("type") == "relative":
            return 0.0
        return self._calculate_distance(current_lat, current_lon, self.current_target["lat"], self.current_target["lon"])

    @staticmethod
    def _calculate_distance(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
        R = 6371000.0
        phi1 = math.radians(lat1)
        phi2 = math.radians(lat2)
        dphi = math.radians(lat2 - lat1)
        dlmb = math.radians(lon2 - lon1)
        a = math.sin(dphi/2)**2 + math.cos(phi1)*math.cos(phi2)*math.sin(dlmb/2)**2
        c = 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))
        return R * c

    # ---------------- Inline FastAPI endpoints ----------------
    def build_router(self) -> "APIRouter":
        """
        Returns an APIRouter bound to this instance under /guided:
          POST /guided/enter            -> enter_guided_mode
          POST /guided/exit             -> exit_guided_mode
          POST /guided/goto             -> goto_location
          POST /guided/goto_relative    -> goto_relative
          POST /guided/velocity         -> set_velocity
          POST /guided/hold             -> hold_position
          POST /guided/takeoff          -> takeoff_guided
          POST /guided/land             -> land_guided
          POST /guided/speed            -> set_flight_speed
          POST /guided/queue/add        -> add_to_queue
          POST /guided/queue/execute    -> execute_queue
          POST /guided/queue/clear      -> clear_queue
          GET  /guided/status           -> get_guided_status
          GET  /guided/distance_to_target -> calculate_distance_to_target (query: lat, lon)
        """
        if not FASTAPI_AVAILABLE:
            raise RuntimeError("fastapi is not installed; cannot build router")

        router = APIRouter(prefix="/guided", tags=["Guided"])

        class GotoRequest(BaseModel):
            lat: float
            lon: float
            alt: Optional[float] = None

        class RelativeRequest(BaseModel):
            north: float
            east: float
            down: float

        class VelocityRequest(BaseModel):
            vx: float
            vy: float
            vz: float

        class SpeedRequest(BaseModel):
            speed: float

        @router.post("/enter")
        async def guided_enter():
            result = self.enter_guided_mode()
            if result.get("status") != "success":
                raise HTTPException(status_code=400, detail=result.get("message", "Enter guided failed"))
            return result

        @router.post("/exit")
        async def guided_exit():
            result = self.exit_guided_mode()
            if result.get("status") != "success":
                raise HTTPException(status_code=400, detail=result.get("message", "Exit guided failed"))
            return result

        @router.post("/goto")
        async def guided_goto(req: GotoRequest):
            result = self.goto_location(req.lat, req.lon, req.alt)
            if result.get("status") != "success":
                raise HTTPException(status_code=400, detail=result.get("message", "Goto failed"))
            return result

        @router.post("/goto_relative")
        async def guided_goto_relative(req: RelativeRequest):
            result = self.goto_relative(req.north, req.east, req.down)
            if result.get("status") != "success":
                raise HTTPException(status_code=400, detail=result.get("message", "Goto relative failed"))
            return result

        @router.post("/velocity")
        async def guided_velocity(req: VelocityRequest):
            result = self.set_velocity(req.vx, req.vy, req.vz)
            if result.get("status") != "success":
                raise HTTPException(status_code=400, detail=result.get("message", "Velocity set failed"))
            return result

        @router.post("/hold")
        async def guided_hold():
            result = self.hold_position()
            if result.get("status") != "success":
                raise HTTPException(status_code=400, detail=result.get("message", "Hold failed"))
            return result

        @router.post("/takeoff")
        async def guided_takeoff(req: SpeedRequest):
            result = self.takeoff_guided(req.speed) if hasattr(req, 'speed') else self.takeoff_guided()
            if result.get("status") != "success":
                raise HTTPException(status_code=400, detail=result.get("message", "Takeoff failed"))
            return result

        @router.post("/land")
        async def guided_land():
            result = self.land_guided()
            if result.get("status") != "success":
                raise HTTPException(status_code=400, detail=result.get("message", "Land failed"))
            return result

        @router.post("/speed")
        async def guided_speed(req: SpeedRequest):
            result = self.set_flight_speed(req.speed)
            if result.get("status") != "success":
                raise HTTPException(status_code=400, detail=result.get("message", "Speed set failed"))
            return result

        @router.post("/queue/add")
        async def guided_queue_add(req: GotoRequest):
            return self.add_to_queue(req.lat, req.lon, req.alt)

        @router.post("/queue/execute")
        async def guided_queue_execute():
            result = self.execute_queue()
            if result.get("status") != "success":
                raise HTTPException(status_code=400, detail=result.get("message", "Execute queue failed"))
            return result

        @router.post("/queue/clear")
        async def guided_queue_clear():
            return self.clear_queue()

        @router.get("/status")
        async def guided_status():
            return self.get_guided_status()

        @router.get("/distance_to_target")
        async def guided_distance_to_target(lat: float, lon: float):
            return {"distance_m": self.calculate_distance_to_target(lat, lon)}

        return router
