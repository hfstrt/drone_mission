"""
Auto Mission Controller (AUTO only, with inline FastAPI endpoints)

- AUTO: Upload mission to FC and run in AUTO mode
- No GUIDED support in this version
- Inline FastAPI router exposes /mission/* endpoints without a separate routes file
"""

from typing import List, Dict, Any, Optional
import time
from pymavlink import mavutil

# Optional FastAPI dependencies for inline endpoints
try:
    from fastapi import APIRouter, HTTPException
    from pydantic import BaseModel
    FASTAPI_AVAILABLE = True
except Exception:
    FASTAPI_AVAILABLE = False

# Local imports (match your features package layout)
from connect import DroneConnector
from arm import DroneArmer
from mod import ModeController
from throttle import ThrottleController


class AutoMission:
    def __init__(
            self,
            connector: DroneConnector,
            armer: Optional[DroneArmer] = None,
            mode_controller: Optional[ModeController] = None,
            throttle_controller: Optional[ThrottleController] = None,
    ):
        self.connector = connector
        self.armer = armer or DroneArmer(connector)
        self.mode = mode_controller or ModeController(connector)
        self.throttle = throttle_controller or ThrottleController(connector)

        # External code expects this list to exist and be readable
        self.waypoints: List[Dict[str, Any]] = []

        # AUTO runtime state
        self._mission_uploaded = False
        self._mission_active = False
        self._last_upload_error: Optional[str] = None
        self._last_start_error: Optional[str] = None

    # ---------------- Mission authoring ----------------
    def clear_mission(self) -> Dict[str, Any]:
        self.waypoints.clear()
        self._mission_uploaded = False
        try:
            if self.connector.is_connected():
                con = self.connector.get_connection()
                con.mav.mission_clear_all_send(con.target_system, con.target_component)
        except Exception as e:
            # Clearing on FC is best‑effort; still clear local cache
            return {"status": "warning", "message": f"Local mission cleared, FC clear error: {e}", "total_waypoints": 0}
        return {"status": "success", "message": "Mission cleared", "total_waypoints": 0}

    def add_waypoint(
            self,
            lat: float,
            lon: float,
            alt: float,
            action: str = "WAYPOINT",
            speed: float = 5.0,
            loiter_time: float = 0.0,
    ) -> Dict[str, Any]:
        wp = {
            "lat": float(lat),
            "lon": float(lon),
            "alt": float(alt),
            "action": str(action).upper(),
            "speed": float(speed),
            "loiter_time": float(loiter_time),
        }
        self.waypoints.append(wp)
        self._mission_uploaded = False
        return {
            "status": "success",
            "message": f"Waypoint added: {wp['action']} @ ({wp['lat']:.6f},{wp['lon']:.6f},{wp['alt']}m)",
            "total_waypoints": len(self.waypoints),
        }

    # ---------------- Upload to FC (AUTO only) ----------------
    def upload_mission(self, timeout: float = 10.0) -> Dict[str, Any]:
        if not self.connector.is_connected():
            return {"status": "error", "message": "Not connected"}

        if not self.waypoints:
            return {"status": "error", "message": "No waypoints to upload"}

        try:
            con = self.connector.get_connection()

            # Clear any existing mission
            con.mav.mission_clear_all_send(con.target_system, con.target_component)

            # Tell FC how many items will be uploaded
            con.mav.mission_count_send(
                con.target_system,
                con.target_component,
                len(self.waypoints),
                mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
            )

            sent = 0
            start = time.time()
            while time.time() - start < timeout and sent < len(self.waypoints):
                req = con.recv_match(
                    type=["MISSION_REQUEST_INT", "MISSION_REQUEST"],
                    blocking=True,
                    timeout=1.0,
                )
                if not req:
                    continue

                if req.get_type() == "MISSION_REQUEST_INT":
                    seq = req.seq
                    wp = self.waypoints[seq]
                    frame = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
                    command = self._command_for_action(wp["action"])

                    con.mav.mission_item_int_send(
                        con.target_system,
                        con.target_component,
                        seq,
                        frame,
                        command,
                        0,          # current
                        1,          # autocontinue
                        wp.get("loiter_time", 0.0),   # param1 (loiter / hold time)
                        0,          # param2
                        0,          # param3
                        wp.get("speed", 0.0),  # param4 (use as desired speed hint)
                        int(wp["lat"] * 1e7),
                        int(wp["lon"] * 1e7),
                        float(wp["alt"]),
                        mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
                    )
                    sent += 1
                else:
                    # Older stacks may ask with MISSION_REQUEST; respond with MISSION_ITEM
                    seq = req.seq
                    wp = self.waypoints[seq]
                    frame = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT
                    command = self._command_for_action(wp["action"])
                    con.mav.mission_item_send(
                        con.target_system,
                        con.target_component,
                        seq,
                        frame,
                        command,
                        0,
                        1,
                        wp.get("loiter_time", 0.0),
                        0,
                        0,
                        wp.get("speed", 0.0),
                        float(wp["lat"]),
                        float(wp["lon"]),
                        float(wp["alt"]),
                        mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
                    )
                    sent += 1

            # Wait for ack
            ack = con.recv_match(type=["MISSION_ACK"], blocking=True, timeout=2.0)
            if not ack:
                self._mission_uploaded = sent == len(self.waypoints)
            else:
                self._mission_uploaded = ack.type in (
                    mavutil.mavlink.MAV_MISSION_ACCEPTED,
                    getattr(mavutil.mavlink, "MAV_MISSION_ACCEPTED_ENUM_END", 0),
                )

            if not self._mission_uploaded:
                self._last_upload_error = "Mission upload did not complete or was not acknowledged"
                return {"status": "error", "message": self._last_upload_error, "sent": sent, "total": len(self.waypoints)}

            return {
                "status": "success",
                "message": f"Mission uploaded: {len(self.waypoints)} items",
                "waypoints_uploaded": len(self.waypoints),
                "mission_status": "READY",
            }
        except Exception as e:
            self._last_upload_error = str(e)
            return {"status": "error", "message": f"Upload failed: {e}"}

    # ---------------- Start / Pause / Resume / Stop (AUTO only) ----------------
    def start_mission(self) -> Dict[str, Any]:
        if not self.connector.is_connected():
            return {"status": "error", "message": "Not connected"}

        if not self._mission_uploaded:
            return {"status": "error", "message": "Mission not uploaded"}

        try:
            # Arm first (prefer smart_arm)
            arm_result = self.armer.smart_arm()
            if arm_result.get("status") != "success":
                # Try the simpler method once as a fallback
                arm_result = self.armer.simple_arm()

            if arm_result.get("status") != "success":
                self._last_start_error = arm_result.get("message", "Arming failed")
                return {"status": "error", "message": self._last_start_error, "arming": arm_result}

            # Switch to AUTO
            mode_result = self.mode.set_mode("AUTO")
            if mode_result.get("status") != "success":
                self._last_start_error = mode_result.get("message", "Mode change failed")
                return {"status": "error", "message": self._last_start_error, "mode_change": mode_result}

            # Optionally nudge throttle if needed (kept conservative)
            try:
                self.throttle.auto_ramp_enabled = True
                self.throttle.set_throttle(max(self.throttle.min_throttle, 1100))
            except Exception:
                pass

            # Start mission at item 0 if FC requires explicit command
            con = self.connector.get_connection()
            try:
                con.mav.command_long_send(
                    con.target_system,
                    con.target_component,
                    mavutil.mavlink.MAV_CMD_MISSION_START,
                    0,
                    0,  # first item
                    0,  # last item (0 = all)
                    0, 0, 0, 0, 0,
                )
            except Exception:
                # Some stacks auto‑start in AUTO; ignore if unsupported
                pass

            self._mission_active = True
            return {
                "status": "success",
                "message": "Mission started",
                "mission_status": "ACTIVE",
                "total_waypoints": len(self.waypoints),
            }
        except Exception as e:
            self._last_start_error = str(e)
            return {"status": "error", "message": f"Failed to start mission: {e}"}

    def pause_mission(self) -> Dict[str, Any]:
        # Pause by switching to LOITER (or BRAKE if preferred)
        result = self.mode.set_mode("LOITER")
        if result.get("status") == "success":
            self._mission_active = False
            return {"status": "success", "message": "Mission paused", "mission_status": "PAUSED"}
        return {"status": "error", "message": result.get("message", "Pause failed")}

    def resume_mission(self) -> Dict[str, Any]:
        result = self.mode.set_mode("AUTO")
        if result.get("status") == "success":
            self._mission_active = True
            return {"status": "success", "message": "Mission resumed", "mission_status": "ACTIVE"}
        return {"status": "error", "message": result.get("message", "Resume failed")}

    def stop_mission(self) -> Dict[str, Any]:
        # Stop mission by switching to RTL for safety
        result = self.mode.set_mode("RTL")
        try:
            self.throttle.stop_throttle_override()
        except Exception:
            pass
        self._mission_active = False
        if result.get("status") == "success":
            return {"status": "success", "message": "Mission stopped", "mission_status": "ABORTED"}
        return {"status": "error", "message": result.get("message", "Stop failed")}

    # ---------------- Status ----------------
    def get_mission_status(self) -> Dict[str, Any]:
        mode = self.mode.get_current_mode()
        return {
            "mission_status": "ACTIVE" if self._mission_active and mode == "AUTO" else ("PAUSED" if mode in ("LOITER", "BRAKE") else "IDLE"),
            "mission_active": self._mission_active,
            "current_waypoint": 0,  # Real index tracking would read NAV controller state
            "total_waypoints": len(self.waypoints),
            "waypoints": self.waypoints,
            "mission_stats": {
                "distance_traveled": 0.0,
                "time_elapsed": 0.0,
                "average_speed": 0.0,
                "waypoints_completed": 0,
                "battery_consumed": 0.0,
            },
            "mission_time": 0,
            "last_upload_error": self._last_upload_error,
            "last_start_error": self._last_start_error,
        }

    # ---------------- Internals ----------------
    def _command_for_action(self, action: str) -> int:
        a = action.upper()
        if a == "TAKEOFF":
            return mavutil.mavlink.MAV_CMD_NAV_TAKEOFF
        if a == "LAND":
            return mavutil.mavlink.MAV_CMD_NAV_LAND
        if a in ("WAYPOINT", "WP"):
            return mavutil.mavlink.MAV_CMD_NAV_WAYPOINT
        if a == "LOITER":
            return mavutil.mavlink.MAV_CMD_NAV_LOITER_TIME
        # Default to waypoint
        return mavutil.mavlink.MAV_CMD_NAV_WAYPOINT

    # Called by app shutdown
    def stop_mission_monitoring(self):
        # public-friendly name
        try:
            self.throttle.stop_throttle_override()
        except Exception:
            pass

    # Back-compat alias if older code references the private name
    _stop_mission_monitoring = stop_mission_monitoring

    # ---------------- Inline FastAPI endpoints (AUTO only) ----------------
    def build_router(self) -> "APIRouter":
        """
        Returns an APIRouter bound to this instance under /mission (AUTO only):
          POST /mission/waypoint          -> add_waypoint
          POST /mission/upload            -> upload_mission
          POST /mission/start             -> start_mission
          POST /mission/pause             -> pause_mission
          POST /mission/resume            -> resume_mission
          POST /mission/stop              -> stop_mission
          POST /mission/clear             -> clear_mission
          GET  /mission/status            -> get_mission_status
        """
        if not FASTAPI_AVAILABLE:
            raise RuntimeError("fastapi is not installed; cannot build router")

        router = APIRouter(prefix="/mission", tags=["Auto Mission"])

        class MissionWaypointRequest(BaseModel):
            lat: float
            lon: float
            alt: float = 10.0
            action: str = "WAYPOINT"
            speed: float = 5.0
            loiter_time: float = 0.0

        @router.post("/waypoint")
        async def mission_add_waypoint(wp: MissionWaypointRequest):
            result = self.add_waypoint(
                lat=wp.lat,
                lon=wp.lon,
                alt=wp.alt,
                action=wp.action,
                speed=wp.speed,
                loiter_time=wp.loiter_time,
            )
            if result.get("status") != "success":
                raise HTTPException(status_code=400, detail=result.get("message", "Add waypoint failed"))
            return result

        @router.post("/upload")
        async def mission_upload():
            result = self.upload_mission()
            if result.get("status") != "success":
                raise HTTPException(status_code=400, detail=result.get("message", "Upload failed"))
            return result

        @router.post("/start")
        async def mission_start():
            result = self.start_mission()
            if result.get("status") != "success":
                raise HTTPException(status_code=400, detail=result.get("message", "Start failed"))
            return result

        @router.post("/pause")
        async def mission_pause():
            result = self.pause_mission()
            if result.get("status") != "success":
                raise HTTPException(status_code=400, detail=result.get("message", "Pause failed"))
            return result

        @router.post("/resume")
        async def mission_resume():
            result = self.resume_mission()
            if result.get("status") != "success":
                raise HTTPException(status_code=400, detail=result.get("message", "Resume failed"))
            return result

        @router.post("/stop")
        async def mission_stop():
            result = self.stop_mission()
            if result.get("status") != "success":
                raise HTTPException(status_code=400, detail=result.get("message", "Stop failed"))
            return result

        @router.post("/clear")
        async def mission_clear():
            result = self.clear_mission()
            if result.get("status") not in ("success", "warning"):
                raise HTTPException(status_code=400, detail=result.get("message", "Clear failed"))
            return result

        @router.get("/status")
        async def mission_status():
            return self.get_mission_status()

        return router
