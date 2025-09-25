from fastapi import FastAPI, UploadFile, File, HTTPException
from pydantic import BaseModel
from typing import Optional, List, Union, Any
import threading
import time
import logging
import platform
import math
import json

# Import both pymavlink and dronekit with proper error handling
PYMAVLINK_AVAILABLE = False
DRONEKIT_AVAILABLE = False
mavutil: Any = None
connect: Any = None
Vehicle: Any = None
VehicleMode: Any = None

try:
    from pymavlink import mavutil
    PYMAVLINK_AVAILABLE = True
except ImportError:
    mavutil = None

try:
    from dronekit import connect, Vehicle, VehicleMode, LocationGlobalRelative, Command
    DRONEKIT_AVAILABLE = True
except ImportError:
    connect = None
    Vehicle = None
    VehicleMode = None

# Configure logging
logging.basicConfig(level=logging.INFO)
logger = logging.getLogger("drone_control")

# Enhanced FastAPI app
app = FastAPI(
    title="🚁 Advanced Drone Control & Mission API",
    description="""
    **Complete Drone Control & Advanced Mission Management System**
    
    Features:
    * **Connection Management**: Connect/disconnect via serial ports
    * **Flight Control**: Arm, disarm, takeoff, land, RTL
    * **Advanced Mission Management**: Create, upload, execute missions
    * **Guided Mission Controller**: Real-time waypoint navigation
    * **Auto Mission Support**: Traditional AUTO mode missions
    * **Real-time Telemetry**: GPS, battery, location, attitude
    * **Multiple Libraries**: PyMavlink & DroneKit support
    """,
    version="4.0.0"
)

# Add tags metadata
tags_metadata = [
    {"name": "Connection", "description": "Drone connection management"},
    {"name": "Control", "description": "Basic drone control (arm/disarm)"},
    {"name": "Flight", "description": "Advanced flight operations (takeoff/land/RTL)"},
    {"name": "Mission", "description": "Traditional AUTO mode missions"},
    {"name": "Guided", "description": "GUIDED mode mission controller"},
    {"name": "Status", "description": "Real-time telemetry and status"},
]

app.openapi_tags = tags_metadata

# Enhanced Pydantic models
class ConnectionRequest(BaseModel):
    port: str = "COM20"
    baud_rate: int = 57600
    use_dronekit: bool = False
    timeout: int = 30

class GPSInfo(BaseModel):
    fix_type: Optional[int] = None
    fix_type_name: Optional[str] = None
    satellites_visible: Optional[int] = None
    hdop: Optional[float] = None
    vdop: Optional[float] = None
    eph: Optional[float] = None
    epv: Optional[float] = None

class BatteryInfo(BaseModel):
    voltage: Optional[float] = None
    current: Optional[float] = None
    level: Optional[int] = None
    remaining: Optional[float] = None

class LocationInfo(BaseModel):
    latitude: Optional[float] = None
    longitude: Optional[float] = None
    altitude: Optional[float] = None
    relative_altitude: Optional[float] = None
    heading: Optional[float] = None
    groundspeed: Optional[float] = None
    airspeed: Optional[float] = None

class AttitudeInfo(BaseModel):
    pitch: Optional[float] = None
    roll: Optional[float] = None
    yaw: Optional[float] = None

class DroneStatus(BaseModel):
    connected: bool
    armed: bool
    mode: Optional[str] = None
    system_id: Optional[int] = None
    component_id: Optional[int] = None
    gps: Optional[GPSInfo] = None
    battery: Optional[BatteryInfo] = None
    location: Optional[LocationInfo] = None
    attitude: Optional[AttitudeInfo] = None
    is_armable: Optional[bool] = None
    ekf_ok: Optional[bool] = None
    last_heartbeat: Optional[float] = None

class ApiResponse(BaseModel):
    success: bool
    message: str
    data: Optional[dict] = None

class MissionItem(BaseModel):
    seq: int
    frame: int = 3  # MAV_FRAME_GLOBAL_RELATIVE_ALT
    command: int
    current: int
    autocontinue: int
    param1: float
    param2: float
    param3: float
    param4: float
    x: float  # latitude
    y: float  # longitude
    z: float  # altitude

class Waypoint(BaseModel):
    """Simplified waypoint for guided missions"""
    latitude: float
    longitude: float
    altitude: float
    speed: Optional[float] = 5.0  # m/s
    hold_time: Optional[float] = 0.0  # seconds

class GuidedMission(BaseModel):
    """Guided mission with waypoints"""
    name: str
    waypoints: List[Waypoint]
    takeoff_altitude: Optional[float] = 10.0
    return_to_launch: Optional[bool] = True
    auto_arm: Optional[bool] = False

class MissionStatus(BaseModel):
    """Mission execution status"""
    active: bool
    mission_type: str  # "guided" or "auto"
    current_waypoint: Optional[int] = None
    total_waypoints: int
    progress: float  # 0.0 to 1.0
    distance_to_target: Optional[float] = None
    eta_seconds: Optional[float] = None

# Global variables
drone_connection: Any = None
connection_type: str = "none"
connection_lock = threading.Lock()
current_mission: List[MissionItem] = []

# Guided mission variables
guided_mission_active = False
guided_waypoints: List[Waypoint] = []
current_guided_waypoint = 0
guided_mission_thread: Optional[threading.Thread] = None
guided_mission_stop_event = threading.Event()

# Global telemetry storage
telemetry_data = {
    "heartbeat": None,
    "gps_raw": None,
    "sys_status": None,
    "attitude": None,
    "global_position": None,
    "vfr_hud": None,
    "last_update": 0
}

def get_default_port() -> str:
    """Get default port based on operating system"""
    if platform.system() == "Windows":
        return "COM20"
    else:
        return "/dev/ttyACM0"

def get_gps_fix_name(fix_type: int) -> str:
    """Convert GPS fix type to human readable name"""
    fix_types = {
        0: "No Fix", 1: "Dead Reckoning", 2: "2D Fix", 3: "3D Fix",
        4: "GNSS + Dead Reckoning", 5: "Time Only Fix"
    }
    return fix_types.get(fix_type, f"Unknown ({fix_type})")

def get_flight_mode_name(custom_mode: int, base_mode: int = 0) -> str:
    """Convert flight mode to human readable name"""
    ardupilot_modes = {
        0: "STABILIZE", 1: "ACRO", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED", 5: "LOITER",
        6: "RTL", 7: "CIRCLE", 8: "POSITION", 9: "LAND", 10: "OF_LOITER", 11: "DRIFT",
        12: "SPORT", 13: "FLIP", 14: "AUTOTUNE", 15: "POSHOLD", 16: "BRAKE", 17: "THROW",
        18: "AVOID_ADSB", 19: "GUIDED_NOGPS", 20: "SMART_RTL", 21: "FLOWHOLD",
        22: "FOLLOW", 23: "ZIGZAG", 24: "SYSTEMID", 25: "AUTOROTATE"
    }
    return ardupilot_modes.get(custom_mode, f"MODE_{custom_mode}")

def safe_getattr(obj: Any, attr: str, default: Any = None) -> Any:
    """Safely get attribute from object"""
    try:
        return getattr(obj, attr, default)
    except (AttributeError, TypeError):
        return default

def safe_hasattr(obj: Any, attr: str) -> bool:
    """Safely check if object has attribute"""
    try:
        return hasattr(obj, attr)
    except (AttributeError, TypeError):
        return False

def calculate_distance(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Calculate distance between two GPS coordinates in meters"""
    R = 6371000  # Earth's radius in meters
    lat1_rad = math.radians(lat1)
    lat2_rad = math.radians(lat2)
    delta_lat = math.radians(lat2 - lat1)
    delta_lon = math.radians(lon2 - lon1)

    a = (math.sin(delta_lat / 2) ** 2 +
         math.cos(lat1_rad) * math.cos(lat2_rad) * math.sin(delta_lon / 2) ** 2)
    c = 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))

    return R * c

def get_current_location() -> Optional[tuple]:
    """Get current drone location (lat, lon, alt)"""
    global drone_connection, connection_type, telemetry_data

    if connection_type == "dronekit" and drone_connection:
        if safe_hasattr(drone_connection, 'location'):
            location = safe_getattr(drone_connection, 'location')
            if location and safe_hasattr(location, 'global_relative_frame'):
                loc = safe_getattr(location, 'global_relative_frame')
                lat = safe_getattr(loc, 'lat')
                lon = safe_getattr(loc, 'lon')
                alt = safe_getattr(loc, 'alt')
                if lat and lon:
                    return (lat, lon, alt or 0)

    elif connection_type == "pymavlink":
        collect_telemetry_messages()
        if telemetry_data['global_position']:
            global_pos = telemetry_data['global_position']
            lat = safe_getattr(global_pos, 'lat', 0) / 1e7
            lon = safe_getattr(global_pos, 'lon', 0) / 1e7
            alt = safe_getattr(global_pos, 'relative_alt', 0) / 1000.0
            if lat != 0 and lon != 0:
                return (lat, lon, alt)

    return None

def goto_waypoint_dronekit(waypoint: Waypoint) -> bool:
    """Navigate to waypoint using DroneKit"""
    global drone_connection

    try:
        if drone_connection and safe_hasattr(drone_connection, 'simple_goto'):
            # Import LocationGlobalRelative if available
            target_location = None
            if 'LocationGlobalRelative' in globals():
                target_location = LocationGlobalRelative(
                    waypoint.latitude,
                    waypoint.longitude,
                    waypoint.altitude
                )
            else:
                # Fallback: create location object manually
                target_location = type('LocationGlobalRelative', (), {
                    'lat': waypoint.latitude,
                    'lon': waypoint.longitude,
                    'alt': waypoint.altitude
                })()

            if target_location:
                goto_func = safe_getattr(drone_connection, 'simple_goto')
                if callable(goto_func):
                    goto_func(target_location)
                    return True

        # Alternative: Set airspeed if available
        if waypoint.speed and safe_hasattr(drone_connection, 'airspeed'):
            drone_connection.airspeed = waypoint.speed

    except Exception as e:
        logger.error(f"DroneKit goto failed: {e}")
        return False

    return False

def goto_waypoint_pymavlink(waypoint: Waypoint) -> bool:
    """Navigate to waypoint using PyMavlink"""
    global drone_connection, mavutil

    try:
        if drone_connection and mavutil and safe_hasattr(drone_connection, 'mav'):
            mav = safe_getattr(drone_connection, 'mav')

            # Send SET_POSITION_TARGET_GLOBAL_INT command
            if safe_hasattr(mav, 'set_position_target_global_int_send'):
                send_func = safe_getattr(mav, 'set_position_target_global_int_send')
                if callable(send_func):
                    send_func(
                        0,  # time_boot_ms
                        safe_getattr(drone_connection, 'target_system', 1),
                        safe_getattr(drone_connection, 'target_component', 1),
                        mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                        0b0000111111111000,  # type_mask (only position)
                        int(waypoint.latitude * 1e7),
                        int(waypoint.longitude * 1e7),
                        waypoint.altitude,
                        0, 0, 0,  # velocity
                        0, 0, 0,  # acceleration
                        0, 0      # yaw, yaw_rate
                    )
                    return True

    except Exception as e:
        logger.error(f"PyMavlink goto failed: {e}")
        return False

    return False

def guided_mission_executor():
    """Execute guided mission in separate thread"""
    global guided_mission_active, guided_waypoints, current_guided_waypoint
    global guided_mission_stop_event, drone_connection, connection_type

    logger.info("Starting guided mission execution")
    guided_mission_active = True
    current_guided_waypoint = 0

    try:
        # Ensure we're in GUIDED mode
        if connection_type == "dronekit" and VehicleMode:
            if safe_hasattr(drone_connection, 'mode'):
                drone_connection.mode = VehicleMode("GUIDED")
                time.sleep(2)

        elif connection_type == "pymavlink" and mavutil:
            if safe_hasattr(drone_connection, 'mav'):
                mav = safe_getattr(drone_connection, 'mav')
                if safe_hasattr(mav, 'set_mode_send'):
                    send_func = safe_getattr(mav, 'set_mode_send')
                    if callable(send_func):
                        send_func(
                            safe_getattr(drone_connection, 'target_system', 1),
                            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                            4  # GUIDED mode
                        )
                        time.sleep(2)

        # Execute each waypoint
        for i, waypoint in enumerate(guided_waypoints):
            if guided_mission_stop_event.is_set():
                logger.info("Guided mission stopped by user")
                break

            current_guided_waypoint = i
            logger.info(f"Navigating to waypoint {i+1}/{len(guided_waypoints)}: "
                        f"({waypoint.latitude:.6f}, {waypoint.longitude:.6f}, {waypoint.altitude}m)")

            # Send goto command
            success = False
            if connection_type == "dronekit":
                success = goto_waypoint_dronekit(waypoint)
            elif connection_type == "pymavlink":
                success = goto_waypoint_pymavlink(waypoint)

            if not success:
                logger.error(f"Failed to send goto command for waypoint {i+1}")
                continue

            # Wait for arrival at waypoint
            arrival_timeout = 300  # 5 minutes max per waypoint
            start_time = time.time()

            while (time.time() - start_time) < arrival_timeout:
                if guided_mission_stop_event.is_set():
                    break

                current_loc = get_current_location()
                if current_loc:
                    distance = calculate_distance(
                        current_loc[0], current_loc[1],
                        waypoint.latitude, waypoint.longitude
                    )

                    # Consider arrived if within 2 meters
                    if distance < 2.0:
                        logger.info(f"Arrived at waypoint {i+1}")
                        break

                time.sleep(1)

            # Hold time at waypoint
            if waypoint.hold_time > 0:
                logger.info(f"Holding at waypoint {i+1} for {waypoint.hold_time} seconds")
                hold_start = time.time()
                while (time.time() - hold_start) < waypoint.hold_time:
                    if guided_mission_stop_event.is_set():
                        break
                    time.sleep(0.5)

        logger.info("Guided mission completed successfully")

    except Exception as e:
        logger.error(f"Guided mission execution failed: {e}")
    finally:
        guided_mission_active = False
        current_guided_waypoint = 0

def update_telemetry() -> None:
    """Request telemetry data streams"""
    global drone_connection, connection_type

    if connection_type != "pymavlink" or drone_connection is None or mavutil is None:
        return

    try:
        if safe_hasattr(drone_connection, 'mav'):
            mav = safe_getattr(drone_connection, 'mav')
            if safe_hasattr(mav, 'request_data_stream_send'):
                send_func = safe_getattr(mav, 'request_data_stream_send')
                if callable(send_func):
                    data_stream_requests = [
                        (mavutil.mavlink.MAV_DATA_STREAM_ALL, 4),
                        (mavutil.mavlink.MAV_DATA_STREAM_RAW_SENSORS, 2),
                        (mavutil.mavlink.MAV_DATA_STREAM_EXTENDED_STATUS, 2),
                        (mavutil.mavlink.MAV_DATA_STREAM_RC_CHANNELS, 2),
                        (mavutil.mavlink.MAV_DATA_STREAM_POSITION, 4),
                        (mavutil.mavlink.MAV_DATA_STREAM_EXTRA1, 4),
                        (mavutil.mavlink.MAV_DATA_STREAM_EXTRA2, 4),
                    ]

                    for stream_id, rate in data_stream_requests:
                        send_func(
                            safe_getattr(drone_connection, 'target_system', 1),
                            safe_getattr(drone_connection, 'target_component', 0),
                            stream_id, rate, 1
                        )
                        time.sleep(0.01)
    except Exception as e:
        logger.warning(f"Failed to request data streams: {e}")

def collect_telemetry_messages() -> None:
    """Collect telemetry messages"""
    global drone_connection, connection_type, telemetry_data

    if connection_type != "pymavlink" or drone_connection is None:
        return

    try:
        message_count = 0
        max_messages = 50

        while message_count < max_messages:
            if safe_hasattr(drone_connection, 'recv_match'):
                recv_func = safe_getattr(drone_connection, 'recv_match')
                if callable(recv_func):
                    msg = recv_func(blocking=False, timeout=0.05)
                    if msg and safe_hasattr(msg, 'get_type'):
                        get_type_func = safe_getattr(msg, 'get_type')
                        if callable(get_type_func):
                            msg_type = get_type_func()

                            if msg_type == 'HEARTBEAT':
                                telemetry_data['heartbeat'] = msg
                            elif msg_type == 'GPS_RAW_INT':
                                telemetry_data['gps_raw'] = msg
                            elif msg_type == 'SYS_STATUS':
                                telemetry_data['sys_status'] = msg
                            elif msg_type == 'ATTITUDE':
                                telemetry_data['attitude'] = msg
                            elif msg_type == 'GLOBAL_POSITION_INT':
                                telemetry_data['global_position'] = msg
                            elif msg_type == 'VFR_HUD':
                                telemetry_data['vfr_hud'] = msg

                            message_count += 1
                    else:
                        break
                else:
                    break
            else:
                break

        telemetry_data['last_update'] = time.time()

    except Exception as e:
        logger.error(f"Failed to collect telemetry: {e}")

# Connection endpoints
@app.post("/connect", response_model=ApiResponse, tags=["Connection"], summary="Connect to Drone")
async def connect_drone(request: ConnectionRequest):
    """Connect to drone"""
    global drone_connection, connection_type, telemetry_data

    with connection_lock:
        if drone_connection is not None:
            return ApiResponse(success=False, message="Drone already connected. Disconnect first.")

    try:
        if request.use_dronekit and DRONEKIT_AVAILABLE and connect is not None:
            connection_string = f"{request.port}"
            if request.baud_rate != 57600:
                connection_string = f"{request.port},{request.baud_rate}"

            logger.info(f"Connecting with DroneKit to {connection_string}")
            vehicle = connect(connection_string, wait_ready=True, timeout=request.timeout)

            with connection_lock:
                drone_connection = vehicle
                connection_type = "dronekit"

            return ApiResponse(
                success=True,
                message=f"✅ Connected via DroneKit at {request.port}",
                data={"connection_type": "dronekit", "port": request.port, "baud_rate": request.baud_rate}
            )

        elif PYMAVLINK_AVAILABLE and mavutil is not None:
            logger.info(f"Connecting with PyMavlink to {request.port}")
            master = mavutil.mavlink_connection(request.port, baud=request.baud_rate)

            logger.info("Waiting for heartbeat...")
            master.wait_heartbeat(timeout=request.timeout)

            with connection_lock:
                drone_connection = master
                connection_type = "pymavlink"
                telemetry_data = {"heartbeat": None, "gps_raw": None, "sys_status": None,
                                  "attitude": None, "global_position": None, "vfr_hud": None, "last_update": 0}

            logger.info("Requesting telemetry data streams...")
            update_telemetry()

            return ApiResponse(
                success=True,
                message=f"✅ Connected via PyMavlink at {request.port}",
                data={
                    "connection_type": "pymavlink",
                    "port": request.port,
                    "baud_rate": request.baud_rate,
                    "system_id": safe_getattr(master, 'target_system', None),
                    "component_id": safe_getattr(master, 'target_component', None)
                }
            )
        else:
            return ApiResponse(success=False, message="❌ No MAVLink libraries available")

    except Exception as e:
        logger.error(f"Connection failed: {str(e)}")
        return ApiResponse(success=False, message=f"❌ Failed to connect: {str(e)}")

@app.post("/disconnect", response_model=ApiResponse, tags=["Connection"], summary="Disconnect from Drone")
async def disconnect_drone():
    """Disconnect from drone"""
    global drone_connection, connection_type, telemetry_data, guided_mission_stop_event

    # Stop any active guided mission
    if guided_mission_active:
        guided_mission_stop_event.set()
        time.sleep(1)
        guided_mission_stop_event.clear()

    with connection_lock:
        if drone_connection is None:
            return ApiResponse(success=False, message="⚠️ No drone connected")

        try:
            if safe_hasattr(drone_connection, 'close'):
                close_func = safe_getattr(drone_connection, 'close')
                if callable(close_func):
                    close_func()

            drone_connection = None
            connection_type = "none"
            telemetry_data = {"heartbeat": None, "gps_raw": None, "sys_status": None,
                              "attitude": None, "global_position": None, "vfr_hud": None, "last_update": 0}

            return ApiResponse(success=True, message="✅ Successfully disconnected")

        except Exception as e:
            logger.error(f"Disconnect failed: {str(e)}")
            return ApiResponse(success=False, message=f"❌ Failed to disconnect: {str(e)}")

# Control endpoints (keeping existing ones)
@app.post("/arm", response_model=ApiResponse, tags=["Control"], summary="Arm Drone")
async def arm_drone():
    """Arm drone motors"""
    global drone_connection, connection_type

    with connection_lock:
        if drone_connection is None:
            return ApiResponse(success=False, message="❌ No drone connected")

    try:
        if connection_type == "dronekit":
            logger.info("Arming with DroneKit...")
            if safe_hasattr(drone_connection, 'is_armable'):
                while not safe_getattr(drone_connection, 'is_armable', False):
                    time.sleep(1)

            if VehicleMode is not None and safe_hasattr(drone_connection, 'mode'):
                try:
                    drone_connection.mode = VehicleMode("GUIDED")
                    time.sleep(2)
                except Exception as e:
                    logger.warning(f"Could not set GUIDED mode: {e}")

            if safe_hasattr(drone_connection, 'armed'):
                drone_connection.armed = True
                timeout = 30
                start_time = time.time()
                while not safe_getattr(drone_connection, 'armed', False) and (time.time() - start_time) < timeout:
                    time.sleep(1)

                if safe_getattr(drone_connection, 'armed', False):
                    return ApiResponse(success=True, message="✅ Drone armed successfully")
                else:
                    return ApiResponse(success=False, message="❌ Failed to arm within timeout")

        elif connection_type == "pymavlink" and mavutil is not None:
            logger.info("Arming with PyMavlink...")
            if safe_hasattr(drone_connection, 'mav'):
                mav = safe_getattr(drone_connection, 'mav')
                if safe_hasattr(mav, 'command_long_send'):
                    send_func = safe_getattr(mav, 'command_long_send')
                    if callable(send_func):
                        send_func(
                            safe_getattr(drone_connection, 'target_system', 1),
                            safe_getattr(drone_connection, 'target_component', 1),
                            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                            0, 1, 0, 0, 0, 0, 0, 0
                        )

                        timeout = 30
                        start_time = time.time()
                        while (time.time() - start_time) < timeout:
                            if safe_hasattr(drone_connection, 'recv_match'):
                                recv_func = safe_getattr(drone_connection, 'recv_match')
                                if callable(recv_func):
                                    msg = recv_func(type=['COMMAND_ACK', 'HEARTBEAT'], blocking=True, timeout=1)
                                    if msg and safe_hasattr(msg, 'get_type'):
                                        get_type_func = safe_getattr(msg, 'get_type')
                                        if callable(get_type_func) and get_type_func() == 'HEARTBEAT':
                                            if safe_hasattr(msg, 'base_mode'):
                                                base_mode = safe_getattr(msg, 'base_mode', 0)
                                                if base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
                                                    return ApiResponse(success=True, message="✅ Drone armed successfully")

                        return ApiResponse(success=False, message="❌ Failed to arm within timeout")

    except Exception as e:
        logger.error(f"Arming failed: {str(e)}")
        return ApiResponse(success=False, message=f"❌ Failed to arm: {str(e)}")

@app.post("/disarm", response_model=ApiResponse, tags=["Control"], summary="Disarm Drone")
async def disarm_drone():
    """Disarm drone motors"""
    global drone_connection, connection_type, guided_mission_stop_event

    # Stop any active guided mission
    if guided_mission_active:
        guided_mission_stop_event.set()

    with connection_lock:
        if drone_connection is None:
            return ApiResponse(success=False, message="❌ No drone connected")

    try:
        if connection_type == "dronekit":
            if safe_hasattr(drone_connection, 'armed'):
                drone_connection.armed = False
                timeout = 30
                start_time = time.time()
                while safe_getattr(drone_connection, 'armed', True) and (time.time() - start_time) < timeout:
                    time.sleep(1)

                if not safe_getattr(drone_connection, 'armed', True):
                    return ApiResponse(success=True, message="✅ Drone disarmed successfully")
                else:
                    return ApiResponse(success=False, message="❌ Failed to disarm within timeout")

        elif connection_type == "pymavlink" and mavutil is not None:
            if safe_hasattr(drone_connection, 'mav'):
                mav = safe_getattr(drone_connection, 'mav')
                if safe_hasattr(mav, 'command_long_send'):
                    send_func = safe_getattr(mav, 'command_long_send')
                    if callable(send_func):
                        send_func(
                            safe_getattr(drone_connection, 'target_system', 1),
                            safe_getattr(drone_connection, 'target_component', 1),
                            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                            0, 0, 0, 0, 0, 0, 0, 0
                        )

                        timeout = 30
                        start_time = time.time()
                        while (time.time() - start_time) < timeout:
                            if safe_hasattr(drone_connection, 'recv_match'):
                                recv_func = safe_getattr(drone_connection, 'recv_match')
                                if callable(recv_func):
                                    msg = recv_func(type=['COMMAND_ACK', 'HEARTBEAT'], blocking=True, timeout=1)
                                    if msg and safe_hasattr(msg, 'get_type'):
                                        get_type_func = safe_getattr(msg, 'get_type')
                                        if callable(get_type_func) and get_type_func() == 'HEARTBEAT':
                                            if safe_hasattr(msg, 'base_mode'):
                                                base_mode = safe_getattr(msg, 'base_mode', 0)
                                                if not (base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
                                                    return ApiResponse(success=True, message="✅ Drone disarmed successfully")

                        return ApiResponse(success=False, message="❌ Failed to disarm within timeout")

    except Exception as e:
        logger.error(f"Disarming failed: {str(e)}")
        return ApiResponse(success=False, message=f"❌ Failed to disarm: {str(e)}")

# Flight control endpoints (keeping existing ones)
@app.post("/takeoff", response_model=ApiResponse, tags=["Flight"], summary="Takeoff")
async def takeoff(altitude: float = 10.0):
    """Takeoff to specified altitude"""
    global drone_connection, connection_type

    with connection_lock:
        if drone_connection is None:
            return ApiResponse(success=False, message="❌ No drone connected")

    try:
        if connection_type == "dronekit":
            if safe_hasattr(drone_connection, 'simple_takeoff'):
                takeoff_func = safe_getattr(drone_connection, 'simple_takeoff')
                if callable(takeoff_func):
                    takeoff_func(altitude)
                    return ApiResponse(success=True, message=f"✅ Takeoff to {altitude}m initiated")

        elif connection_type == "pymavlink" and mavutil is not None:
            if safe_hasattr(drone_connection, 'mav'):
                mav = safe_getattr(drone_connection, 'mav')
                if safe_hasattr(mav, 'command_long_send'):
                    send_func = safe_getattr(mav, 'command_long_send')
                    if callable(send_func):
                        send_func(
                            safe_getattr(drone_connection, 'target_system', 1),
                            safe_getattr(drone_connection, 'target_component', 1),
                            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                            0, 0, 0, 0, 0, 0, 0, altitude
                        )
                        return ApiResponse(success=True, message=f"✅ Takeoff to {altitude}m initiated")

        return ApiResponse(success=False, message="❌ Takeoff command not supported")

    except Exception as e:
        logger.error(f"Takeoff failed: {str(e)}")
        return ApiResponse(success=False, message=f"❌ Takeoff failed: {str(e)}")

@app.post("/land", response_model=ApiResponse, tags=["Flight"], summary="Land")
async def land():
    """Land the drone"""
    global drone_connection, connection_type, guided_mission_stop_event

    # Stop any active guided mission
    if guided_mission_active:
        guided_mission_stop_event.set()

    with connection_lock:
        if drone_connection is None:
            return ApiResponse(success=False, message="❌ No drone connected")

    try:
        if connection_type == "dronekit":
            if VehicleMode is not None and safe_hasattr(drone_connection, 'mode'):
                drone_connection.mode = VehicleMode("LAND")
                return ApiResponse(success=True, message="✅ Landing initiated")

        elif connection_type == "pymavlink" and mavutil is not None:
            if safe_hasattr(drone_connection, 'mav'):
                mav = safe_getattr(drone_connection, 'mav')
                if safe_hasattr(mav, 'set_mode_send'):
                    send_func = safe_getattr(mav, 'set_mode_send')
                    if callable(send_func):
                        send_func(
                            safe_getattr(drone_connection, 'target_system', 1),
                            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                            9  # LAND mode
                        )
                        return ApiResponse(success=True, message="✅ Landing initiated")

        return ApiResponse(success=False, message="❌ Land command not supported")

    except Exception as e:
        logger.error(f"Land failed: {str(e)}")
        return ApiResponse(success=False, message=f"❌ Land failed: {str(e)}")

@app.post("/rtl", response_model=ApiResponse, tags=["Flight"], summary="Return to Launch")
async def rtl():
    """Return to launch point"""
    global drone_connection, connection_type, guided_mission_stop_event

    # Stop any active guided mission
    if guided_mission_active:
        guided_mission_stop_event.set()

    with connection_lock:
        if drone_connection is None:
            return ApiResponse(success=False, message="❌ No drone connected")

    try:
        if connection_type == "dronekit":
            if VehicleMode is not None and safe_hasattr(drone_connection, 'mode'):
                drone_connection.mode = VehicleMode("RTL")
                return ApiResponse(success=True, message="✅ RTL initiated")

        elif connection_type == "pymavlink" and mavutil is not None:
            if safe_hasattr(drone_connection, 'mav'):
                mav = safe_getattr(drone_connection, 'mav')
                if safe_hasattr(mav, 'set_mode_send'):
                    send_func = safe_getattr(mav, 'set_mode_send')
                    if callable(send_func):
                        send_func(
                            safe_getattr(drone_connection, 'target_system', 1),
                            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                            6  # RTL mode
                        )
                        return ApiResponse(success=True, message="✅ RTL initiated")

        return ApiResponse(success=False, message="❌ RTL command not supported")

    except Exception as e:
        logger.error(f"RTL failed: {str(e)}")
        return ApiResponse(success=False, message=f"❌ RTL failed: {str(e)}")

# Traditional AUTO Mission endpoints
@app.post("/mission/upload", response_model=ApiResponse, tags=["Mission"], summary="Upload AUTO Mission")
async def upload_mission(file: UploadFile = File(...)):
    """Upload mission from .waypoints file for AUTO mode execution"""
    global drone_connection, connection_type, current_mission

    if not file.filename or not file.filename.endswith('.waypoints'):
        raise HTTPException(status_code=400, detail="File must be a .waypoints file")

    try:
        content = await file.read()
        lines = content.decode('utf-8').strip().split('\n')

        if not lines[0].startswith('QGC WPL'):
            raise HTTPException(status_code=400, detail="Invalid waypoints file format")

        mission_items = []
        for line in lines[1:]:  # Skip header
            if line.strip():
                parts = line.strip().split('\t')
                if len(parts) >= 12:
                    mission_item = MissionItem(
                        seq=int(parts[0]),
                        frame=int(parts[2]),
                        command=int(parts[3]),
                        current=int(parts[1]),
                        autocontinue=int(parts[4]),
                        param1=float(parts[5]),
                        param2=float(parts[6]),
                        param3=float(parts[7]),
                        param4=float(parts[8]),
                        x=float(parts[9]),
                        y=float(parts[10]),
                        z=float(parts[11])
                    )
                    mission_items.append(mission_item)

        current_mission = mission_items

        if connection_type == "pymavlink" and drone_connection and safe_hasattr(drone_connection, 'mav') and mavutil is not None:
            mav = safe_getattr(drone_connection, 'mav')
            if safe_hasattr(mav, 'mission_count_send'):
                send_func = safe_getattr(mav, 'mission_count_send')
                if callable(send_func):
                    # Send mission count
                    send_func(
                        safe_getattr(drone_connection, 'target_system', 1),
                        safe_getattr(drone_connection, 'target_component', 1),
                        len(mission_items)
                    )

                    # Wait for mission requests and send items
                    for i, item in enumerate(mission_items):
                        if safe_hasattr(drone_connection, 'recv_match'):
                            recv_func = safe_getattr(drone_connection, 'recv_match')
                            if callable(recv_func):
                                # Wait for mission request
                                msg = recv_func(type='MISSION_REQUEST', blocking=True, timeout=10)
                                if msg and safe_hasattr(msg, 'seq') and safe_getattr(msg, 'seq') == i:
                                    # Send mission item
                                    if safe_hasattr(mav, 'mission_item_send'):
                                        item_send_func = safe_getattr(mav, 'mission_item_send')
                                        if callable(item_send_func):
                                            item_send_func(
                                                safe_getattr(drone_connection, 'target_system', 1),
                                                safe_getattr(drone_connection, 'target_component', 1),
                                                item.seq, item.frame, item.command, item.current, item.autocontinue,
                                                item.param1, item.param2, item.param3, item.param4,
                                                item.x, item.y, item.z
                                            )

        return ApiResponse(
            success=True,
            message=f"✅ AUTO mission uploaded successfully ({len(mission_items)} waypoints)",
            data={"waypoint_count": len(mission_items), "mission_type": "auto"}
        )

    except Exception as e:
        logger.error(f"Mission upload failed: {str(e)}")
        return ApiResponse(success=False, message=f"❌ Mission upload failed: {str(e)}")

@app.post("/mission/clear", response_model=ApiResponse, tags=["Mission"], summary="Clear AUTO Mission")
async def clear_mission():
    """Clear current AUTO mission"""
    global drone_connection, connection_type, current_mission

    with connection_lock:
        if drone_connection is None:
            return ApiResponse(success=False, message="❌ No drone connected")

    try:
        current_mission = []

        if connection_type == "pymavlink" and safe_hasattr(drone_connection, 'mav') and mavutil is not None:
            mav = safe_getattr(drone_connection, 'mav')
            if safe_hasattr(mav, 'mission_clear_all_send'):
                send_func = safe_getattr(mav, 'mission_clear_all_send')
                if callable(send_func):
                    send_func(
                        safe_getattr(drone_connection, 'target_system', 1),
                        safe_getattr(drone_connection, 'target_component', 1)
                    )

        return ApiResponse(success=True, message="✅ AUTO mission cleared successfully")

    except Exception as e:
        logger.error(f"Mission clear failed: {str(e)}")
        return ApiResponse(success=False, message=f"❌ Mission clear failed: {str(e)}")

@app.post("/mission/start", response_model=ApiResponse, tags=["Mission"], summary="Start AUTO Mission")
async def start_mission():
    """Start the current AUTO mission"""
    global drone_connection, connection_type

    with connection_lock:
        if drone_connection is None:
            return ApiResponse(success=False, message="❌ No drone connected")

    try:
        if connection_type == "dronekit":
            if VehicleMode is not None and safe_hasattr(drone_connection, 'mode'):
                drone_connection.mode = VehicleMode("AUTO")
                return ApiResponse(success=True, message="✅ AUTO mission started")

        elif connection_type == "pymavlink" and mavutil is not None:
            if safe_hasattr(drone_connection, 'mav'):
                mav = safe_getattr(drone_connection, 'mav')
                if safe_hasattr(mav, 'set_mode_send'):
                    send_func = safe_getattr(mav, 'set_mode_send')
                    if callable(send_func):
                        send_func(
                            safe_getattr(drone_connection, 'target_system', 1),
                            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                            3  # AUTO mode
                        )
                        return ApiResponse(success=True, message="✅ AUTO mission started")

        return ApiResponse(success=False, message="❌ Mission start not supported")

    except Exception as e:
        logger.error(f"Mission start failed: {str(e)}")
        return ApiResponse(success=False, message=f"❌ Mission start failed: {str(e)}")

@app.post("/mission/pause", response_model=ApiResponse, tags=["Mission"], summary="Pause AUTO Mission")
async def pause_mission():
    """Pause the current AUTO mission"""
    global drone_connection, connection_type

    with connection_lock:
        if drone_connection is None:
            return ApiResponse(success=False, message="❌ No drone connected")

    try:
        if connection_type == "dronekit":
            if VehicleMode is not None and safe_hasattr(drone_connection, 'mode'):
                drone_connection.mode = VehicleMode("GUIDED")
                return ApiResponse(success=True, message="✅ AUTO mission paused")

        elif connection_type == "pymavlink" and mavutil is not None:
            if safe_hasattr(drone_connection, 'mav'):
                mav = safe_getattr(drone_connection, 'mav')
                if safe_hasattr(mav, 'set_mode_send'):
                    send_func = safe_getattr(mav, 'set_mode_send')
                    if callable(send_func):
                        send_func(
                            safe_getattr(drone_connection, 'target_system', 1),
                            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                            4  # GUIDED mode
                        )
                        return ApiResponse(success=True, message="✅ AUTO mission paused")

        return ApiResponse(success=False, message="❌ Mission pause not supported")

    except Exception as e:
        logger.error(f"Mission pause failed: {str(e)}")
        return ApiResponse(success=False, message=f"❌ Mission pause failed: {str(e)}")

# NEW: Guided Mission Controller endpoints
@app.post("/guided/mission/create", response_model=ApiResponse, tags=["Guided"], summary="Create Guided Mission")
async def create_guided_mission(mission: GuidedMission):
    """Create a new guided mission with waypoints"""
    global guided_waypoints, guided_mission_active

    if guided_mission_active:
        return ApiResponse(success=False, message="❌ Guided mission already active. Stop current mission first.")

    if not mission.waypoints:
        return ApiResponse(success=False, message="❌ Mission must contain at least one waypoint")

    try:
        guided_waypoints = mission.waypoints

        return ApiResponse(
            success=True,
            message=f"✅ Guided mission '{mission.name}' created with {len(mission.waypoints)} waypoints",
            data={
                "mission_name": mission.name,
                "waypoint_count": len(mission.waypoints),
                "takeoff_altitude": mission.takeoff_altitude,
                "return_to_launch": mission.return_to_launch,
                "mission_type": "guided"
            }
        )

    except Exception as e:
        logger.error(f"Guided mission creation failed: {str(e)}")
        return ApiResponse(success=False, message=f"❌ Failed to create guided mission: {str(e)}")

@app.post("/guided/mission/upload-json", response_model=ApiResponse, tags=["Guided"], summary="Upload Guided Mission from JSON")
async def upload_guided_mission_json(file: UploadFile = File(...)):
    """Upload guided mission from JSON file"""
    global guided_waypoints, guided_mission_active

    if guided_mission_active:
        return ApiResponse(success=False, message="❌ Guided mission already active. Stop current mission first.")

    if not file.filename or not file.filename.endswith('.json'):
        raise HTTPException(status_code=400, detail="File must be a .json file")

    try:
        content = await file.read()
        mission_data = json.loads(content.decode('utf-8'))

        # Parse the mission data
        mission = GuidedMission(**mission_data)
        guided_waypoints = mission.waypoints

        return ApiResponse(
            success=True,
            message=f"✅ Guided mission '{mission.name}' uploaded with {len(mission.waypoints)} waypoints",
            data={
                "mission_name": mission.name,
                "waypoint_count": len(mission.waypoints),
                "takeoff_altitude": mission.takeoff_altitude,
                "return_to_launch": mission.return_to_launch,
                "mission_type": "guided"
            }
        )

    except Exception as e:
        logger.error(f"Guided mission upload failed: {str(e)}")
        return ApiResponse(success=False, message=f"❌ Failed to upload guided mission: {str(e)}")

@app.post("/guided/mission/start", response_model=ApiResponse, tags=["Guided"], summary="Start Guided Mission")
async def start_guided_mission():
    """Start the guided mission execution"""
    global guided_mission_active, guided_waypoints, guided_mission_thread, guided_mission_stop_event
    global drone_connection

    if not drone_connection:
        return ApiResponse(success=False, message="❌ No drone connected")

    if guided_mission_active:
        return ApiResponse(success=False, message="❌ Guided mission already active")

    if not guided_waypoints:
        return ApiResponse(success=False, message="❌ No guided mission loaded. Create or upload a mission first.")

    try:
        # Clear stop event
        guided_mission_stop_event.clear()

        # Start mission in separate thread
        guided_mission_thread = threading.Thread(target=guided_mission_executor, daemon=True)
        guided_mission_thread.start()

        return ApiResponse(
            success=True,
            message=f"✅ Guided mission started with {len(guided_waypoints)} waypoints",
            data={
                "waypoint_count": len(guided_waypoints),
                "mission_type": "guided"
            }
        )

    except Exception as e:
        logger.error(f"Guided mission start failed: {str(e)}")
        return ApiResponse(success=False, message=f"❌ Failed to start guided mission: {str(e)}")

@app.post("/guided/mission/stop", response_model=ApiResponse, tags=["Guided"], summary="Stop Guided Mission")
async def stop_guided_mission():
    """Stop the current guided mission"""
    global guided_mission_active, guided_mission_stop_event

    if not guided_mission_active:
        return ApiResponse(success=False, message="❌ No guided mission active")

    try:
        # Signal mission to stop
        guided_mission_stop_event.set()

        # Wait a bit for mission to stop
        time.sleep(2)

        return ApiResponse(success=True, message="✅ Guided mission stopped")

    except Exception as e:
        logger.error(f"Failed to stop guided mission: {str(e)}")
        return ApiResponse(success=False, message=f"❌ Failed to stop guided mission: {str(e)}")

@app.get("/guided/mission/status", response_model=MissionStatus, tags=["Guided"], summary="Get Mission Status")
async def get_mission_status():
    """Get current mission status"""
    global guided_mission_active, guided_waypoints, current_guided_waypoint

    if not guided_mission_active:
        return MissionStatus(
            active=False,
            mission_type="none",
            current_waypoint=None,
            total_waypoints=len(guided_waypoints),
            progress=0.0,
            distance_to_target=None,
            eta_seconds=None
        )

    try:
        progress = 0.0
        distance_to_target = None
        eta_seconds = None

        if len(guided_waypoints) > 0:
            progress = (current_guided_waypoint + 1) / len(guided_waypoints)

            # Calculate distance to current target
            current_loc = get_current_location()
            if current_loc and current_guided_waypoint < len(guided_waypoints):
                target = guided_waypoints[current_guided_waypoint]
                distance_to_target = calculate_distance(
                    current_loc[0], current_loc[1],
                    target.latitude, target.longitude
                )

                # Rough ETA calculation (assuming constant speed)
                if target.speed and target.speed > 0:
                    eta_seconds = distance_to_target / target.speed

        return MissionStatus(
            active=True,
            mission_type="guided",
            current_waypoint=current_guided_waypoint,
            total_waypoints=len(guided_waypoints),
            progress=progress,
            distance_to_target=distance_to_target,
            eta_seconds=eta_seconds
        )

    except Exception as e:
        logger.error(f"Failed to get mission status: {str(e)}")
        return MissionStatus(
            active=guided_mission_active,
            mission_type="guided",
            current_waypoint=current_guided_waypoint,
            total_waypoints=len(guided_waypoints),
            progress=0.0
        )

@app.post("/guided/goto", response_model=ApiResponse, tags=["Guided"], summary="Goto Single Waypoint")
async def goto_waypoint(waypoint: Waypoint):
    """Navigate to a single waypoint in GUIDED mode"""
    global drone_connection, connection_type

    if not drone_connection:
        return ApiResponse(success=False, message="❌ No drone connected")

    try:
        success = False
        if connection_type == "dronekit":
            success = goto_waypoint_dronekit(waypoint)
        elif connection_type == "pymavlink":
            success = goto_waypoint_pymavlink(waypoint)

        if success:
            return ApiResponse(
                success=True,
                message=f"✅ Navigating to waypoint ({waypoint.latitude:.6f}, {waypoint.longitude:.6f}, {waypoint.altitude}m)",
                data={
                    "latitude": waypoint.latitude,
                    "longitude": waypoint.longitude,
                    "altitude": waypoint.altitude,
                    "speed": waypoint.speed
                }
            )
        else:
            return ApiResponse(success=False, message="❌ Failed to send goto command")

    except Exception as e:
        logger.error(f"Goto waypoint failed: {str(e)}")
        return ApiResponse(success=False, message=f"❌ Goto waypoint failed: {str(e)}")

@app.post("/guided/mission/convert-to-auto", response_model=ApiResponse, tags=["Guided"], summary="Convert Guided Mission to AUTO")
async def convert_guided_to_auto():
    """Convert current guided mission to AUTO mission format and upload"""
    global guided_waypoints, current_mission, drone_connection, connection_type

    if not guided_waypoints:
        return ApiResponse(success=False, message="❌ No guided mission loaded")

    try:
        # Convert guided waypoints to mission items
        mission_items = []

        # Add takeoff command as first item
        mission_items.append(MissionItem(
            seq=0,
            frame=3,  # MAV_FRAME_GLOBAL_RELATIVE_ALT
            command=22,  # MAV_CMD_NAV_TAKEOFF
            current=1,  # First item is current
            autocontinue=1,
            param1=0,  # pitch
            param2=0, param3=0, param4=0,  # unused
            x=0, y=0,  # unused for takeoff
            z=10.0  # takeoff altitude
        ))

        # Add waypoints
        for i, waypoint in enumerate(guided_waypoints):
            mission_items.append(MissionItem(
                seq=i + 1,
                frame=3,  # MAV_FRAME_GLOBAL_RELATIVE_ALT
                command=16,  # MAV_CMD_NAV_WAYPOINT
                current=0,
                autocontinue=1,
                param1=waypoint.hold_time,  # hold time
                param2=0,  # acceptance radius
                param3=0,  # pass radius
                param4=0,  # yaw
                x=waypoint.latitude,
                y=waypoint.longitude,
                z=waypoint.altitude
            ))

        # Add RTL as last item
        mission_items.append(MissionItem(
            seq=len(mission_items),
            frame=3,
            command=20,  # MAV_CMD_NAV_RETURN_TO_LAUNCH
            current=0,
            autocontinue=1,
            param1=0, param2=0, param3=0, param4=0,
            x=0, y=0, z=0
        ))

        current_mission = mission_items

        # Upload to drone if connected
        if connection_type == "pymavlink" and drone_connection and safe_hasattr(drone_connection, 'mav') and mavutil is not None:
            mav = safe_getattr(drone_connection, 'mav')
            if safe_hasattr(mav, 'mission_count_send'):
                send_func = safe_getattr(mav, 'mission_count_send')
                if callable(send_func):
                    # Send mission count
                    send_func(
                        safe_getattr(drone_connection, 'target_system', 1),
                        safe_getattr(drone_connection, 'target_component', 1),
                        len(mission_items)
                    )

                    # Wait for mission requests and send items
                    for i, item in enumerate(mission_items):
                        if safe_hasattr(drone_connection, 'recv_match'):
                            recv_func = safe_getattr(drone_connection, 'recv_match')
                            if callable(recv_func):
                                # Wait for mission request
                                msg = recv_func(type='MISSION_REQUEST', blocking=True, timeout=10)
                                if msg and safe_hasattr(msg, 'seq') and safe_getattr(msg, 'seq') == i:
                                    # Send mission item
                                    if safe_hasattr(mav, 'mission_item_send'):
                                        item_send_func = safe_getattr(mav, 'mission_item_send')
                                        if callable(item_send_func):
                                            item_send_func(
                                                safe_getattr(drone_connection, 'target_system', 1),
                                                safe_getattr(drone_connection, 'target_component', 1),
                                                item.seq, item.frame, item.command, item.current, item.autocontinue,
                                                item.param1, item.param2, item.param3, item.param4,
                                                item.x, item.y, item.z
                                            )

        return ApiResponse(
            success=True,
            message=f"✅ Converted guided mission to AUTO format and uploaded ({len(mission_items)} items)",
            data={
                "original_waypoints": len(guided_waypoints),
                "mission_items": len(mission_items),
                "mission_type": "auto_converted"
            }
        )

    except Exception as e:
        logger.error(f"Mission conversion failed: {str(e)}")
        return ApiResponse(success=False, message=f"❌ Failed to convert mission: {str(e)}")

# Status endpoint (keeping the existing comprehensive one)
@app.get("/status", response_model=DroneStatus, tags=["Status"], summary="Get Drone Status")
async def get_drone_status():
    """Get comprehensive drone status"""
    global drone_connection, connection_type, telemetry_data

    with connection_lock:
        if drone_connection is None:
            return DroneStatus(connected=False, armed=False)

    try:
        if connection_type == "dronekit":
            # DroneKit status collection
            gps_info = None
            if safe_hasattr(drone_connection, 'gps_0') and safe_getattr(drone_connection, 'gps_0'):
                gps = safe_getattr(drone_connection, 'gps_0')
                gps_info = GPSInfo(
                    fix_type=safe_getattr(gps, 'fix_type', None),
                    fix_type_name=get_gps_fix_name(safe_getattr(gps, 'fix_type', 0)),
                    satellites_visible=safe_getattr(gps, 'satellites_visible', None),
                    hdop=safe_getattr(gps, 'hdop', None) / 100.0 if safe_getattr(gps, 'hdop', None) else None,
                    vdop=safe_getattr(gps, 'vdop', None) / 100.0 if safe_getattr(gps, 'vdop', None) else None,
                    eph=safe_getattr(gps, 'eph', None) / 100.0 if safe_getattr(gps, 'eph', None) else None,
                    epv=safe_getattr(gps, 'epv', None) / 100.0 if safe_getattr(gps, 'epv', None) else None,
                )

            battery_info = None
            if safe_hasattr(drone_connection, 'battery') and safe_getattr(drone_connection, 'battery'):
                battery = safe_getattr(drone_connection, 'battery')
                battery_info = BatteryInfo(
                    voltage=safe_getattr(battery, 'voltage', None),
                    current=safe_getattr(battery, 'current', None),
                    level=safe_getattr(battery, 'level', None),
                    remaining=safe_getattr(battery, 'level', None) / 100.0 if safe_getattr(battery, 'level', None) else None
                )

            location_info = None
            if safe_hasattr(drone_connection, 'location') and safe_getattr(drone_connection, 'location'):
                location = safe_getattr(drone_connection, 'location')
                if safe_hasattr(location, 'global_relative_frame'):
                    loc = safe_getattr(location, 'global_relative_frame')
                    location_info = LocationInfo(
                        latitude=safe_getattr(loc, 'lat', None),
                        longitude=safe_getattr(loc, 'lon', None),
                        altitude=safe_getattr(loc, 'alt', None),
                        relative_altitude=safe_getattr(loc, 'alt', None),
                        heading=safe_getattr(drone_connection, 'heading', None),
                        groundspeed=safe_getattr(drone_connection, 'groundspeed', None),
                        airspeed=safe_getattr(drone_connection, 'airspeed', None)
                    )

            attitude_info = None
            if safe_hasattr(drone_connection, 'attitude'):
                att = safe_getattr(drone_connection, 'attitude')
                attitude_info = AttitudeInfo(
                    pitch=safe_getattr(att, 'pitch', None),
                    roll=safe_getattr(att, 'roll', None),
                    yaw=safe_getattr(att, 'yaw', None)
                )

            system_id = None
            component_id = None
            if safe_hasattr(drone_connection, '_master'):
                master = safe_getattr(drone_connection, '_master')
                system_id = safe_getattr(master, 'target_system', None)
                component_id = safe_getattr(master, 'target_component', None)

            return DroneStatus(
                connected=True,
                armed=safe_getattr(drone_connection, 'armed', False),
                mode=safe_getattr(safe_getattr(drone_connection, 'mode', None), 'name', None) if safe_hasattr(drone_connection, 'mode') else None,
                system_id=system_id,
                component_id=component_id,
                gps=gps_info,
                battery=battery_info,
                location=location_info,
                attitude=attitude_info,
                is_armable=safe_getattr(drone_connection, 'is_armable', None),
                ekf_ok=safe_getattr(drone_connection, 'ekf_ok', None),
                last_heartbeat=safe_getattr(drone_connection, 'last_heartbeat', None)
            )

        elif connection_type == "pymavlink":
            # Collect fresh telemetry
            collect_telemetry_messages()

            armed = False
            gps_info = None
            battery_info = None
            location_info = None
            attitude_info = None
            current_mode = None

            # Parse HEARTBEAT for armed status and mode
            if telemetry_data['heartbeat']:
                heartbeat = telemetry_data['heartbeat']
                if safe_hasattr(heartbeat, 'base_mode'):
                    base_mode = safe_getattr(heartbeat, 'base_mode', 0)
                    if mavutil is not None:
                        armed = bool(base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

                # Get proper mode name
                if safe_hasattr(heartbeat, 'custom_mode'):
                    custom_mode = safe_getattr(heartbeat, 'custom_mode', 0)
                    current_mode = get_flight_mode_name(custom_mode, base_mode)

            # Parse GPS data
            if telemetry_data['gps_raw']:
                gps_raw = telemetry_data['gps_raw']
                gps_info = GPSInfo()
                if safe_hasattr(gps_raw, 'fix_type'):
                    gps_info.fix_type = safe_getattr(gps_raw, 'fix_type')
                    gps_info.fix_type_name = get_gps_fix_name(gps_info.fix_type)
                if safe_hasattr(gps_raw, 'satellites_visible'):
                    gps_info.satellites_visible = safe_getattr(gps_raw, 'satellites_visible')
                if safe_hasattr(gps_raw, 'hdop'):
                    hdop = safe_getattr(gps_raw, 'hdop', 0)
                    if hdop > 0:
                        gps_info.hdop = hdop / 100.0
                if safe_hasattr(gps_raw, 'vdop'):
                    vdop = safe_getattr(gps_raw, 'vdop', 0)
                    if vdop > 0:
                        gps_info.vdop = vdop / 100.0
                if safe_hasattr(gps_raw, 'eph'):
                    eph = safe_getattr(gps_raw, 'eph', 0)
                    if eph > 0:
                        gps_info.eph = eph / 100.0
                if safe_hasattr(gps_raw, 'epv'):
                    epv = safe_getattr(gps_raw, 'epv', 0)
                    if epv > 0:
                        gps_info.epv = epv / 100.0

                # Location from GPS
                location_info = LocationInfo()
                if safe_hasattr(gps_raw, 'lat'):
                    lat = safe_getattr(gps_raw, 'lat', 0)
                    if lat != 0:
                        location_info.latitude = lat / 1e7
                if safe_hasattr(gps_raw, 'lon'):
                    lon = safe_getattr(gps_raw, 'lon', 0)
                    if lon != 0:
                        location_info.longitude = lon / 1e7
                if safe_hasattr(gps_raw, 'alt'):
                    location_info.altitude = safe_getattr(gps_raw, 'alt') / 1000.0

            # Parse battery data
            if telemetry_data['sys_status']:
                sys_status = telemetry_data['sys_status']
                battery_info = BatteryInfo()
                if safe_hasattr(sys_status, 'voltage_battery'):
                    voltage = safe_getattr(sys_status, 'voltage_battery', 0)
                    if voltage > 0:
                        battery_info.voltage = voltage / 1000.0
                if safe_hasattr(sys_status, 'current_battery'):
                    current = safe_getattr(sys_status, 'current_battery', -1)
                    if current != -1:
                        battery_info.current = current / 100.0
                if safe_hasattr(sys_status, 'battery_remaining'):
                    remaining = safe_getattr(sys_status, 'battery_remaining', -1)
                    if remaining != -1:
                        battery_info.remaining = remaining / 100.0
                        battery_info.level = remaining

            # Parse attitude data
            if telemetry_data['attitude']:
                attitude = telemetry_data['attitude']
                attitude_info = AttitudeInfo()
                if safe_hasattr(attitude, 'pitch'):
                    attitude_info.pitch = safe_getattr(attitude, 'pitch')
                if safe_hasattr(attitude, 'roll'):
                    attitude_info.roll = safe_getattr(attitude, 'roll')
                if safe_hasattr(attitude, 'yaw'):
                    attitude_info.yaw = safe_getattr(attitude, 'yaw')

            # Parse enhanced location data
            if telemetry_data['global_position']:
                global_pos = telemetry_data['global_position']
                if not location_info:
                    location_info = LocationInfo()
                if safe_hasattr(global_pos, 'lat'):
                    lat = safe_getattr(global_pos, 'lat', 0)
                    if lat != 0:
                        location_info.latitude = lat / 1e7
                if safe_hasattr(global_pos, 'lon'):
                    lon = safe_getattr(global_pos, 'lon', 0)
                    if lon != 0:
                        location_info.longitude = lon / 1e7
                if safe_hasattr(global_pos, 'alt'):
                    location_info.altitude = safe_getattr(global_pos, 'alt') / 1000.0
                if safe_hasattr(global_pos, 'relative_alt'):
                    location_info.relative_altitude = safe_getattr(global_pos, 'relative_alt') / 1000.0
                if safe_hasattr(global_pos, 'hdg'):
                    hdg = safe_getattr(global_pos, 'hdg', 65535)
                    if hdg != 65535:
                        location_info.heading = hdg / 100.0

            # Parse speed data
            if telemetry_data['vfr_hud']:
                vfr_hud = telemetry_data['vfr_hud']
                if not location_info:
                    location_info = LocationInfo()
                if safe_hasattr(vfr_hud, 'groundspeed'):
                    location_info.groundspeed = safe_getattr(vfr_hud, 'groundspeed')
                if safe_hasattr(vfr_hud, 'airspeed'):
                    location_info.airspeed = safe_getattr(vfr_hud, 'airspeed')
                if safe_hasattr(vfr_hud, 'heading') and not location_info.heading:
                    location_info.heading = safe_getattr(vfr_hud, 'heading')

            return DroneStatus(
                connected=True,
                armed=armed,
                mode=current_mode,
                system_id=safe_getattr(drone_connection, 'target_system', None),
                component_id=safe_getattr(drone_connection, 'target_component', None),
                gps=gps_info if gps_info and (gps_info.fix_type is not None) else None,
                battery=battery_info if battery_info and (battery_info.voltage is not None) else None,
                location=location_info if location_info and (location_info.latitude is not None or location_info.altitude is not None) else None,
                attitude=attitude_info if attitude_info and (attitude_info.pitch is not None) else None,
                last_heartbeat=telemetry_data['last_update'] if telemetry_data['last_update'] > 0 else time.time()
            )
        else:
            return DroneStatus(connected=False, armed=False)

    except Exception as e:
        logger.error(f"Status check failed: {str(e)}")
        return DroneStatus(connected=False, armed=False)

# Run the application
if __name__ == "__main__":
    import uvicorn
    uvicorn.run(app, host="0.0.0.0", port=8000, log_level="info")
