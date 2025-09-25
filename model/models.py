"""
Drone Control API - Data Models

This module contains all Pydantic models for request/response validation
and data structures used throughout the drone control system.
"""

from pydantic import BaseModel, Field
from typing import Dict, Any, List, Optional, Union
from enum import Enum

# Enums for validation
class DroneStatus(str, Enum):
    SUCCESS = "success"
    ERROR = "error"
    WARNING = "warning"
    INFO = "info"

class FlightMode(str, Enum):
    STABILIZE = "STABILIZE"
    ACRO = "ACRO"
    ALT_HOLD = "ALT_HOLD"
    AUTO = "AUTO"
    GUIDED = "GUIDED"
    LOITER = "LOITER"
    RTL = "RTL"
    CIRCLE = "CIRCLE"
    LAND = "LAND"
    DRIFT = "DRIFT"
    SPORT = "SPORT"
    FLIP = "FLIP"
    AUTOTUNE = "AUTOTUNE"
    POSHOLD = "POSHOLD"

class GPSFixType(int, Enum):
    """GPS Fix Types from MAVLink specification"""
    NO_GPS = 0        # No GPS connected
    NO_FIX = 1        # No position information, GPS is connected
    FIX_2D = 2        # 2D position
    FIX_3D = 3        # 3D position
    DGPS = 4          # DGPS/SBAS aided 3D position
    RTK_FLOAT = 5     # RTK float, 3D position
    RTK_FIXED = 6     # RTK fixed, 3D position
    STATIC = 7        # Static fixed, typically used for base stations
    PPP = 8           # PPP, 3D position

# Base Response Models
class BaseResponse(BaseModel):
    """Base response model with common fields"""
    status: str
    message: str
    timestamp: float = Field(default_factory=lambda: __import__('time').time())

class DroneResponse(BaseResponse):
    """Standard drone operation response"""
    details: str = ""
    error_code: Optional[str] = None
    recommendations: List[str] = []

class ArmingResponse(BaseResponse):
    """Arming-specific response with additional fields"""
    details: str = ""
    armed: bool = False
    error_code: Optional[str] = None
    pre_arm_checks: Dict[str, Any] = {}
    recommendations: List[str] = []

# Request Models
class ConnectionRequest(BaseModel):
    """Connection configuration request"""
    connection_string: Optional[str] = "/dev/ttyACM0"
    timeout: Optional[int] = 10
    baud_rate: Optional[int] = 57600

class ModeRequest(BaseModel):
    """Flight mode change request"""
    mode: FlightMode = FlightMode.GUIDED

class ThrottleRequest(BaseModel):
    """Throttle control request"""
    throttle: int = Field(ge=1000, le=2000, description="Throttle value (1000-2000)")

class ForceArmRequest(BaseModel):
    """Force arm request with confirmation"""
    force: bool = True
    bypass_safety: bool = False
    confirmation: str = Field(..., description="Type 'I_UNDERSTAND_THE_RISKS' to confirm")

# Status Models
class SystemStatus(BaseModel):
    """System status information"""
    connected: bool = False
    connection_type: str = ""
    target_system: int = 0
    last_heartbeat: float = 0.0
    errors: List[Union[str, Dict[str, Any]]] = []
    warnings: List[Union[str, Dict[str, Any]]] = []
    uptime: float = 0.0
    boot_time: float = Field(default_factory=lambda: __import__('time').time())

class FlightStatus(BaseModel):
    """Flight status information"""
    mode: str = "UNKNOWN"
    armed: bool = False
    armable: bool = False
    ground_speed: float = 0.0
    air_speed: float = 0.0
    climb_rate: float = 0.0
    throttle: int = 0
    max_speed_achieved: float = 0.0
    flight_time: float = 0.0

class LocationStatus(BaseModel):
    """Location and position information"""
    latitude: float = -35.363261
    longitude: float = 149.16523
    altitude_relative: float = 0.0
    altitude_msl: float = 584.0
    heading: float = 0.0
    distance_from_home: float = 0.0
    home_latitude: float = 0.0
    home_longitude: float = 0.0

class GPSStatus(BaseModel):
    """GPS status information"""
    fix_type: GPSFixType = GPSFixType.NO_GPS  # Now supports values 0-8
    satellites_visible: int = 0
    satellites_used: int = 0
    hdop: float = 0.0
    vdop: float = 0.0
    speed_accuracy: float = 0.0
    horizontal_accuracy: float = 0.0
    vertical_accuracy: float = 0.0
    latitude: float = 0.0
    longitude: float = 0.0
    altitude_msl: float = 0.0
    status: str = "NO_FIX"
    last_fix_time: float = 0.0

# Rest of your models remain the same...
class BatteryStatus(BaseModel):
    """Battery status information"""
    voltage: float = 12.6
    current: float = 0.0
    remaining: int = 100
    consumed: float = 0.0
    temperature: float = 0.0
    cell_voltages: List[float] = []
    status: str = "UNKNOWN"
    time_remaining: int = 0

class SensorStatus(BaseModel):
    """Sensor status information"""
    accelerometer: Dict[str, Any] = {"x": 0.0, "y": 0.0, "z": 0.0, "status": "UNKNOWN"}
    gyroscope: Dict[str, Any] = {"x": 0.0, "y": 0.0, "z": 0.0, "status": "UNKNOWN"}
    magnetometer: Dict[str, Any] = {"x": 0.0, "y": 0.0, "z": 0.0, "status": "UNKNOWN"}
    barometer: Dict[str, Any] = {"pressure": 0.0, "altitude": 0.0, "temperature": 0.0, "status": "UNKNOWN"}
    temperature: float = 0.0

class PerformanceStatus(BaseModel):
    """Performance metrics"""
    cpu_usage: float = 0.0
    ram_usage: float = 0.0
    disk_usage: float = 0.0
    network_usage: Dict[str, int] = {"rx": 0, "tx": 0}

class PreArmCheck(BaseModel):
    """Individual pre-arm check status"""
    status: str = "UNKNOWN"
    message: str = ""

class PreArmChecks(BaseModel):
    """All pre-arm check statuses"""
    gps: PreArmCheck = PreArmCheck()
    battery: PreArmCheck = PreArmCheck()
    compass: PreArmCheck = PreArmCheck()
    barometer: PreArmCheck = PreArmCheck()
    accelerometer: PreArmCheck = PreArmCheck()
    gyroscope: PreArmCheck = PreArmCheck()
    safety: PreArmCheck = PreArmCheck()
    parameters: PreArmCheck = PreArmCheck()
    rc: PreArmCheck = PreArmCheck()
    sensors: PreArmCheck = PreArmCheck()

class MissionStatus(BaseModel):
    """Mission status information"""
    waypoint_count: int = 0
    current_waypoint: int = 0
    mission_active: bool = False
    guided_mission_active: bool = False
    mission_state: str = "NONE"

class CompleteStatus(BaseModel):
    """Complete drone status model"""
    system: SystemStatus = SystemStatus()
    flight: FlightStatus = FlightStatus()
    location: LocationStatus = LocationStatus()
    gps: GPSStatus = GPSStatus()
    battery: BatteryStatus = BatteryStatus()
    sensors: SensorStatus = SensorStatus()
    performance: PerformanceStatus = PerformanceStatus()
    mission: MissionStatus = MissionStatus()
    pre_arm_checks: PreArmChecks = PreArmChecks()
    timestamp: float = Field(default_factory=lambda: __import__('time').time())

# Continue with rest of your models...
class Waypoint(BaseModel):
    """Mission waypoint definition"""
    seq: int
    frame: int = 3
    command: int = 16
    current: int = 0
    autocontinue: int = 1
    param1: float = 0.0
    param2: float = 0.0
    param3: float = 0.0
    param4: float = 0.0
    x: float
    y: float
    z: float

class MissionRequest(BaseModel):
    """Mission upload request"""
    waypoints: List[Waypoint]
    auto_start: bool = False

class MissionResponse(BaseResponse):
    """Mission operation response"""
    waypoint_count: int = 0
    mission_id: Optional[str] = None

class DroneConfig(BaseModel):
    """Drone configuration settings"""
    connection_string: str = "/dev/ttyACM0"
    baud_rate: int = 57600
    timeout: int = 10
    auto_reconnect: bool = True
    telemetry_rate: int = 2
    safety_checks_enabled: bool = True
    max_throttle: int = 2000
    min_throttle: int = 1000

class UICommand(BaseModel):
    """UI command structure"""
    command: str
    parameters: Dict[str, Any] = {}
    timestamp: float = Field(default_factory=lambda: __import__('time').time())

class UIResponse(BaseModel):
    """UI response structure"""
    success: bool
    data: Any = None
    message: str = ""
    timestamp: float = Field(default_factory=lambda: __import__('time').time())

class DroneError(BaseModel):
    """Drone error information"""
    error_code: str
    error_type: str
    message: str
    details: str = ""
    timestamp: float = Field(default_factory=lambda: __import__('time').time())
    recommendations: List[str] = []

class ValidationError(BaseModel):
    """Input validation error"""
    field: str
    message: str
    invalid_value: Any = None

class LocationRequest(BaseModel):
    lat: float
    lon: float
    alt: float = 10.0
