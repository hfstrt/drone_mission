"""
Drone Connection Management Module (with inline FastAPI endpoints)

- Manages serial/UDP/TCP MAVLink connections
- Adds inline FastAPI router so endpoints live with this class
- Uses SET_MESSAGE_INTERVAL when possible; falls back to REQUEST_DATA_STREAM
"""

from typing import Optional, Dict, Any
import time
import threading
from pymavlink import mavutil

# Optional FastAPI
try:
    from fastapi import APIRouter, HTTPException
    from pydantic import BaseModel
    FASTAPI_AVAILABLE = True
except Exception:
    FASTAPI_AVAILABLE = False

# Check pyserial availability at module level
try:
    import serial
    import serial.tools.list_ports
    SERIAL_AVAILABLE = True
    print("✅ pyserial installed successfully")

    # List available COM ports at startup
    ports = serial.tools.list_ports.comports()
    print("📡 Available COM ports:")
    for port in ports:
        print(f"  - {port.device}: {port.description}")

except ImportError as e:
    SERIAL_AVAILABLE = False
    print(f"❌ Serial not installed: {e}")


class DroneConnector:
    def __init__(self):
        # Defaults can be overridden on connect()
        # self.connection_string = "/dev/ttyACM0"  # Linux
        self.connection_string = "COM20"  # Windows default
        self.connection: Optional[mavutil.mavlink_connection] = None
        self.connected = False
        self.target_system = 0
        self.last_heartbeat = 0.0
        self.connection_monitor_thread = None
        self.monitoring = False
        self.connection_attempts = 0
        self.last_error = None

    # ---------------- Core ops ----------------
    def connect(self, connection_string: str = None, timeout: int = 10, baud: int = 57600) -> Dict[str, Any]:
        """Connect to drone with enhanced error handling and monitoring"""
        if connection_string:
            self.connection_string = connection_string

        self.connection_attempts += 1
        print(f"🚁 Connection attempt #{self.connection_attempts} to {self.connection_string}...")

        try:
            # Check if pyserial is available
            if not SERIAL_AVAILABLE:
                return {
                    "status": "error",
                    "message": "❌ pyserial module missing",
                    "details": "Serial communication library not installed",
                    "recommendations": [
                        "Install pyserial: pip install pyserial",
                        "Install pymavlink: pip install pymavlink",
                        "Restart your application after installation"
                    ]
                }

            # Check if COM port exists (Windows)
            if self.connection_string.startswith('COM'):
                try:
                    available_ports = [port.device for port in serial.tools.list_ports.comports()]
                    print(f"📡 Available ports: {available_ports}")
                    if self.connection_string not in available_ports:
                        return {
                            "status": "error",
                            "message": f"❌ Port {self.connection_string} not found",
                            "details": f"Available ports: {', '.join(available_ports) if available_ports else 'None'}",
                            "recommendations": [
                                "Check if device is connected",
                                "Verify correct COM port number in Device Manager",
                                "Check USB cable connection",
                                "Install device drivers if needed",
                                f"Try one of: {', '.join(available_ports) if available_ports else 'No ports available'}"
                            ]
                        }
                except Exception as e:
                    print(f"⚠️ Could not check available ports: {e}")

            # Close existing connection if any
            if self.connection:
                try:
                    print("🔄 Closing existing connection...")
                    self.monitoring = False
                    self.connection.close()
                    time.sleep(0.5)
                except Exception as e:
                    print(f"⚠️ Error closing existing connection: {e}")
                finally:
                    self.connection = None

            # Create new connection
            print(f"🔧 Creating connection with timeout={timeout}s, baud={baud}...")
            try:
                kwargs = dict(timeout=timeout, autoreconnect=True, dialect='ardupilotmega')
                if self._is_serial_uri(self.connection_string):
                    kwargs["baud"] = baud

                self.connection = mavutil.mavlink_connection(self.connection_string, **kwargs)
            except Exception as conn_error:
                return {
                    "status": "error",
                    "message": "❌ Failed to create connection",
                    "details": f"Connection creation error: {str(conn_error)}",
                    "recommendations": [
                        "Check if port is accessible",
                        "Try different baud rate (57600, 115200, 921600)",
                        "Close other applications using the port",
                        "Run as administrator if permission issues"
                    ]
                }

            print("⏳ Waiting for heartbeat...")
            start_time = time.time()

            while time.time() - start_time < timeout:
                elapsed = int(time.time() - start_time)
                if elapsed % 2 == 0:
                    print(f"⏳ Waiting for heartbeat... ({elapsed}/{timeout}s)")

                msg = self.connection.recv_match(type='HEARTBEAT', blocking=False, timeout=1.0)
                if msg:
                    self.connected = True
                    # Use mavutil's resolved target ids if available
                    self.target_system = self.connection.target_system or getattr(msg, 'get_srcSystem', lambda: 0)()
                    self.last_heartbeat = time.time()

                    print(f"✅ Heartbeat received! Connection established")
                    print(f"📋 System ID: {self.target_system}")
                    print(f"🎯 Autopilot: {msg.autopilot} (Type: {msg.type})")
                    print(f"🔄 Base Mode: {msg.base_mode}")
                    print(f"📡 System Status: {msg.system_status}")

                    # Start connection monitoring
                    self.start_connection_monitoring()

                    # Request message rates
                    self.configure_message_rates()

                    return {
                        "status": "success",
                        "message": "✅ Successfully connected to drone",
                        "details": f"Connected to system {self.target_system}",
                        "connection_string": self.connection_string,
                        "target_system": self.target_system,
                        "autopilot_type": msg.autopilot,
                        "vehicle_type": msg.type,
                        "base_mode": msg.base_mode,
                        "system_status": msg.system_status,
                        "connection_attempts": self.connection_attempts,
                        "timestamp": time.time()
                    }

            # Timeout reached without heartbeat
            self.connected = False
            error_details = f"No heartbeat received within {timeout} seconds"
            return {
                "status": "error",
                "message": "❌ Connection timeout - No heartbeat received",
                "details": error_details,
                "connection_attempts": self.connection_attempts,
                "recommendations": [
                    "✅ Check if flight controller is powered on and booted",
                    "✅ Verify cable/network is working",
                    "✅ Confirm correct port (COM, /dev/tty*, tcp:host:port, udp:host:port)",
                    "✅ Close other software (Mission Planner, QGC, Arduino IDE)",
                    "✅ Try different baud rates: 57600, 115200, 921600 (serial only)",
                    f"✅ Increase timeout (current: {timeout}s, try 15–20s)"
                ]
            }

        except Exception as e:
            self.connected = False
            error_msg = str(e)
            self.last_error = error_msg
            print(f"❌ Connection exception: {error_msg}")

            # Heuristic recommendations
            recs = self._recommendations_from_error(error_msg)

            return {
                "status": "error",
                "message": "❌ Connection failed",
                "details": f"Exception: {error_msg}",
                "connection_attempts": self.connection_attempts,
                "last_error": error_msg,
                "recommendations": recs
            }

    def disconnect(self) -> Dict[str, Any]:
        """Safely disconnect from drone"""
        try:
            print("🔌 Disconnecting from drone...")

            # Stop monitoring first
            self.monitoring = False
            self.connected = False

            # Wait for monitoring thread to stop
            if self.connection_monitor_thread and self.connection_monitor_thread.is_alive():
                self.connection_monitor_thread.join(timeout=2.0)

            # Close connection
            if self.connection:
                try:
                    # Best-effort final heartbeat
                    if hasattr(self.connection, 'mav'):
                        try:
                            self.connection.mav.heartbeat_send(
                                mavutil.mavlink.MAV_TYPE_GCS,
                                mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                                0, 0, 0
                            )
                        except:
                            pass
                    self.connection.close()
                    time.sleep(0.2)
                except Exception as e:
                    print(f"⚠️ Error during connection close: {e}")
                finally:
                    self.connection = None

            # Reset connection state
            self.target_system = 0
            self.last_heartbeat = 0.0

            print("✅ Successfully disconnected from drone")

            return {
                "status": "success",
                "message": "✅ Successfully disconnected",
                "details": "Connection closed safely and resources cleaned up"
            }

        except Exception as e:
            return {
                "status": "error",
                "message": "❌ Disconnect error",
                "details": str(e)
            }

    # ---------------- Monitoring ----------------
    def start_connection_monitoring(self):
        """Start background connection monitoring"""
        if self.monitoring:
            return

        self.monitoring = True
        self.connection_monitor_thread = threading.Thread(
            target=self._monitor_connection,
            daemon=True,
            name="DroneConnectionMonitor"
        )
        self.connection_monitor_thread.start()
        print("📡 Connection monitoring started")

    def _monitor_connection(self):
        """Background connection monitoring with improved error handling"""
        consecutive_failures = 0
        max_failures = 10

        print("📡 Connection monitoring thread started")

        while self.monitoring and self.connected:
            try:
                msg = self.connection.recv_match(
                    type='HEARTBEAT',
                    blocking=False,
                    timeout=1.0
                )

                if msg:
                    self.last_heartbeat = time.time()
                    consecutive_failures = 0
                else:
                    heartbeat_age = time.time() - self.last_heartbeat
                    if heartbeat_age > 8.0:
                        consecutive_failures += 1
                        print(f"⚠️ No heartbeat for {heartbeat_age:.1f}s (failure #{consecutive_failures})")
                        if consecutive_failures >= max_failures:
                            print("❌ Connection lost - too many heartbeat failures")
                            self.connected = False
                            break

            except Exception as e:
                consecutive_failures += 1
                print(f"📡 Monitor error (#{consecutive_failures}): {e}")
                if consecutive_failures >= max_failures:
                    print("❌ Connection lost - too many monitor errors")
                    self.connected = False
                    break
                time.sleep(1)

            time.sleep(0.5)

        self.monitoring = False
        print("📡 Connection monitoring stopped")

    # ---------------- Message rates ----------------
    def configure_message_rates(self):
        """Request message intervals (preferred) with fallback to legacy streams."""
        if not self.is_connected():
            return

        try:
            # Preferred: MAV_CMD_SET_MESSAGE_INTERVAL (in microseconds)
            def set_rate(msg_id: int, hz: float):
                interval_us = -1 if hz <= 0 else int(1_000_000 / hz)
                self.connection.mav.command_long_send(
                    self.target_system,
                    self.connection.target_component,
                    mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                    0,
                    float(msg_id),
                    float(interval_us),
                    0, 0, 0, 0, 0
                )

            set_rate(mavutil.mavlink.MAVLINK_MSG_ID_SYS_STATUS, 1.0)
            set_rate(mavutil.mavlink.MAVLINK_MSG_ID_VFR_HUD, 2.0)
            set_rate(mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 5.0)
            set_rate(mavutil.mavlink.MAVLINK_MSG_ID_GPS_RAW_INT, 2.0)
            # Optional: EKF_STATUS_REPORT if needed by status monitor
            try:
                set_rate(mavutil.mavlink.MAVLINK_MSG_ID_EKF_STATUS_REPORT, 1.0)
            except Exception:
                pass

            print("✅ Message intervals configured")

        except Exception as e:
            print(f"⚠️ SET_MESSAGE_INTERVAL failed, falling back to REQUEST_DATA_STREAM: {e}")
            self.request_data_streams()

    def request_data_streams(self):
        """Legacy: request data streams from autopilot."""
        if not self.is_connected():
            return
        try:
            print("📊 Requesting data streams (legacy)...")
            # System status
            self.connection.mav.request_data_stream_send(
                self.target_system,
                self.connection.target_component,
                mavutil.mavlink.MAV_DATA_STREAM_EXTENDED_STATUS,
                2, 1
            )
            # Position
            self.connection.mav.request_data_stream_send(
                self.target_system,
                self.connection.target_component,
                mavutil.mavlink.MAV_DATA_STREAM_POSITION,
                5, 1
            )
            # Raw sensors (includes GPS)
            self.connection.mav.request_data_stream_send(
                self.target_system,
                self.connection.target_component,
                mavutil.mavlink.MAV_DATA_STREAM_RAW_SENSORS,
                2, 1
            )
            print("✅ Data streams requested")
        except Exception as e:
            print(f"Data stream request failed: {e}")

    # ---------------- Utilities ----------------
    def is_connected(self) -> bool:
        """Check if drone is connected and responding"""
        if not self.connected or not self.connection:
            return False
        return time.time() - self.last_heartbeat < 10.0

    def get_connection(self) -> Optional[mavutil.mavlink_connection]:
        """Get the MAVLink connection object if connected"""
        return self.connection if self.is_connected() else None

    def get_connection_info(self) -> Dict[str, Any]:
        """Get detailed connection information"""
        return {
            "connected": self.is_connected(),
            "connection_string": self.connection_string,
            "target_system": self.target_system,
            "last_heartbeat": self.last_heartbeat,
            "heartbeat_age": time.time() - self.last_heartbeat if self.last_heartbeat > 0 else -1,
            "monitoring": self.monitoring,
            "connection_attempts": self.connection_attempts,
            "last_error": self.last_error
        }

    def send_heartbeat(self):
        """Send heartbeat to drone to maintain connection"""
        if not self.is_connected():
            return False
        try:
            self.connection.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_GCS,
                mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                0, 0, 0
            )
            return True
        except Exception as e:
            print(f"Heartbeat send failed: {e}")
            return False

    def ping_drone(self) -> Dict[str, Any]:
        """Ping drone to test connection"""
        if not self.is_connected():
            return {"status": "error", "message": "Not connected to drone"}

        try:
            ping_time = time.time()
            self.connection.mav.ping_send(
                int(ping_time * 1000000),
                0,
                self.target_system,
                self.connection.target_component
            )
            start_wait = time.time()
            while time.time() - start_wait < 2.0:
                msg = self.connection.recv_match(type='PING', blocking=False, timeout=0.1)
                if msg:
                    rtt = (time.time() - ping_time) * 1000
                    return {
                        "status": "success",
                        "message": "✅ Ping successful",
                        "details": f"Round trip time: {rtt:.1f}ms",
                        "rtt_ms": rtt
                    }
            return {"status": "warning", "message": "⚠️ Ping sent but no response", "details": "Link may be slow or unstable"}
        except Exception as e:
            return {"status": "error", "message": "❌ Ping failed", "details": str(e)}

    def get_available_ports(self) -> Dict[str, Any]:
        """Get list of available COM ports"""
        if not SERIAL_AVAILABLE:
            return {"ports": [], "error": "pyserial not installed"}
        try:
            ports = []
            for port in serial.tools.list_ports.comports():
                ports.append({
                    "device": port.device,
                    "description": port.description,
                    "manufacturer": getattr(port, 'manufacturer', 'Unknown')
                })
            return {"ports": ports, "count": len(ports), "current": self.connection_string}
        except Exception as e:
            return {"ports": [], "error": str(e)}

    # ---------------- Helpers ----------------
    @staticmethod
    def _is_serial_uri(uri: str) -> bool:
        return uri.startswith("COM") or uri.startswith("/dev/")

    @staticmethod
    def _is_com_port(uri: str) -> bool:
        return uri.upper().startswith("COM")

    @staticmethod
    def _recommendations_from_error(error_msg: str):
        em = error_msg.lower()
        if "access is denied" in em or "permission denied" in em:
            return [
                "🔑 Permission Issues:",
                "  • Run application as Administrator",
                "  • Close other applications using the COM port",
                "  • Check if the OS has the port locked"
            ]
        if "device not found" in em or "no such file" in em:
            return [
                "📱 Device Issues:",
                "  • Check USB/network connection",
                "  • Verify device is powered on",
                "  • Install or update device drivers",
                "  • Try different USB port"
            ]
        if "timeout" in em:
            return [
                "⏰ Timeout Issues:",
                "  • Increase connection timeout",
                "  • Verify correct baud rate (serial)",
                "  • Confirm IP/port and link is reachable (net)"
            ]
        if "port already open" in em or "busy" in em:
            return [
                "🚫 Port Busy:",
                "  • Close Mission Planner/QGroundControl/Arduino IDE",
                "  • Restart application",
                "  • Reboot if still busy"
            ]
        return [
            "🔧 General troubleshooting:",
            "  • Check hardware connections",
            "  • Verify COM or tcp/udp string",
            "  • Try a different baud",
            "  • Check system logs"
        ]

    # ---------------- Inline FastAPI endpoints ----------------
    def build_router(self) -> "APIRouter":
        """
        Returns an APIRouter bound to this instance under /connect:
          POST /connect/open       -> connect
          POST /connect/close      -> disconnect
          GET  /connect/info       -> get_connection_info
          GET  /connect/ports      -> get_available_ports
          POST /connect/heartbeat  -> send_heartbeat
          POST /connect/ping       -> ping_drone
        """
        if not FASTAPI_AVAILABLE:
            raise RuntimeError("fastapi is not installed; cannot build router")

        router = APIRouter(prefix="/connect", tags=["Connection"])

        class ConnectRequest(BaseModel):
            connection_string: Optional[str] = None
            timeout: int = 10
            baud: int = 57600

        @router.post("/open")
        async def connect_open(req: ConnectRequest):
            result = self.connect(connection_string=req.connection_string or self.connection_string,
                                  timeout=req.timeout, baud=req.baud)
            if result.get("status") != "success":
                raise HTTPException(status_code=400, detail=result.get("message", "Connect failed"))
            return result

        @router.post("/close")
        async def connect_close():
            return self.disconnect()

        @router.get("/info")
        async def connect_info():
            return self.get_connection_info()

        @router.get("/ports")
        async def connect_ports():
            return self.get_available_ports()

        @router.post("/heartbeat")
        async def connect_heartbeat():
            ok = self.send_heartbeat()
            if not ok:
                raise HTTPException(status_code=400, detail="Failed to send heartbeat or not connected")
            return {"status": "success", "message": "Heartbeat sent"}

        @router.post("/ping")
        async def connect_ping():
            result = self.ping_drone()
            if result.get("status") == "error":
                raise HTTPException(status_code=400, detail=result.get("message", "Ping failed"))
            return result

        return router
