"""
Drone Connection Management Module

This module handles all drone connection operations including
connection establishment, monitoring, and error handling.
"""

from pymavlink import mavutil
import time
import threading
from typing import Optional, Dict, Any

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
        # self.connection_string = "/dev/ttyACM0"  # Linux
        self.connection_string = "COM13"  # Windows
        self.connection: Optional[mavutil.mavlink_connection] = None
        self.connected = False
        self.target_system = 0
        self.last_heartbeat = 0.0
        self.connection_monitor_thread = None
        self.monitoring = False
        self.connection_attempts = 0  # Track connection attempts
        self.last_error = None  # Store last error for debugging

    def connect(self, connection_string: str = None, timeout: int = 10) -> Dict[str, Any]:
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
                    self.monitoring = False  # Stop monitoring first
                    self.connection.close()
                    time.sleep(0.5)  # Small delay to ensure clean closure
                except Exception as e:
                    print(f"⚠️ Error closing existing connection: {e}")
                finally:
                    self.connection = None

            # Create new connection with optimized parameters
            print(f"🔧 Creating connection with timeout={timeout}s, baud=57600...")

            try:
                self.connection = mavutil.mavlink_connection(
                    self.connection_string,
                    baud=57600,
                    timeout=timeout,
                    autoreconnect=True,
                    dialect='ardupilotmega'  # Specify ArduPilot dialect
                )
            except Exception as conn_error:
                return {
                    "status": "error",
                    "message": "❌ Failed to create connection",
                    "details": f"Connection creation error: {str(conn_error)}",
                    "recommendations": [
                        "Check if port is accessible",
                        "Try different baud rate (115200, 921600)",
                        "Close other applications using the port",
                        "Run as administrator if permission issues"
                    ]
                }

            print("⏳ Waiting for heartbeat...")
            start_time = time.time()
            heartbeat_received = False

            # Wait for heartbeat with better progress indication
            while time.time() - start_time < timeout:
                elapsed = int(time.time() - start_time)
                if elapsed % 2 == 0:  # Print every 2 seconds
                    print(f"⏳ Waiting for heartbeat... ({elapsed}/{timeout}s)")

                msg = self.connection.recv_match(type='HEARTBEAT', blocking=False, timeout=1.0)
                if msg:
                    self.connected = True
                    self.target_system = self.connection.target_system
                    self.last_heartbeat = time.time()
                    heartbeat_received = True

                    print(f"✅ Heartbeat received! Connection established")
                    print(f"📋 System ID: {self.target_system}")
                    print(f"🎯 Autopilot: {msg.autopilot} (Type: {msg.type})")
                    print(f"🔄 Base Mode: {msg.base_mode}")
                    print(f"📡 System Status: {msg.system_status}")

                    # Start connection monitoring
                    self.start_connection_monitoring()

                    # Request data streams
                    self.request_data_streams()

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
                    "✅ Verify USB cable is working (try different cable)",
                    "✅ Confirm correct COM port in Device Manager",
                    "✅ Close other software (Mission Planner, QGC, Arduino IDE)",
                    "✅ Try different baud rates: 115200, 921600",
                    f"✅ Increase timeout (current: {timeout}s, try 15-20s)",
                    "✅ Check flight controller firmware is compatible",
                    "✅ Try rebooting flight controller"
                ]
            }

        except Exception as e:
            self.connected = False
            error_msg = str(e)
            self.last_error = error_msg
            print(f"❌ Connection exception: {error_msg}")

            # Enhanced error analysis
            recommendations = []

            if "access is denied" in error_msg.lower() or "permission denied" in error_msg.lower():
                recommendations = [
                    "🔑 Permission Issues:",
                    "  • Run application as Administrator",
                    "  • Close other applications using the COM port",
                    "  • Check if Windows has COM port locked"
                ]
            elif "device not found" in error_msg.lower() or "no such file" in error_msg.lower():
                recommendations = [
                    "📱 Device Issues:",
                    "  • Check USB cable connection",
                    "  • Verify device is powered on",
                    "  • Install or update device drivers",
                    "  • Try different USB port"
                ]
            elif "timeout" in error_msg.lower():
                recommendations = [
                    "⏰ Timeout Issues:",
                    "  • Increase connection timeout",
                    "  • Check flight controller is responding",
                    "  • Verify correct baud rate",
                    "  • Try reconnecting"
                ]
            elif "port already open" in error_msg.lower() or "busy" in error_msg.lower():
                recommendations = [
                    "🚫 Port Busy:",
                    "  • Close Mission Planner",
                    "  • Close QGroundControl",
                    "  • Close Arduino IDE",
                    "  • Restart application",
                    "  • Reboot system if needed"
                ]
            else:
                recommendations = [
                    "🔧 General troubleshooting:",
                    "  • Check hardware connections",
                    "  • Verify COM port number",
                    "  • Try different baud rate",
                    "  • Check system logs"
                ]

            return {
                "status": "error",
                "message": "❌ Connection failed",
                "details": f"Exception: {error_msg}",
                "connection_attempts": self.connection_attempts,
                "last_error": error_msg,
                "recommendations": recommendations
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
                    # Send a final message if possible
                    if hasattr(self.connection, 'mav'):
                        try:
                            self.connection.mav.heartbeat_send(
                                mavutil.mavlink.MAV_TYPE_GCS,
                                mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                                0, 0, 0
                            )
                        except:
                            pass  # Ignore errors during final heartbeat

                    self.connection.close()
                    time.sleep(0.2)  # Small delay for clean closure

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
                # Check for heartbeat messages
                msg = self.connection.recv_match(
                    type='HEARTBEAT',
                    blocking=False,
                    timeout=1.0
                )

                if msg:
                    self.last_heartbeat = time.time()
                    consecutive_failures = 0  # Reset failure count

                    # Optional: Process heartbeat data
                    # print(f"💓 Heartbeat: System {msg.get_srcSystem()}, Status {msg.system_status}")

                else:
                    # Check if heartbeat is too old
                    heartbeat_age = time.time() - self.last_heartbeat
                    if heartbeat_age > 8.0:  # Increased threshold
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

                time.sleep(1)  # Wait longer on error

            time.sleep(0.5)  # Standard monitoring interval

        self.monitoring = False
        print("📡 Connection monitoring stopped")

    # Rest of your methods remain the same...
    def request_data_streams(self):
        """Request essential data streams from drone"""
        if not self.is_connected():
            return

        try:
            print("📊 Requesting data streams...")

            # Request system status
            self.connection.mav.request_data_stream_send(
                self.target_system,
                self.connection.target_component,
                mavutil.mavlink.MAV_DATA_STREAM_EXTENDED_STATUS,
                2, 1  # 2Hz
            )

            # Request position data
            self.connection.mav.request_data_stream_send(
                self.target_system,
                self.connection.target_component,
                mavutil.mavlink.MAV_DATA_STREAM_POSITION,
                2, 1  # 2Hz
            )

            # Request GPS data
            self.connection.mav.request_data_stream_send(
                self.target_system,
                self.connection.target_component,
                mavutil.mavlink.MAV_DATA_STREAM_RAW_SENSORS,
                2, 1  # 2Hz
            )

            print("✅ Data streams requested")

        except Exception as e:
            print(f"Data stream request failed: {e}")

    def is_connected(self) -> bool:
        """Check if drone is connected and responding"""
        if not self.connected or not self.connection:
            return False

        # Check if heartbeat is recent (increased threshold)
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
            return {
                "status": "error",
                "message": "Not connected to drone"
            }

        try:
            # Send ping
            ping_time = time.time()
            self.connection.mav.ping_send(
                int(ping_time * 1000000),  # timestamp in microseconds
                0,  # ping sequence
                self.target_system,
                self.connection.target_component
            )

            # Wait for pong
            start_wait = time.time()
            while time.time() - start_wait < 2.0:
                msg = self.connection.recv_match(type='PING', blocking=False, timeout=0.1)
                if msg:
                    rtt = (time.time() - ping_time) * 1000  # Round trip time in ms
                    return {
                        "status": "success",
                        "message": f"✅ Ping successful",
                        "details": f"Round trip time: {rtt:.1f}ms",
                        "rtt_ms": rtt
                    }

            return {
                "status": "warning",
                "message": "⚠️ Ping sent but no response",
                "details": "Connection might be slow or unstable"
            }

        except Exception as e:
            return {
                "status": "error",
                "message": "❌ Ping failed",
                "details": str(e)
            }

    def get_available_ports(self) -> Dict[str, Any]:
        """Get list of available COM ports"""
        if not SERIAL_AVAILABLE:
            return {
                "ports": [],
                "error": "pyserial not installed"
            }

        try:
            ports = []
            for port in serial.tools.list_ports.comports():
                ports.append({
                    "device": port.device,
                    "description": port.description,
                    "manufacturer": getattr(port, 'manufacturer', 'Unknown')
                })

            return {
                "ports": ports,
                "count": len(ports),
                "current": self.connection_string
            }
        except Exception as e:
            return {
                "ports": [],
                "error": str(e)
            }
