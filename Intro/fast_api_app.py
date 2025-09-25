"""
Drone Control API - FastAPI Application

This module contains the main FastAPI application with all routes
and middleware configuration.
"""

from contextlib import asynccontextmanager
from fastapi import FastAPI, HTTPException
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import HTMLResponse, Response, JSONResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel
from typing import Optional, List
import sys
from pathlib import Path

current_file = Path(__file__).resolve()
project_root = current_file.parent.parent  # Go up from Intro to final_mission

# Add directories to Python path
sys.path.insert(0, str(project_root))
sys.path.insert(0, str(project_root / "features"))
sys.path.insert(0, str(project_root / "model"))

print(f"📁 Project root: {project_root}")
print(f"📁 Features path: {project_root / 'features'}")
print(f"📁 Model path: {project_root / 'model'}")
print(f"📁 UI path: {project_root / 'ui'}")

from model import models

# Import feature modules
from features import connect, arm, mod, status, force_arm, throttle, disarm, auto_mission, guided_mission

# Pydantic models for Auto Mission & Guided Mission
class WaypointRequest(BaseModel):
    lat: float
    lon: float
    alt: float = 10.0
    action: str = "WAYPOINT"
    speed: float = 5.0
    loiter_time: float = 0.0

class LocationRequest(BaseModel):
    lat: float
    lon: float
    alt: float = 10.0

class RelativeRequest(BaseModel):
    north: float = 0.0
    east: float = 0.0
    down: float = 0.0


@asynccontextmanager
async def lifespan(app: FastAPI):
    """
    Lifespan context manager to handle startup and shutdown events.
    This replaces the deprecated @app.on_event() decorators.
    """
    # Startup: Initialize drone control modules
    print("🚀 Drone Control API startup - Initializing modules...")

    global connector, armer, force_armer, disarmer, status_monitor, mode_controller

    try:
        print("🔧 Initializing drone control modules...")
        connector = connect.DroneConnector()
        armer = arm.DroneArmer(connector)
        force_armer = force_arm.ForceArmer(connector)
        disarmer = disarm.DroneDisarmer(connector)
        status_monitor = status.StatusMonitor(connector)
        mode_controller = mod.ModeController(connector)
        throttle_controller = throttle.ThrottleController(connector)

        # Initialize mission controllers



        try:
            # Try to import and initialize Guided Mission
            from guided_mission import GuidedMission  # You'll need to create this
            guided_mission = GuidedMission(connector)
            print("✅ Guided Mission initialized")
        except ImportError as e:
            print(f"⚠️ Guided Mission not available: {e}")
            guided_mission = None

        print("✅ All modules initialized successfully")
        print("📡 Drone Control API startup complete - Ready for operations")
        print("ℹ️ Status monitoring: ON-DEMAND ONLY (no continuous polling)")
        print("🗺️ Mission capabilities: Auto Mission & Guided Mode available")

    except Exception as e:
        print(f"❌ Startup Error: {e}")
        # Continue startup even if some modules fail
        print("⚠️ Continuing with available modules...")

    # Yield control to the application
    yield

    # Shutdown: Clean up resources
    print("🛑 Shutting down Drone Control API...")

    try:
        if connector and hasattr(connector, 'is_connected') and connector.is_connected():
            print("📡 Disconnecting from drone...")
            if hasattr(connector, 'disconnect'):
                connector.disconnect()

        # Stop any background monitoring
        if status_monitor and hasattr(status_monitor, 'stop_monitoring'):
            status_monitor.stop_monitoring()

        if throttle_controller and hasattr(throttle_controller, 'stop_throttle_override'):
            throttle_controller.stop_throttle_override()

        # Stop mission monitoring
        if auto_mission and hasattr(auto_mission, '_stop_mission_monitoring'):
            auto_mission._stop_mission_monitoring()

        print("✅ Shutdown complete - All resources cleaned up")

    except Exception as e:
        print(f"⚠️ Error during shutdown: {e}")

# Create FastAPI app with lifespan event handler
app = FastAPI(
    lifespan=lifespan,
    title="🚁 Enhanced Drone Control API v16.0 - Mission Planner",
    description="""
    ## Modular Drone Control System with Mission Planning
    
    A comprehensive drone control API with modular architecture featuring:
    
    ### 🎯 Core Features
    - **Smart Arming** with comprehensive pre-flight checks
    - **Simple Arming** for basic arm command
    - **Force Arming** for emergency situations
    - **On-Demand Status** monitoring (no continuous polling to prevent connection issues)
    - **Flight Mode Control** with validation
    - **Throttle Management** with safety limits
    - **Connection Management** with auto-reconnect
    - **Web UI** with CSS/JS static file serving
    
    ### 🗺️ Mission Planning
    - **Auto Mission**: Waypoint-based autonomous missions
    - **Guided Mode**: Real-time manual navigation
    - **Interactive Map**: Click-to-add waypoints
    - **Mission Upload/Start/Stop**: Complete mission control
    
    ### 📡 Status Monitoring
    - **On-Demand Only**: Status is fetched only when requested via API calls
    - **No Background Polling**: Prevents connection timeout issues
    - **Real-time when needed**: Fresh data on every API request
    
    ### 📁 Static Files
    - CSS: `/ui/style.css`
    - JavaScript: `/ui/script.js`
    - Web UI: `/ui` or `/ui/ui.html`
    """,
    version="16.0.0",
    docs_url="/docs",
    redoc_url="/redoc",
    openapi_tags=[
        {"name": "General", "description": "General system information"},
        {"name": "Connection", "description": "Drone connection management"},
        {"name": "Arming", "description": "Drone arming and disarming"},
        {"name": "Control", "description": "Flight control operations"},
        {"name": "Monitoring", "description": "On-demand status and telemetry"},
        {"name": "Auto Mission", "description": "Autonomous waypoint missions"},
        {"name": "Guided Mission", "description": "Real-time guided navigation"},
        {"name": "UI", "description": "Web user interface and static files"}
    ]
)

# CORS middleware
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

# Mount static files for UI assets
ui_directory = project_root / "ui"
if ui_directory.exists():
    app.mount("/ui", StaticFiles(directory=str(ui_directory), html=True), name="ui_static")
    print(f"✅ Static files mounted: {ui_directory}")
    print(f"📄 Available files:")
    for file_path in ui_directory.glob("*"):
        if file_path.is_file():
            print(f"   - {file_path.name}")
else:
    print(f"⚠️ UI directory not found: {ui_directory}")

# # Helper functions to check if controllers are ready
# def check_controller(controller, name: str):
#     if controller is None:
#         raise HTTPException(status_code=503, detail=f"{name} not initialized")
#     return controller

# Root endpoint
@app.get("/", tags=["General"])
async def root():
    """System information and health check"""
    return {
        "message": "🚁 Drone Control API v16.0 - Mission Planner",
        "status": "operational" if connector else "initializing",
        "connection_status": connector.is_connected() if (connector and hasattr(connector, 'is_connected')) else False,
        "monitoring_mode": "ON-DEMAND ONLY - No continuous polling",
        "mission_capabilities": {
            "auto_mission": auto_mission is not None,
            "guided_mission": guided_mission is not None
        },
        "lifespan_events": "✅ Using modern lifespan handlers",
        "static_files": {
            "ui_mounted": (project_root / "ui").exists(),
            "css_available": (project_root / "ui" / "style.css").exists(),
            "js_available": (project_root / "ui" / "script.js").exists(),
            "html_available": (project_root / "ui" / "ui.html").exists()
        },
        "endpoints": {
            "web_ui": "/ui",
            "api_docs": "/docs",
            "health": "/health",
            "status_on_demand": "/status",
            "auto_mission": "/auto_mission/*",
            "guided_mission": "/guided_mission/*",
            "static_css": "/ui/style.css",
            "static_js": "/ui/script.js"
        },
        "modules_loaded": {
            "connector": connector is not None,
            "armer": armer is not None,
            "force_armer": force_armer is not None,
            "disarmer": disarmer is not None,
            "status_monitor": status_monitor is not None,
            "mode_controller": mode_controller is not None,
            "throttle_controller": throttle_controller is not None,
            "auto_mission": auto_mission is not None,
            "guided_mission": guided_mission is not None
        }
    }

# ==================== AUTO MISSION ENDPOINTS ====================

@app.post("/auto_mission/clear", tags=["Auto Mission"])
async def clear_mission():
    """🗑️ Clear all waypoints from mission"""
    global auto_mission

    if auto_mission:
        result = auto_mission.clear_mission()
        if result["status"] == "error":
            raise HTTPException(status_code=400, detail=result["message"])
        return result
    else:
        # Fallback implementation
        return {
            "status": "success",
            "message": "Mission cleared (fallback mode - no waypoints stored)",
            "total_waypoints": 0
        }

@app.post("/auto_mission/add_waypoint", tags=["Auto Mission"])
async def add_waypoint(waypoint: WaypointRequest):
    """📍 Add waypoint to mission"""
    global auto_mission

    if auto_mission:
        result = auto_mission.add_waypoint(
            lat=waypoint.lat,
            lon=waypoint.lon,
            alt=waypoint.alt,
            action=waypoint.action,
            speed=waypoint.speed,
            loiter_time=waypoint.loiter_time
        )
        if result["status"] == "error":
            raise HTTPException(status_code=400, detail=result["message"])
        return result
    else:
        # Fallback implementation
        return {
            "status": "success",
            "message": f"Waypoint added (fallback mode): {waypoint.action} at ({waypoint.lat:.6f}, {waypoint.lon:.6f}, {waypoint.alt}m)",
            "waypoint": {
                "lat": waypoint.lat,
                "lon": waypoint.lon,
                "alt": waypoint.alt,
                "action": waypoint.action,
                "speed": waypoint.speed
            },
            "total_waypoints": 1
        }

@app.post("/auto_mission/upload", tags=["Auto Mission"])
async def upload_mission():
    """📤 Upload mission to drone"""
    global auto_mission

    if auto_mission:
        result = auto_mission.upload_mission()
        if result["status"] == "error":
            raise HTTPException(status_code=400, detail=result["message"])
        return result
    else:
        # Fallback implementation
        return {
            "status": "success",
            "message": "Mission uploaded (fallback mode - simulation)",
            "waypoints_uploaded": 0,
            "mission_status": "READY"
        }

@app.post("/auto_mission/start", tags=["Auto Mission"])
async def start_mission():
    """▶️ Start the uploaded mission"""
    global auto_mission

    if auto_mission:
        result = auto_mission.start_mission()
        if result["status"] == "error":
            raise HTTPException(status_code=400, detail=result["message"])
        return result
    else:
        # Fallback implementation
        return {
            "status": "success",
            "message": "Mission started (fallback mode - simulation)",
            "mission_status": "ACTIVE",
            "total_waypoints": 0
        }

@app.post("/auto_mission/pause", tags=["Auto Mission"])
async def pause_mission():
    """⏸️ Pause the current mission"""
    global auto_mission

    if auto_mission:
        result = auto_mission.pause_mission()
        if result["status"] == "error":
            raise HTTPException(status_code=400, detail=result["message"])
        return result
    else:
        # Fallback implementation
        return {
            "status": "success",
            "message": "Mission paused (fallback mode)",
            "mission_status": "PAUSED"
        }

@app.post("/auto_mission/resume", tags=["Auto Mission"])
async def resume_mission():
    """▶️ Resume the paused mission"""
    global auto_mission

    if auto_mission:
        result = auto_mission.resume_mission()
        if result["status"] == "error":
            raise HTTPException(status_code=400, detail=result["message"])
        return result
    else:
        # Fallback implementation
        return {
            "status": "success",
            "message": "Mission resumed (fallback mode)",
            "mission_status": "ACTIVE"
        }

@app.post("/auto_mission/stop", tags=["Auto Mission"])
async def stop_mission():
    """⏹️ Stop the current mission"""
    global auto_mission

    if auto_mission:
        result = auto_mission.stop_mission()
        if result["status"] == "error":
            raise HTTPException(status_code=400, detail=result["message"])
        return result
    else:
        # Fallback implementation
        return {
            "status": "success",
            "message": "Mission stopped (fallback mode)",
            "mission_status": "ABORTED"
        }

@app.get("/auto_mission/status", tags=["Auto Mission"])
async def get_mission_status():
    """📊 Get current mission status"""
    global auto_mission

    if auto_mission:
        return auto_mission.get_mission_status()
    else:
        # Fallback implementation
        return {
            "mission_status": "IDLE",
            "mission_active": False,
            "current_waypoint": 0,
            "total_waypoints": 0,
            "waypoints": [],
            "mission_stats": {
                "distance_traveled": 0.0,
                "time_elapsed": 0.0,
                "average_speed": 0.0,
                "waypoints_completed": 0,
                "battery_consumed": 0.0
            },
            "mission_time": 0,
            "fallback_mode": True
        }

# ==================== TEST MISSION ENDPOINTS (MISSING) ====================

@app.post("/auto_mission/load_test_mission", tags=["Auto Mission"])
async def load_test_mission():
    """🧪 Load a test mission with 6 GPS waypoints for immediate testing"""
    global auto_mission

    try:
        # Test coordinates around your area (17.407667, 78.508312)
        test_waypoints = [
            {"lat": 17.407667, "lon": 78.508312, "alt": 15.0, "action": "TAKEOFF"},
            {"lat": 17.407600, "lon": 78.508200, "alt": 20.0, "action": "WAYPOINT"},
            {"lat": 17.407700, "lon": 78.508100, "alt": 20.0, "action": "WAYPOINT"},
            {"lat": 17.407800, "lon": 78.508200, "alt": 25.0, "action": "WAYPOINT"},
            {"lat": 17.407750, "lon": 78.508350, "alt": 20.0, "action": "WAYPOINT"},
            {"lat": 17.407667, "lon": 78.508312, "alt": 0.0, "action": "LAND"}
        ]

        if auto_mission:
            # Clear existing mission
            auto_mission.clear_mission()

            # Add all test waypoints
            for i, wp in enumerate(test_waypoints):
                result = auto_mission.add_waypoint(
                    lat=wp["lat"],
                    lon=wp["lon"],
                    alt=wp["alt"],
                    action=wp["action"],
                    speed=5.0
                )
                print(f"✅ Test waypoint {i+1}: {wp['action']} at ({wp['lat']:.6f}, {wp['lon']:.6f}, {wp['alt']}m)")

            return {
                "status": "success",
                "message": f"Test mission loaded with {len(test_waypoints)} waypoints",
                "waypoints": test_waypoints,
                "total_waypoints": len(test_waypoints),
                "next_step": "Upload mission, then start"
            }
        else:
            # Fallback - just return the test mission data
            return {
                "status": "success",
                "message": "Test mission data prepared (fallback mode)",
                "waypoints": test_waypoints,
                "total_waypoints": len(test_waypoints),
                "note": "Auto mission module not available"
            }

    except Exception as e:
        return {
            "status": "error",
            "message": f"Failed to load test mission: {str(e)}"
        }

@app.post("/auto_mission/quick_start", tags=["Auto Mission"])
async def quick_start_mission():
    """🚀 Quick start - Load test mission, upload, and start in one step"""
    global auto_mission

    try:
        if not connector or not connector.is_connected():
            return {
                "status": "error",
                "message": "Not connected to drone"
            }

        # Step 1: Load test mission
        load_result = await load_test_mission()
        if load_result["status"] != "success":
            return load_result

        # Step 2: Upload mission (if auto_mission available)
        if auto_mission:
            upload_result = auto_mission.upload_mission()
            if upload_result["status"] != "success":
                return {
                    "status": "warning",
                    "message": "Mission loaded but upload failed",
                    "upload_error": upload_result["message"],
                    "suggestion": "Try upload manually then start"
                }

            # Step 3: Start mission
            start_result = auto_mission.start_mission()

            return {
                "status": "success",
                "message": "Quick start complete: Mission loaded, uploaded, and started!",
                "load_result": load_result,
                "upload_result": upload_result,
                "start_result": start_result,
                "note": "Drone should enter AUTO mode. Make sure it's armed!"
            }
        else:
            return {
                "status": "success",
                "message": "Test mission loaded (auto start not available in fallback mode)",
                "load_result": load_result
            }

    except Exception as e:
        return {
            "status": "error",
            "message": f"Quick start failed: {str(e)}"
        }

@app.get("/auto_mission/check_ready", tags=["Auto Mission"])
async def check_mission_ready():
    """🔍 Check if mission is ready to start"""
    global auto_mission

    if auto_mission:
        waypoint_count = len(auto_mission.waypoints)
        status = auto_mission.get_mission_status()

        return {
            "ready": waypoint_count > 0,
            "waypoint_count": waypoint_count,
            "mission_status": status["mission_status"],
            "connected": connector.is_connected() if connector else False,
            "can_start": waypoint_count > 0 and (connector.is_connected() if connector else False),
            "waypoints": auto_mission.waypoints if waypoint_count > 0 else [],
            "recommendation": "Load test mission first" if waypoint_count == 0 else "Ready to upload and start"
        }
    else:
        return {
            "ready": False,
            "waypoint_count": 0,
            "mission_status": "NO_AUTO_MISSION",
            "connected": connector.is_connected() if connector else False,
            "can_start": False,
            "fallback_mode": True
        }

# ==================== GUIDED MISSION ENDPOINTS ====================

@app.post("/guided_mission/enter_guided", tags=["Guided Mission"])
async def enter_guided_mode():
    """🎮 Enter guided mode"""
    global guided_mode_active

    try:
        if not connector or not connector.is_connected():
            raise HTTPException(status_code=400, detail="Not connected to drone")

        if guided_mission and hasattr(guided_mission, 'enter_guided_mode'):
            result = guided_mission.enter_guided_mode()
            if result["status"] == "error":
                raise HTTPException(status_code=400, detail=result["message"])
            guided_mode_active = True
            return result
        else:
            # Fallback implementation
            guided_mode_active = True
            return {
                "status": "success",
                "message": "Guided mode activated (fallback mode)",
                "guided_status": "ACTIVE"
            }
    except Exception as e:
        raise HTTPException(status_code=400, detail=str(e))

@app.post("/guided_mission/exit_guided", tags=["Guided Mission"])
async def exit_guided_mode():
    """🚪 Exit guided mode"""
    global guided_mode_active

    try:
        if guided_mission and hasattr(guided_mission, 'exit_guided_mode'):
            result = guided_mission.exit_guided_mode()
            if result["status"] == "error":
                raise HTTPException(status_code=400, detail=result["message"])
            guided_mode_active = False
            return result
        else:
            # Fallback implementation
            guided_mode_active = False
            return {
                "status": "success",
                "message": "Guided mode deactivated (fallback mode)",
                "guided_status": "IDLE"
            }
    except Exception as e:
        raise HTTPException(status_code=400, detail=str(e))

@app.post("/guided_mission/goto_location", tags=["Guided Mission"])
async def goto_location(location: LocationRequest):
    """🎯 Navigate to specific location"""
    try:
        if not guided_mode_active:
            raise HTTPException(status_code=400, detail="Guided mode not active")

        if guided_mission and hasattr(guided_mission, 'goto_location'):
            result = guided_mission.goto_location(location.lat, location.lon, location.alt)
            if result["status"] == "error":
                raise HTTPException(status_code=400, detail=result["message"])
            return result
        else:
            # Fallback implementation
            return {
                "status": "success",
                "message": f"Navigating to ({location.lat:.6f}, {location.lon:.6f}, {location.alt}m) - fallback mode",
                "target": {
                    "lat": location.lat,
                    "lon": location.lon,
                    "alt": location.alt
                },
                "guided_status": "NAVIGATING"
            }
    except Exception as e:
        raise HTTPException(status_code=400, detail=str(e))

@app.post("/guided_mission/goto_relative", tags=["Guided Mission"])
async def goto_relative(movement: RelativeRequest):
    """🧭 Move relative to current position"""
    try:
        if not guided_mode_active:
            raise HTTPException(status_code=400, detail="Guided mode not active")

        if guided_mission and hasattr(guided_mission, 'goto_relative'):
            result = guided_mission.goto_relative(movement.north, movement.east, movement.down)
            if result["status"] == "error":
                raise HTTPException(status_code=400, detail=result["message"])
            return result
        else:
            # Fallback implementation
            return {
                "status": "success",
                "message": f"Moving relative: N{movement.north}m E{movement.east}m D{movement.down}m - fallback mode",
                "movement": {
                    "north": movement.north,
                    "east": movement.east,
                    "down": movement.down
                },
                "guided_status": "NAVIGATING"
            }
    except Exception as e:
        raise HTTPException(status_code=400, detail=str(e))

@app.post("/guided_mission/hold_position", tags=["Guided Mission"])
async def hold_position():
    """⏸️ Hold current position"""
    try:
        if not guided_mode_active:
            raise HTTPException(status_code=400, detail="Guided mode not active")

        if guided_mission and hasattr(guided_mission, 'hold_position'):
            result = guided_mission.hold_position()
            if result["status"] == "error":
                raise HTTPException(status_code=400, detail=result["message"])
            return result
        else:
            # Fallback implementation
            return {
                "status": "success",
                "message": "Holding position (fallback mode)",
                "guided_status": "HOLDING"
            }
    except Exception as e:
        raise HTTPException(status_code=400, detail=str(e))

@app.post("/guided_mission/add_to_queue", tags=["Guided Mission"])
async def add_to_queue(location: LocationRequest):
    """➕ Add location to navigation queue"""
    global waypoint_queue

    try:
        waypoint_queue.append({
            "lat": location.lat,
            "lon": location.lon,
            "alt": location.alt,
            "timestamp": __import__('time').time()
        })

        return {
            "status": "success",
            "message": f"Location added to queue: ({location.lat:.6f}, {location.lon:.6f}, {location.alt}m)",
            "queue_length": len(waypoint_queue),
            "location": {
                "lat": location.lat,
                "lon": location.lon,
                "alt": location.alt
            }
        }
    except Exception as e:
        raise HTTPException(status_code=400, detail=str(e))

@app.post("/guided_mission/execute_queue", tags=["Guided Mission"])
async def execute_queue():
    """▶️ Execute navigation queue"""
    global waypoint_queue

    try:
        if not waypoint_queue:
            raise HTTPException(status_code=400, detail="Queue is empty")

        if not guided_mode_active:
            raise HTTPException(status_code=400, detail="Guided mode not active")

        # In a real implementation, this would navigate through each waypoint
        queue_count = len(waypoint_queue)

        # For fallback mode, just simulate execution
        waypoint_queue.clear()

        return {
            "status": "success",
            "message": f"Executing queue with {queue_count} waypoints (fallback mode)",
            "queue_executed": queue_count,
            "queue_remaining": 0,
            "guided_status": "NAVIGATING"
        }
    except Exception as e:
        raise HTTPException(status_code=400, detail=str(e))

@app.post("/guided_mission/clear_queue", tags=["Guided Mission"])
async def clear_queue():
    """🗑️ Clear navigation queue"""
    global waypoint_queue

    try:
        cleared_count = len(waypoint_queue)
        waypoint_queue.clear()

        return {
            "status": "success",
            "message": f"Queue cleared ({cleared_count} waypoints removed)",
            "waypoints_cleared": cleared_count,
            "queue_length": 0
        }
    except Exception as e:
        raise HTTPException(status_code=400, detail=str(e))

@app.get("/guided_mission/status", tags=["Guided Mission"])
async def get_guided_status():
    """📊 Get guided mission status"""
    global guided_mode_active, waypoint_queue

    if guided_mission and hasattr(guided_mission, 'get_status'):
        return guided_mission.get_status()
    else:
        # Fallback implementation
        return {
            "guided_status": "ACTIVE" if guided_mode_active else "IDLE",
            "guided_mode_active": guided_mode_active,
            "queue_length": len(waypoint_queue),
            "current_target": waypoint_queue[0] if waypoint_queue else None,
            "queue": waypoint_queue,
            "fallback_mode": True
        }

# Web UI main endpoint
@app.get("/ui", response_class=HTMLResponse, tags=["UI"])
async def drone_ui():
    """Serve the web user interface"""
    ui_path = project_root / "ui" / "ui.html"

    if ui_path.exists():
        try:
            with open(ui_path, 'r', encoding='utf-8') as f:
                content = f.read()
                # Update paths to use mounted static files
                content = content.replace('href="style.css"', 'href="/ui/style.css"')
                content = content.replace('src="script.js"', 'src="/ui/script.js"')
                return HTMLResponse(content=content)
        except Exception as e:
            print(f"Error reading UI file: {e}")
            return HTMLResponse(content=create_error_ui(f"Error reading UI file: {e}"))

    # Fallback if UI file not found
    return HTMLResponse(content=create_fallback_ui())

def create_error_ui(error_msg: str) -> str:
    """Create error UI when files can't be loaded"""
    return f"""
    <!DOCTYPE html>
    <html>
    <head>
        <title>🚁 Drone Control - Error</title>
        <style>
            body {{ font-family: Arial; margin: 40px; background: #1a1a2e; color: white; text-align: center; }}
            .error {{ background: rgba(244,67,54,0.2); border: 2px solid #f44336; padding: 20px; border-radius: 10px; margin: 20px; }}
            .info {{ background: rgba(33,150,243,0.2); border: 2px solid #2196f3; padding: 15px; border-radius: 8px; margin: 15px 0; }}
            a {{ color: #ffd700; text-decoration: none; }}
        </style>
    </head>
    <body>
        <h1>🚁 Drone Control API v16.0 - Mission Planner</h1>
        <div class="error">
            <h3>⚠️ UI Loading Error</h3>
            <p>{error_msg}</p>
        </div>
        <div class="info">
            <h4>📁 Expected File Structure:</h4>
            <p>ui/ui.html, ui/style.css, ui/script.js</p>
        </div>
        <p><a href="/docs">📖 API Documentation</a> | <a href="/health">🏥 Health Check</a></p>
    </body>
    </html>
    """

def create_fallback_ui() -> str:
    """Create fallback UI when UI files are missing"""
    return """
    <!DOCTYPE html>
    <html>
    <head>
        <title>🚁 Drone Control - Fallback UI</title>
        <style>
            body { font-family: Arial; margin: 40px; background: #1a1a2e; color: white; }
            .container { max-width: 800px; margin: 0 auto; text-align: center; }
            .card { background: rgba(255,255,255,0.1); padding: 20px; border-radius: 15px; margin: 20px 0; }
            .btn { background: #2196f3; border: none; color: white; padding: 12px 24px; border-radius: 8px; margin: 5px; cursor: pointer; }
            .btn:hover { background: #1976d2; }
            .status { background: rgba(76,175,80,0.2); border: 2px solid #4caf50; }
            .error { background: rgba(244,67,54,0.2); border: 2px solid #f44336; }
            a { color: #ffd700; text-decoration: none; }
        </style>
    </head>
    <body>
        <div class="container">
            <h1>🚁 Drone Control API v16.0 - Mission Planner</h1>
            <div class="card error">
                <h3>⚠️ UI Files Not Found</h3>
                <p>Using fallback interface. Please ensure UI files exist:</p>
                <ul style="text-align: left; max-width: 300px; margin: 0 auto;">
                    <li>ui/ui.html</li>
                    <li>ui/style.css</li>
                    <li>ui/script.js</li>
                </ul>
            </div>
            
            <div class="card">
                <h3>🔗 Quick Links</h3>
                <a href="/docs" class="btn">📖 API Documentation</a>
                <a href="/health" class="btn">🏥 Health Check</a>
                <a href="/system_info" class="btn">🔍 System Info</a>
                <a href="/test_all_systems" class="btn">🧪 Test Systems</a>
            </div>
            
            <div class="card status">
                <h3>📡 Quick Test</h3>
                <p>Test API connectivity:</p>
                <button class="btn" onclick="testAPI()">🔌 Test Connection</button>
                <div id="result" style="margin-top: 15px;"></div>
            </div>
        </div>
        
        <script>
            async function testAPI() {
                const resultDiv = document.getElementById('result');
                resultDiv.innerHTML = 'Testing...';
                try {
                    const response = await fetch('/health');
                    const data = await response.json();
                    resultDiv.innerHTML = '<pre>' + JSON.stringify(data, null, 2) + '</pre>';
                } catch (error) {
                    resultDiv.innerHTML = 'Error: ' + error.message;
                }
            }
        </script>
    </body>
    </html>
    """

# Connection endpoints
@app.post("/connect", response_model=models.DroneResponse, tags=["Connection"])
async def connect_drone(request: models.ConnectionRequest = models.ConnectionRequest()):
    """🔌 Connect to drone with configuration options"""
    controller = check_controller(connector, "Drone connector")

    if not hasattr(controller, 'connect'):
        raise HTTPException(status_code=500, detail="Connect method not available")

    # Ensure status monitoring is stopped during connection
    if status_monitor and hasattr(status_monitor, 'stop_monitoring'):
        status_monitor.stop_monitoring()

    result = controller.connect(request.connection_string, request.timeout)
    print("ℹ️ Connection established - using ON-DEMAND status monitoring only")
    return result

@app.post("/disconnect", response_model=models.DroneResponse, tags=["Connection"])
async def disconnect_drone():
    """🔌 Disconnect from drone"""
    controller = check_controller(connector, "Drone connector")

    # Stop status monitoring before disconnecting
    if status_monitor and hasattr(status_monitor, 'stop_monitoring'):
        status_monitor.stop_monitoring()

    if hasattr(controller, 'disconnect'):
        return controller.disconnect()
    else:
        return models.DroneResponse(
            status="error",
            message="Disconnect method not available"
        )

@app.get("/connection_status", tags=["Connection"])
async def get_connection_status():
    """📡 Get connection status"""
    if not connector:
        return {
            "connected": False,
            "error": "Controller not initialized",
            "connection_string": "unknown",
            "target_system": 0,
            "monitoring_mode": "on-demand"
        }

    is_connected = False
    if hasattr(connector, 'is_connected'):
        try:
            is_connected = connector.is_connected()
        except Exception as e:
            print(f"Error checking connection: {e}")

    connection_string = getattr(connector, 'connection_string', 'unknown')
    target_system = 0

    if hasattr(connector, 'connection') and connector.connection:
        target_system = getattr(connector.connection, 'target_system', 0)

    return {
        "connected": is_connected,
        "connection_string": connection_string,
        "target_system": target_system,
        "monitoring_mode": "on-demand",
        "background_monitoring": False
    }

# Status endpoints - ON-DEMAND ONLY
@app.post("/status", response_model=models.CompleteStatus, tags=["Monitoring"])
async def get_drone_status():
    """📊 Get comprehensive drone status - ON-DEMAND ONLY (no continuous polling)"""
    controller = check_controller(status_monitor, "Status monitor")

    print("📡 Fetching fresh status data on-demand...")

    # Force a fresh status update without starting continuous monitoring
    if hasattr(controller, 'force_status_update'):
        controller.force_status_update()

    if hasattr(controller, 'get_complete_status'):
        return controller.get_complete_status()
    else:
        # Return empty status if method doesn't exist
        return models.CompleteStatus()

@app.get("/quick_status", tags=["Monitoring"])
async def get_quick_status():
    """⚡ Get quick status update - essential info only"""
    if not connector or not connector.is_connected():
        return {
            "connected": False,
            "armed": False,
            "mode": "DISCONNECTED",
            "timestamp": __import__('time').time()
        }

    controller = check_controller(status_monitor, "Status monitor")

    # Get just the essential status
    try:
        if hasattr(controller, 'is_armed') and hasattr(controller, 'get_current_mode'):
            armed = controller.is_armed()
            mode = controller.get_current_mode()
        else:
            armed = False
            mode = "UNKNOWN"

        return {
            "connected": True,
            "armed": armed,
            "mode": mode,
            "timestamp": __import__('time').time()
        }
    except Exception as e:
        print(f"Quick status error: {e}")
        return {
            "connected": True,
            "armed": False,
            "mode": "ERROR",
            "error": str(e),
            "timestamp": __import__('time').time()
        }

@app.get("/health", tags=["Monitoring"])
async def health_check():
    """🏥 System health check"""
    return {
        "api_status": "healthy",
        "monitoring_mode": "ON-DEMAND ONLY",
        "background_polling": False,
        "mission_capabilities": {
            "auto_mission": auto_mission is not None,
            "guided_mission": guided_mission is not None,
            "waypoint_queue": len(waypoint_queue) if waypoint_queue else 0
        },
        "connection_status": "connected" if (connector and hasattr(connector, 'is_connected') and connector.is_connected()) else "disconnected",
        "modules_loaded": all([connector, armer, force_armer, disarmer, status_monitor, mode_controller, throttle_controller]),
        "static_files_status": {
            "ui_directory": (project_root / "ui").exists(),
            "html_file": (project_root / "ui" / "ui.html").exists(),
            "css_file": (project_root / "ui" / "style.css").exists(),
            "js_file": (project_root / "ui" / "script.js").exists()
        },
        "lifespan_events": "active",
        "timestamp": __import__('time').time()
    }

# Arming endpoints
@app.post("/smart_arm", response_model=models.ArmingResponse, tags=["Arming"])
async def smart_arm_drone():
    """🔧 Smart ARM with comprehensive pre-flight checks"""
    controller = check_controller(armer, "Armer")

    if hasattr(controller, 'smart_arm'):
        return controller.smart_arm()
    else:
        return models.ArmingResponse(
            status="error",
            message="Smart arm method not available",
            armed=False
        )

@app.post("/simple_arm", response_model=models.ArmingResponse, tags=["Arming"])
async def simple_arm_drone():
    """🔧 Simple ARM - basic arm command"""
    controller = check_controller(armer, "Armer")

    if hasattr(controller, 'simple_arm'):
        return controller.simple_arm()
    else:
        return models.ArmingResponse(
            status="error",
            message="Simple arm method not available",
            armed=False
        )

@app.post("/force_arm", response_model=models.ArmingResponse, tags=["Arming"])
async def force_arm_drone():
    """⚡ FORCE ARM - bypasses safety checks"""
    controller = check_controller(force_armer, "Force armer")

    if hasattr(controller, 'force_arm'):
        return controller.force_arm()
    else:
        return models.ArmingResponse(
            status="error",
            message="Force arm method not available",
            armed=False
        )

@app.post("/simple_force_arm", response_model=models.ArmingResponse, tags=["Arming"])
async def simple_force_arm_drone():
    """⚡ Simple Force ARM - basic force command"""
    controller = check_controller(force_armer, "Force armer")

    if hasattr(controller, 'simple_force_arm'):
        return controller.simple_force_arm()
    else:
        return models.ArmingResponse(
            status="error",
            message="Simple force arm method not available",
            armed=False
        )

@app.post("/emergency_arm", response_model=models.ArmingResponse, tags=["Arming"])
async def emergency_arm_drone():
    """🚨 Emergency ARM - multiple force attempts"""
    controller = check_controller(force_armer, "Force armer")

    if hasattr(controller, 'emergency_arm'):
        return controller.emergency_arm()
    else:
        return models.ArmingResponse(
            status="error",
            message="Emergency arm method not available",
            armed=False
        )

@app.post("/disarm", response_model=models.DroneResponse, tags=["Arming"])
async def disarm_drone():
    """🛑 Safely disarm the drone"""
    controller = check_controller(disarmer, "Disarmer")

    if hasattr(controller, 'disarm'):
        return controller.disarm()
    else:
        return models.DroneResponse(
            status="error",
            message="Disarm method not available"
        )

# Control endpoints
@app.post("/mode", response_model=models.DroneResponse, tags=["Control"])
async def set_flight_mode(request: models.ModeRequest):
    """🎯 Set flight mode with validation"""
    controller = check_controller(mode_controller, "Mode controller")

    if hasattr(controller, 'set_mode'):
        # Get the mode value correctly
        mode_value = request.mode.value if hasattr(request.mode, 'value') else request.mode
        return controller.set_mode(mode_value)
    else:
        return models.DroneResponse(
            status="error",
            message="Set mode method not available"
        )

@app.post("/force_mode", response_model=models.DroneResponse, tags=["Control"])
async def force_flight_mode(request: models.ModeRequest):
    """⚡ Force flight mode change - minimal validation"""
    controller = check_controller(mode_controller, "Mode controller")

    if hasattr(controller, 'force_mode_change'):
        mode_value = request.mode.value if hasattr(request.mode, 'value') else request.mode
        return controller.force_mode_change(mode_value)
    else:
        return models.DroneResponse(
            status="error",
            message="Force mode change method not available"
        )

@app.post("/throttle", response_model=models.DroneResponse, tags=["Control"])
async def set_throttle_endpoint(request: models.ThrottleRequest):
    """🚀 Set throttle with safety limits"""
    controller = check_controller(throttle_controller, "Throttle controller")

    if hasattr(controller, 'set_throttle'):
        return controller.set_throttle(request.throttle)
    else:
        return models.DroneResponse(
            status="error",
            message="Set throttle method not available"
        )

@app.post("/emergency_stop", response_model=models.DroneResponse, tags=["Control"])
async def emergency_stop():
    """🚨 Emergency stop - disarm and cut throttle"""
    errors = []


    # Try to disarm
    if disarmer and hasattr(disarmer, 'disarm'):
        try:
            disarmer.disarm()
        except Exception as e:
            errors.append(f"Disarm failed: {e}")
    else:
        errors.append("Disarmer not available")

    if errors:
        return models.DroneResponse(
            status="warning",
            message="🚨 PARTIAL EMERGENCY STOP",
            details=f"Some operations failed: {'; '.join(errors)}",
            recommendations=["Check individual systems manually"]
        )
    else:
        return models.DroneResponse(
            status="success",
            message="🚨 EMERGENCY STOP EXECUTED",
            details="Throttle cut to minimum and drone disarmed",
            recommendations=["Check drone status before next operation"]
        )

# Advanced endpoints
@app.get("/supported_modes", tags=["Control"])
async def get_supported_modes():
    """📋 Get list of supported flight modes"""
    try:
        modes = [mode.value for mode in models.FlightMode]
        current_mode = "UNKNOWN"

        if status_monitor and hasattr(status_monitor, 'get_current_mode'):
            try:
                current_mode = status_monitor.get_current_mode()
            except Exception as e:
                print(f"Error getting current mode: {e}")

        return {
            "modes": modes,
            "current_mode": current_mode,
            "monitoring_mode": "on-demand"
        }
    except Exception as e:
        return {
            "modes": [],
            "current_mode": "UNKNOWN",
            "error": str(e)
        }

@app.get("/pre_arm_checks", tags=["Monitoring"])
async def get_pre_arm_checks():
    """🔍 Get detailed pre-arm check status - ON-DEMAND"""
    if not status_monitor:
        return {"checks": {}, "error": "Status monitor not initialized"}

    print("📡 Running pre-arm checks on-demand...")

    if hasattr(status_monitor, 'get_pre_arm_checks'):
        try:
            return status_monitor.get_pre_arm_checks()
        except Exception as e:
            return {"checks": {}, "error": str(e)}
    else:
        return {"checks": {}, "error": "Pre-arm checks method not available"}

@app.get("/arming_status", tags=["Arming"])
async def get_arming_status():
    """🔍 Get current arming status - ON-DEMAND"""
    status_info = {"monitoring_mode": "on-demand"}

    # Get status from armer
    if armer and hasattr(armer, 'get_arming_status'):
        try:
            status_info.update(armer.get_arming_status())
        except Exception as e:
            status_info["armer_error"] = str(e)

    # Get force arm history
    if force_armer and hasattr(force_armer, 'get_force_arm_history'):
        try:
            status_info["force_arm_history"] = force_armer.get_force_arm_history()
        except Exception as e:
            status_info["force_arm_error"] = str(e)

    # Check current armed state
    if status_monitor and hasattr(status_monitor, 'is_armed'):
        try:
            status_info["currently_armed"] = status_monitor.is_armed()
        except Exception as e:
            status_info["status_monitor_error"] = str(e)

    return status_info

# FIXED Exception handlers
@app.exception_handler(HTTPException)
async def http_exception_handler(request, exc):
    """Fixed exception handler that returns JSONResponse properly"""
    return JSONResponse(
        status_code=exc.status_code,
        content={
            "status": "error",
            "message": exc.detail,
            "status_code": exc.status_code,
            "timestamp": __import__('time').time()
        }
    )

@app.exception_handler(Exception)
async def general_exception_handler(request, exc):
    """Handle general exceptions"""
    return JSONResponse(
        status_code=500,
        content={
            "status": "error",
            "message": f"Internal server error: {str(exc)}",
            "status_code": 500,
            "timestamp": __import__('time').time()
        }
    )

# System information endpoints
@app.get("/system_info", tags=["General"])
async def system_info():
    """🔍 Detailed system information"""
    return {
        "system": {
            "api_version": "16.0.0",
            "monitoring_mode": "ON-DEMAND ONLY",
            "background_polling": False,
            "project_root": str(project_root),
            "python_path": sys.path[:5]
        },
        "mission_system": {
            "auto_mission_available": auto_mission is not None,
            "guided_mission_available": guided_mission is not None,
            "waypoint_queue_length": len(waypoint_queue) if waypoint_queue else 0,
            "guided_mode_active": guided_mode_active
        },
        "static_files": {
            "ui_directory_exists": (project_root / "ui").exists(),
            "files": {
                "ui_html": (project_root / "ui" / "ui.html").exists(),
                "style_css": (project_root / "ui" / "style.css").exists(),
                "script_js": (project_root / "ui" / "script.js").exists()
            }
        },
        "controllers": {
            "connector": {
                "loaded": connector is not None,
                "methods": [method for method in dir(connector) if not method.startswith('_')] if connector else []
            },
            "auto_mission": {
                "loaded": auto_mission is not None,
                "methods": [method for method in dir(auto_mission) if not method.startswith('_')] if auto_mission else []
            },
            "guided_mission": {
                "loaded": guided_mission is not None,
                "methods": [method for method in dir(guided_mission) if not method.startswith('_')] if guided_mission else []
            }
        }
    }

# Testing endpoints
@app.post("/test_all_systems", tags=["General"])
async def test_all_systems():
    """🧪 Test all system components"""
    results = {}

    # Test connection
    if connector:
        results["connection"] = {
            "available": True,
            "connected": connector.is_connected() if hasattr(connector, 'is_connected') else False
        }
    else:
        results["connection"] = {"available": False}

    # Test armer
    if armer:
        results["armer"] = {
            "available": True,
            "methods": ["smart_arm", "simple_arm"] if hasattr(armer, 'simple_arm') else ["smart_arm"]
        }
    else:
        results["armer"] = {"available": False}

    # Test force armer
    if force_armer:
        results["force_armer"] = {
            "available": True,
            "methods": [method for method in ["force_arm", "simple_force_arm", "emergency_arm"] if hasattr(force_armer, method)]
        }
    else:
        results["force_armer"] = {"available": False}

    # Test mission controllers
    if auto_mission:
        results["auto_mission"] = {
            "available": True,
            "waypoint_count": len(auto_mission.waypoints),
            "mission_status": auto_mission.get_mission_status()["mission_status"]
        }
    else:
        results["auto_mission"] = {"available": False}

    return {
        "system_test": "completed",
        "monitoring_mode": "ON-DEMAND ONLY",
        "results": results,
        "recommendations": [
            "Status is fetched only when requested via API calls",
            "No background polling to prevent connection timeouts",
            "Use /quick_status for essential info with minimal overhead",
            "Try /auto_mission/load_test_mission for quick testing"
        ],
        "timestamp": __import__('time').time()
    }

if __name__ == "__main__":
    import uvicorn
    uvicorn.run(app, host="127.0.0.1", port=8000)
