"""
Drone Control API - Main Entry (routers + Swagger UI)
"""

import sys
from pathlib import Path
import uvicorn
import time
from contextlib import asynccontextmanager
from fastapi import FastAPI, HTTPException
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import HTMLResponse, JSONResponse
from fastapi.staticfiles import StaticFiles

project_root = Path(__file__).parent.resolve()
sys.path.insert(0, str(project_root))
sys.path.insert(0, str(project_root / "features"))
sys.path.insert(0, str(project_root / "model"))
sys.path.insert(0, str(project_root / "Intro"))

# Controllers (each provides build_router())
from features.connect import DroneConnector
from features.arm import DroneArmer
from features.disarm import DroneDisarmer
from features.force_arm import ForceArmer
from features.mod import ModeController
from features.status import StatusMonitor
from features.throttle import ThrottleController
from features.auto_mission import AutoMission
from features.guided_mission import GuidedMission
from features.rc_controll import RCController
from features.multi_mode_profile import MultiMode

connector = None
armer = None
disarmer = None
forcearmer = None
modecontroller = None
statusmonitor = None
throttlecontroller = None
automission = None
guidedmission = None
rccontoll = None
multimode = None


def mount_static_ui(app: FastAPI):
    ui_dir = project_root / "ui"
    if ui_dir.exists():
        app.mount("/ui", StaticFiles(directory=str(ui_dir), html=True), name="ui")
        print(f"✅ UI mounted: {ui_dir}")
    else:
        print(f"⚠️ UI directory not found: {ui_dir}")


def add_basic_routes(app: FastAPI):
    @app.get("/", tags=["General"])
    async def root():
        return {
            "message": "Drone Control API - Mission Planner",
            "connection": (connector.is_connected() if connector else False),
            "monitoring_mode": "ON-DEMAND ONLY",
            "modules": {
                "connector": connector is not None,
                "armer": armer is not None,
                "disarmer": disarmer is not None,
                "forcearmer": forcearmer is not None,
                "mode": modecontroller is not None,
                "status": statusmonitor is not None,
                "throttle": throttlecontroller is not None,
                "automission": automission is not None,
                "guided": guidedmission is not None,
                "RCController":RCController is not None,
                "MultiMode":MultiMode is not None
            },
        }

    @app.get("/health", tags=["General"])
    async def health():
        return {
            "api_status": "healthy",
            "monitoring_mode": "ON-DEMAND ONLY",
            "connected": (connector.is_connected() if connector else False),
        }

    @app.get("/ui", response_class=HTMLResponse, tags=["UI"])
    async def ui():
        html = project_root / "ui" / "ui.html"
        if html.exists():
            return HTMLResponse(content=html.read_text(encoding="utf-8"))
        return HTMLResponse("<h1>UI not found</h1>", status_code=200)


@asynccontextmanager
async def lifespan(app: FastAPI):
    global connector, armer, disarmer, forcearmer, modecontroller
    global statusmonitor, throttlecontroller, automission, guidedmission

    print("🚁 Initializing controllers...")
    try:
        connector = DroneConnector()
        armer = DroneArmer(connector)
        disarmer = DroneDisarmer(connector)
        forcearmer = ForceArmer(connector)
        modecontroller = ModeController(connector)
        statusmonitor = StatusMonitor(connector)
        throttlecontroller = ThrottleController(connector)
        rccontoll = RCController(connector)
        multimode = MultiMode(connector)
        automission = AutoMission(connector, armer=armer, mode_controller=modecontroller, throttle_controller=throttlecontroller)
        try:
            guidedmission = GuidedMission(connector)
        except Exception:
            guidedmission = None
        print("✅ Controllers ready (on-demand telemetry only)")

        # Mount all routers AFTER controllers are ready
        app.include_router(connector.build_router())
        app.include_router(armer.build_router())
        app.include_router(disarmer.build_router())
        app.include_router(forcearmer.build_router())
        app.include_router(modecontroller.build_router())
        app.include_router(throttlecontroller.build_router())
        app.include_router(statusmonitor.build_router())
        app.include_router(automission.build_router())
        app.include_router(rccontoll.build_router())
        app.include_router(multimode.build_router())
        if guidedmission:
            app.include_router(guidedmission.build_router())
        print("✅ All routers mounted successfully")

    except Exception as e:
        print(f"❌ Startup warning: {e}")

    yield

    print("🛑 Shutting down...")
    try:
        if throttlecontroller:
            throttlecontroller.stop_throttle_override()
        if statusmonitor:
            statusmonitor.stop_monitoring()
        if automission and hasattr(automission, "stop_mission_monitoring"):
            automission.stop_mission_monitoring()
        if connector and connector.is_connected():
            connector.disconnect()
        print("✅ Shutdown complete")
    except Exception as e:
        print(f"⚠️ Shutdown warning: {e}")


def build_app() -> FastAPI:
    app = FastAPI(
        lifespan=lifespan,
        title="Drone Control API - Mission Planner",
        version="16.x",
        docs_url="/docs",
        redoc_url="/redoc",
        swagger_ui_parameters={
            "persistAuthorization": True,
            "displayRequestDuration": True,
            "docExpansion": "list",
            "tryItOutEnabled": True
        },
        openapi_tags=[
            {"name": "General", "description": "System info and health"},
            {"name": "Connection", "description": "Drone connection management"},
            {"name": "Arming", "description": "Arm/disarm operations"},
            {"name": "Control", "description": "Modes and throttle"},
            {"name": "Monitoring", "description": "On-demand telemetry"},
            {"name": "Auto Mission", "description": "AUTO waypoint missions"},
            {"name": "Guided Mission", "description": "Real-time guided navigation"},
            {"name": "UI", "description": "Static web UI"},
        ],
    )

    app.add_middleware(
        CORSMiddleware,
        allow_origins=["*"],
        allow_credentials=True,
        allow_methods=["*"],
        allow_headers=["*"],
    )

    mount_static_ui(app)
    add_basic_routes(app)

    @app.exception_handler(HTTPException)
    async def http_ex_handler(_, exc: HTTPException):
        return JSONResponse(
            status_code=exc.status_code,
            content={"status": "error", "message": exc.detail, "ts": time.time()},
        )

    @app.exception_handler(Exception)
    async def general_ex_handler(_, exc: Exception):
        return JSONResponse(
            status_code=500,
            content={"status": "error", "message": f"Internal error: {exc}", "ts": time.time()},
        )

    return app


if __name__ == "__main__":
    app = build_app()
    print("🚀 http://127.0.0.1:8000/docs (Swagger at /docs, ReDoc at /redoc)")
    print(" http://127.0.0.1:8000/ui ")
    uvicorn.run(app, host="127.0.0.1", port=8000, reload=False, log_level="info")
