"""
Drone Control API - Main Entry Point

This is the main entry point for the drone control system.
It initializes all components and starts the FastAPI server.
"""

import uvicorn
import sys
from pathlib import Path

# Add project directories to Python path
project_root = Path(__file__).parent
sys.path.append(str(project_root))
sys.path.append(str(project_root / "Intro"))
sys.path.append(str(project_root / "features"))
sys.path.append(str(project_root / "model"))

def main():
    """Main function to start the drone control API"""
    try:
        # Import the FastAPI app
        from fast_api_app import app

        print("🚁" + "="*60)
        print("🚁 DRONE CONTROL API v14.0 - MODULAR ARCHITECTURE")
        print("🚁" + "="*60)
        print("📁 Project Structure:")
        print("   ├── features/     - Drone control modules")
        print("   ├── model/        - Data models & validation")
        print("   ├── Intro/        - FastAPI application")
        print("   ├── ui/           - Web interface")
        print("   ├── requirement/  - Dependencies manager")
        print("   └── main.py       - Entry point")
        print("🚁" + "="*60)
        print("🌐 Access Points:")
        print("   📖 API Documentation:  http://127.0.0.1:8000/docs")
        print("   🎨 Web Interface:       http://127.0.0.1:8000/ui")
        print("   📱 Status Dashboard:    http://127.0.0.1:8000/status")
        print("   🔧 Health Check:        http://127.0.0.1:8000/")
        print("🚁" + "="*60)
        print("🔧 Features Available:")
        print("   ✅ Smart Arming System with Pre-flight Checks")
        print("   ⚠️ Force Arm Option (Emergency Use)")
        print("   🔌 Enhanced Connection Management")
        print("   📊 Real-time Status Monitoring")
        print("   🎯 Flight Mode Control")
        print("   🚀 Throttle Management")
        print("   🛑 Safe Disarming")
        print("🚁" + "="*60)
        print("🚀 Starting server...")

        # Start the FastAPI server
        uvicorn.run(
            app,
            host="127.0.0.1",
            port=8000,
            reload=False,
            log_level="info"
        )

    except ImportError as e:
        print(f"❌ Import Error: {e}")
        print("💡 Make sure all dependencies are installed:")
        print("   python requirement/requirement.py")
        sys.exit(1)

    except Exception as e:
        print(f"❌ Startup Error: {e}")
        sys.exit(1)

if __name__ == "__main__":
    main()
