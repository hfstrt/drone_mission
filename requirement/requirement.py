"""
Drone Control API - Package Requirements and Installation

This module handles all package dependencies and provides installation utilities.
"""

import subprocess
import sys
import os

# Required packages for the drone control system
REQUIRED_PACKAGES = [
    'fastapi==0.104.1',
    'uvicorn[standard]==0.24.0',
    'pymavlink==2.4.41',
    'pyserial==3.5',          # Added for serial communication
    'pyserial-asyncio==0.6',  # Added for async serial support
    'pydantic==2.5.0',
    'python-multipart==0.0.6',
    'jinja2==3.1.2',
    'python-jose[cryptography]==3.3.0'
]

# Rest of your requirement.py code...

SYSTEM_PACKAGES = [
    'python3-dev',
    'build-essential',
    'git'
]

def install_package(package):
    """Install a single Python package"""
    try:
        print(f"📦 Installing {package}...")
        subprocess.check_call([sys.executable, '-m', 'pip', 'install', package])
        print(f"✅ Successfully installed {package}")
        return True
    except subprocess.CalledProcessError as e:
        print(f"❌ Failed to install {package}: {e}")
        return False

def install_system_packages():
    """Install system packages (Linux/Ubuntu only)"""
    if os.name != 'posix':
        print("⚠️ System package installation only supported on Linux/Ubuntu")
        return

    try:
        print("🔧 Installing system dependencies...")
        subprocess.check_call(['sudo', 'apt', 'update'])
        subprocess.check_call(['sudo', 'apt', 'install', '-y'] + SYSTEM_PACKAGES)
        print("✅ System packages installed successfully")
    except subprocess.CalledProcessError as e:
        print(f"❌ Failed to install system packages: {e}")

def install_all_packages():
    """Install all required packages for the drone control system"""
    print("🚁 Installing Drone Control API Dependencies...")
    print("=" * 50)

    # Install system packages first (Linux only)
    install_system_packages()

    # Install Python packages
    success_count = 0
    total_packages = len(REQUIRED_PACKAGES)

    for package in REQUIRED_PACKAGES:
        if install_package(package):
            success_count += 1

    print("=" * 50)
    print(f"📊 Installation Summary: {success_count}/{total_packages} packages installed")

    if success_count == total_packages:
        print("🎉 All packages installed successfully!")
        print("🚀 Ready to run the drone control system!")
    else:
        print("⚠️ Some packages failed to install. Please check the errors above.")

    return success_count == total_packages

def verify_installation():
    """Verify that all required packages are installed and working"""
    print("🔍 Verifying package installation...")

    try:
        import fastapi
        import pydantic
        print("✅ Core packages verified successfully")

        print(f"FastAPI version: {fastapi.__version__}")
        print(f"Pydantic version: {pydantic.__version__}")
        return True

    except ImportError as e:
        print(f"❌ Package verification failed: {e}")
        return False

def create_requirements_txt():
    """Create a requirements.txt file for easy installation"""
    requirements_content = '\n'.join(REQUIRED_PACKAGES)

    try:
        with open('requirements.txt', 'w') as f:
            f.write(requirements_content)
        print("📄 Created requirements.txt file")
        print("💡 You can now install with: pip install -r requirements.txt")
    except Exception as e:
        print(f"❌ Failed to create requirements.txt: {e}")

if __name__ == "__main__":
    print("🚁 Drone Control API - Package Manager")
    print("Choose an option:")
    print("1. Install all packages")
    print("2. Verify installation")
    print("3. Create requirements.txt")
    print("4. Quick install command")

    choice = input("Enter choice (1-4): ").strip()

    if choice == "1":
        install_all_packages()
    elif choice == "2":
        verify_installation()
    elif choice == "3":
        create_requirements_txt()
    elif choice == "4":
        print("📋 Quick install commands:")
        print("\n# For Windows:")
        print("pip install fastapi uvicorn pymavlink pydantic python-multipart")
        print("\n# For Linux/Ubuntu:")
        print("sudo apt update && sudo apt install -y python3-dev build-essential")
        print("pip install fastapi uvicorn pymavlink pydantic python-multipart")
        print("\n# With virtual environment:")
        print("python -m venv drone_env")
        print("# Windows: drone_env\\Scripts\\activate")
        print("# Linux: source drone_env/bin/activate")
        print("pip install fastapi uvicorn pymavlink pydantic python-multipart")
    else:
        print("❌ Invalid choice")
