#!/usr/bin/env python3
"""
Calibrate SO100 robot for robot_backend service
Run this once before starting the service
"""
from pathlib import Path

from src.utils.lerobot_paths import ensure_lerobot_on_path

def main():
    ensure_lerobot_on_path()
    from lerobot.robots.so_follower import SO100Follower, SO100FollowerConfig

    print("=" * 60)
    print("SO100 Robot Calibration for robot_backend")
    print("=" * 60)
    print()
    
    # Create config
    calib_dir = Path.home() / ".cache/lerobot/calibration/robot_backend"
    config = SO100FollowerConfig(
        port="/dev/ttyACM0",
        id="robot_backend",
        calibration_dir=calib_dir
    )
    
    print(f"Calibration will be saved to: {calib_dir}")
    print()
    
    # Create robot
    robot = SO100Follower(config)
    
    # Connect and calibrate
    print("Connecting to robot...")
    robot.connect(calibrate=True)  # This will prompt for calibration
    
    print()
    print("✅ Calibration complete!")
    print(f"Calibration saved to: {robot.calibration_fpath}")
    print()
    print("You can now start the robot_backend service.")
    
    # Disconnect
    robot.disconnect()

if __name__ == "__main__":
    main()
