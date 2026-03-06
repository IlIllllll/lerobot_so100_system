"""
Configuration settings for robot_backend service
"""
from pydantic_settings import BaseSettings
from pathlib import Path


class Settings(BaseSettings):
    """Application settings"""
    
    # Server
    host: str = "0.0.0.0"
    port: int = 8000
    debug: bool = False
    
    # Robot
    robot_port: str = "/dev/ttyACM0"
    robot_urdf: str = str(Path.home() / "workspace/lerobot-so100/urdf/SO100/so100.urdf")
    safe_position_file: str = str(Path.home() / "workspace/lerobot-so100/safe_position.json")
    calibration_dir: str = str(Path.home() / ".cache/lerobot/calibration/robot_backend")
    robot_end_effector_frame: str = "jaw"
    ik_position_weight: float = 1.0
    ik_orientation_weight: float = 0.5
    ik_position_tolerance: float = 0.01
    ik_orientation_tolerance: float = 0.1
    
    # Camera
    usb_camera_id: int = 0
    camera_fps: int = 30
    stream_quality: int = 80  # JPEG quality (1-100)
    
    # Streaming
    state_update_hz: float = 10.0
    camera_stream_fps: int = 15
    
    # Safety
    max_velocity: float = 30.0  # deg/s
    workspace_limits: dict = {
        "x": [-0.3, 0.3],
        "y": [-0.3, 0.3],
        "z": [0.0, 0.4]
    }
    
    # CORS
    cors_origins: list = ["*"]  # Allow all origins (restrict in production)
    
    class Config:
        env_file = ".env"
        env_file_encoding = "utf-8"


# Global settings instance
settings = Settings()
