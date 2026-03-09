"""
Configuration settings for robot_backend service
"""
from pydantic_settings import BaseSettings
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]


class Settings(BaseSettings):
    """Application settings"""
    
    # Server
    host: str = "0.0.0.0"
    port: int = 8000
    debug: bool = False
    
    # Robot
    robot_port: str = "/dev/ttyACM0"
    lerobot_repo_path: str = str(PROJECT_ROOT / "third_party" / "lerobot")
    robot_urdf: str = str(
        PROJECT_ROOT / "third_party" / "SO-ARM100" / "Simulation" / "SO101" / "so101_new_calib.urdf"
    )
    safe_position_file: str = str(PROJECT_ROOT / "safe_position.json")
    calibration_dir: str = str(Path.home() / ".cache/lerobot/calibration/robot_backend")
    robot_end_effector_frame: str = "gripper_frame_link"
    ik_position_weight: float = 1.0
    ik_position_tolerance: float = 0.01
    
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
