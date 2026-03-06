"""
Robot controller module - wraps SO100 IK control
Thread-safe access to SO100 arm
"""
import sys
import threading
import json
from pathlib import Path
from typing import Dict, Optional, Tuple

# Add lerobot-so100 to path
sys.path.insert(0, str(Path.home() / "workspace/lerobot-so100/src"))

from lerobot.robots.so_follower import SO100Follower, SO100FollowerConfig

from ..utils.logger import setup_logger
from .robot_kinematics import RobotKinematics

logger = setup_logger("robot_controller")


class RobotController:
    """Thread-safe SO100 robot controller with IK support"""
    
    def __init__(
        self,
        port: str = "/dev/ttyACM0",
        urdf_path: Optional[str] = None,
        calibration_dir: Optional[str] = None,
        safe_position_file: Optional[str] = None,
        end_effector_frame: str = "gripper",
        ik_position_weight: float = 1.0,
        ik_orientation_weight: float = 0.5,
        ik_position_tolerance: float = 0.01,
        ik_orientation_tolerance: float = 0.1,
    ):
        """
        Initialize robot controller
        
        Args:
            port: Serial port for SO100
            urdf_path: Path to URDF file
            calibration_dir: Calibration directory
            safe_position_file: Path to safe position JSON
        """
        self.port = port
        self.urdf_path = urdf_path
        self.calibration_dir = calibration_dir
        self.safe_position_file = safe_position_file
        self.end_effector_frame = end_effector_frame
        self.ik_position_weight = ik_position_weight
        self.ik_orientation_weight = ik_orientation_weight
        self.ik_position_tolerance = ik_position_tolerance
        self.ik_orientation_tolerance = ik_orientation_tolerance
        
        self._lock = threading.Lock()
        self._robot: Optional[SO100Follower] = None
        self._kinematics: Optional[RobotKinematics] = None
        self._connected = False
        self._last_position = None
        self._safe_position = None
        
        # Load safe position if available
        if safe_position_file and Path(safe_position_file).exists():
            self._load_safe_position()
        
        logger.info(f"RobotController initialized (port={port})")
    
    def connect(self) -> bool:
        """Connect to robot"""
        with self._lock:
            if self._connected:
                logger.warning("Already connected")
                return True
            
            try:
                # Setup calibration directory
                calib_dir = self.calibration_dir
                if calib_dir:
                    logger.debug(f"Creating calibration dir: {calib_dir} (type: {type(calib_dir)})")
                    calib_path = Path(calib_dir)
                    logger.debug(f"Path object created: {calib_path} (type: {type(calib_path)})")
                    calib_path.mkdir(parents=True, exist_ok=True)
                    logger.debug(f"Directory created successfully")
                else:
                    calib_dir = None
                    logger.debug("No calibration directory specified")
                
                # Connect to robot
                config = SO100FollowerConfig(
                    port=self.port,
                    id="robot_backend",
                    calibration_dir=Path(calib_dir) if calib_dir else None
                )
                self._robot = SO100Follower(config)
                self._robot.connect(calibrate=False)  # Skip calibration (use existing)
                
                # Setup kinematics helper
                if self.urdf_path:
                    try:
                        self._kinematics = RobotKinematics(
                            urdf_path=self.urdf_path,
                            end_effector_frame=self.end_effector_frame,
                            position_weight=self.ik_position_weight,
                            orientation_weight=self.ik_orientation_weight,
                        )
                        logger.info(f"Kinematics initialized with URDF: {self.urdf_path}")
                    except Exception as exc:
                        self._kinematics = None
                        logger.warning(f"Kinematics unavailable: {exc}")
                else:
                    logger.warning("Kinematics unavailable (URDF missing)")
                
                self._connected = True
                logger.info("✅ Robot connected successfully")
                return True
                
            except Exception as e:
                import traceback
                logger.error(f"Failed to connect: {e}")
                logger.error(f"Traceback: {traceback.format_exc()}")
                self._connected = False
                return False
    
    def disconnect(self):
        """Disconnect from robot"""
        with self._lock:
            if self._robot:
                try:
                    self._robot.disconnect()
                    logger.info("Robot disconnected")
                except Exception as e:
                    logger.error(f"Error disconnecting: {e}")
                finally:
                    self._robot = None
                    self._kinematics = None
                    self._connected = False
    
    def is_connected(self) -> bool:
        """Check if robot is connected"""
        return self._connected
    
    def get_position(self) -> Dict:
        """
        Get current robot position
        
        Returns:
            Dict with joints, xyz, rpy, pose, and timestamp
        """
        with self._lock:
            if not self._connected or not self._robot:
                raise RuntimeError("Robot not connected")
            
            try:
                obs = self._robot.get_observation()
                return self._build_position_result(obs)
                
            except Exception as e:
                logger.error(f"Failed to get position: {e}")
                raise
    
    def move_joints(self, joint_positions: Dict[str, float]) -> bool:
        """
        Move specific joints to target positions
        
        Args:
            joint_positions: Dict of {joint_name: angle_degrees}
        
        Returns:
            Success status
        """
        with self._lock:
            if not self._connected or not self._robot:
                raise RuntimeError("Robot not connected")
            
            try:
                # Get current position
                current = self._robot.get_observation()
                
                # Build action dict (merge with current positions)
                action = {}
                for joint in ["shoulder_pan", "shoulder_lift", "elbow_flex", 
                             "wrist_flex", "wrist_roll", "gripper"]:
                    if joint in joint_positions:
                        action[f"{joint}.pos"] = float(joint_positions[joint])
                    else:
                        action[f"{joint}.pos"] = float(current[f"{joint}.pos"])
                
                # Send action
                self._robot.send_action(action)
                logger.info(f"Moved joints: {joint_positions}")
                return True
                
            except Exception as e:
                logger.error(f"Failed to move joints: {e}")
                raise
    
    def move_xyz(
        self,
        x: float,
        y: float,
        z: float,
        gripper: Optional[float] = None
    ) -> Tuple[bool, Optional[float]]:
        """
        Move end-effector to XYZ position using IK
        
        Args:
            x, y, z: Target position in meters
            gripper: Gripper position 0-100% (optional)
        
        Returns:
            (success, ik_error)
        """
        with self._lock:
            if not self._connected or not self._robot:
                raise RuntimeError("Robot not connected")
            
            if not self._kinematics:
                raise RuntimeError("Kinematics not available")
            
            try:
                success, errors = self._move_with_pose_target(
                    x=x,
                    y=y,
                    z=z,
                    roll=None,
                    pitch=None,
                    yaw=None,
                    gripper=gripper,
                )
                logger.info(
                    f"Moved to XYZ: [{x:.3f}, {y:.3f}, {z:.3f}], "
                    f"error: {errors['position']:.4f}m"
                )
                return success, errors["position"]
                
            except Exception as e:
                logger.error(f"Failed to move XYZ: {e}")
                raise

    def move_pose(
        self,
        x: float,
        y: float,
        z: float,
        roll: float,
        pitch: float,
        yaw: float,
        gripper: Optional[float] = None,
    ) -> Tuple[bool, Dict[str, Optional[float]]]:
        """
        Move end-effector to XYZ + RPY pose using IK.

        Roll, pitch, yaw are expressed in radians.
        """
        with self._lock:
            if not self._connected or not self._robot:
                raise RuntimeError("Robot not connected")

            if not self._kinematics:
                raise RuntimeError("Kinematics not available")

            try:
                success, errors = self._move_with_pose_target(
                    x=x,
                    y=y,
                    z=z,
                    roll=roll,
                    pitch=pitch,
                    yaw=yaw,
                    gripper=gripper,
                )

                if errors["position"] > self.ik_position_tolerance:
                    logger.warning(
                        "Position IK error %.4fm exceeded tolerance %.4fm",
                        errors["position"],
                        self.ik_position_tolerance,
                    )
                if (
                    errors["orientation"] is not None
                    and errors["orientation"] > self.ik_orientation_tolerance
                ):
                    logger.warning(
                        "Orientation IK error %.4frad exceeded tolerance %.4frad",
                        errors["orientation"],
                        self.ik_orientation_tolerance,
                    )

                logger.info(
                    "Moved to pose xyz=[%.3f, %.3f, %.3f] rpy=[%.3f, %.3f, %.3f], "
                    "errors=%s",
                    x,
                    y,
                    z,
                    roll,
                    pitch,
                    yaw,
                    errors,
                )
                return success, errors
            except Exception as e:
                logger.error(f"Failed to move pose: {e}")
                raise
    
    def move_relative(
        self,
        dx: float = 0,
        dy: float = 0,
        dz: float = 0,
        droll: float = 0,
        dpitch: float = 0,
        dyaw: float = 0,
    ) -> Tuple[bool, Dict[str, Optional[float]]]:
        """Move relative to current position"""
        position = self.get_position()
        if not position["xyz"]:
            raise RuntimeError("Cannot get current XYZ position")
        
        current_xyz = position["xyz"]
        target_x = current_xyz[0] + dx
        target_y = current_xyz[1] + dy
        target_z = current_xyz[2] + dz

        has_orientation_delta = any(abs(delta) > 1e-9 for delta in (droll, dpitch, dyaw))
        if has_orientation_delta:
            if not position["rpy"]:
                raise RuntimeError("Cannot get current RPY orientation")

            current_rpy = position["rpy"]
            return self.move_pose(
                target_x,
                target_y,
                target_z,
                current_rpy[0] + droll,
                current_rpy[1] + dpitch,
                current_rpy[2] + dyaw,
            )

        success, position_error = self.move_xyz(target_x, target_y, target_z)
        return success, {"position": position_error, "orientation": None}
    
    def set_torque(self, enabled: bool) -> bool:
        """Enable or disable motor torque"""
        with self._lock:
            if not self._connected or not self._robot:
                raise RuntimeError("Robot not connected")
            
            try:
                bus = getattr(self._robot, "bus", None)
                if bus is None:
                    raise RuntimeError("Robot motor bus not available")

                if enabled:
                    bus.enable_torque()
                else:
                    bus.disable_torque()

                # Refresh cached state after toggling torque so follow-up motion
                # commands use a fresh observation instead of stale joint data.
                observation = self._robot.get_observation()
                position = self._build_position_result(observation)

                logger.info(
                    "Motor torque %s; refreshed joints=%s",
                    "enabled" if enabled else "disabled",
                    position["joints"],
                )
                return True
            except Exception as e:
                logger.error(f"Failed to set torque: {e}")
                raise
    
    def _load_safe_position(self):
        """Load safe position from file"""
        try:
            with open(self.safe_position_file, 'r') as f:
                data = json.load(f)
                self._safe_position = data.get("position", {})
                logger.info(f"Loaded safe position from {self.safe_position_file}")
        except Exception as e:
            logger.warning(f"Failed to load safe position: {e}")
    
    def get_safe_position(self) -> Optional[Dict]:
        """Get saved safe position"""
        return self._safe_position
    
    def move_to_safe_position(self) -> bool:
        """Move to saved safe position"""
        if not self._safe_position:
            raise RuntimeError("No safe position available")
        
        return self.move_joints(self._safe_position)
    
    def record_safe_position(self) -> Dict:
        """Record current position as safe position"""
        position = self.get_position()
        self._safe_position = position["joints"]
        
        # Save to file
        if self.safe_position_file:
            try:
                data = {
                    "position": self._safe_position,
                    "timestamp": position.get("timestamp")
                }
                with open(self.safe_position_file, 'w') as f:
                    json.dump(data, f, indent=2)
                logger.info(f"Saved safe position to {self.safe_position_file}")
            except Exception as e:
                logger.error(f"Failed to save safe position: {e}")
        
        return self._safe_position

    def _extract_joints(self, observation: Dict) -> Dict[str, float]:
        """Extract joints from observation, reusing kinematics helper when available."""
        if self._kinematics:
            return self._kinematics.joints_from_observation(observation)

        return {
            "shoulder_pan": float(observation["shoulder_pan.pos"]),
            "shoulder_lift": float(observation["shoulder_lift.pos"]),
            "elbow_flex": float(observation["elbow_flex.pos"]),
            "wrist_flex": float(observation["wrist_flex.pos"]),
            "wrist_roll": float(observation["wrist_roll.pos"]),
            "gripper": float(observation["gripper.pos"]),
        }

    def _build_position_result(self, observation: Dict) -> Dict:
        """Build and cache a position payload from a raw robot observation."""
        joints = self._extract_joints(observation)
        xyz = None
        rpy = None

        if self._kinematics:
            try:
                pose = self._kinematics.forward_kinematics(joints)
                xyz = pose["xyz"]
                rpy = pose["rpy"]
                logger.debug(f"FK calculated pose: xyz={xyz}, rpy={rpy}")
            except Exception as e:
                logger.error(f"FK calculation failed: {e}", exc_info=True)
        else:
            logger.debug("Kinematics not available for FK calculation")

        result = {
            "joints": joints,
            "xyz": xyz,
            "rpy": rpy,
            "pose": {
                "xyz": xyz,
                "rpy": rpy,
            } if xyz is not None else None,
            "timestamp": observation.get("timestamp", None),
        }
        self._last_position = result
        return result

    def _move_with_pose_target(
        self,
        x: float,
        y: float,
        z: float,
        roll: Optional[float],
        pitch: Optional[float],
        yaw: Optional[float],
        gripper: Optional[float] = None,
    ) -> Tuple[bool, Dict[str, Optional[float]]]:
        """Solve IK, send action, and return error metrics."""
        current = self._robot.get_observation()
        current_joints = self._extract_joints(current)
        target_rpy = None if None in (roll, pitch, yaw) else [roll, pitch, yaw]

        ik_result = self._kinematics.solve_pose_ik(
            current_joints=current_joints,
            xyz=[x, y, z],
            rpy=target_rpy,
        )

        action = {
            **{
                f"{joint}.pos": angle
                for joint, angle in ik_result["arm_joints"].items()
            },
            "gripper.pos": float(
                gripper if gripper is not None else current_joints["gripper"]
            ),
        }

        self._robot.send_action(action)
        return True, ik_result["errors"]
