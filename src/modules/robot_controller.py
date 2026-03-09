"""
Robot controller module - wraps SO100 IK control
Thread-safe access to SO100 arm
"""
import json
import threading
import time
from pathlib import Path
from typing import Any, Dict, Optional, Tuple

import numpy as np

from ..utils.logger import setup_logger
from ..utils.lerobot_paths import ensure_lerobot_on_path
from .robot_kinematics import RobotKinematics

logger = setup_logger("robot_controller", log_dir="logs")


class RobotController:
    """Thread-safe SO100 robot controller with XYZ-only EE control."""
    xyz_goal_tolerance = 0.002
    xyz_stall_tolerance = 0.006
    xyz_progress_epsilon = 5e-4
    xyz_stall_limit = 3
    xyz_segment_step = 0.015
    xyz_min_segment_step = 0.004
    xyz_max_segment_attempts = 30
    xyz_settle_time_s = 0.1
    
    def __init__(
        self,
        port: str = "/dev/ttyACM0",
        lerobot_repo_path: Optional[str] = None,
        urdf_path: Optional[str] = None,
        calibration_dir: Optional[str] = None,
        safe_position_file: Optional[str] = None,
        end_effector_frame: str = "jaw",
        ik_position_weight: float = 1.0,
        ik_position_tolerance: float = 0.01,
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
        self.lerobot_repo_path = lerobot_repo_path
        self.urdf_path = urdf_path
        self.calibration_dir = calibration_dir
        self.safe_position_file = safe_position_file
        self.end_effector_frame = end_effector_frame
        self.ik_position_weight = ik_position_weight
        self.ik_position_tolerance = ik_position_tolerance
        
        self._lock = threading.Lock()
        self._robot: Optional[Any] = None
        self._kinematics: Optional[RobotKinematics] = None
        self._kinematics_error: Optional[str] = None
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
                ensure_lerobot_on_path(self.lerobot_repo_path)
                from lerobot.robots.so_follower import SO100Follower, SO100FollowerConfig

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
                            position_tolerance=self.ik_position_tolerance,
                            lerobot_repo_path=self.lerobot_repo_path,
                        )
                        self._kinematics_error = None
                        logger.info(
                            "Kinematics initialized with URDF: %s (frame=%s, tolerance=%.6f)",
                            self.urdf_path,
                            self.end_effector_frame,
                            self.ik_position_tolerance,
                        )
                    except Exception as exc:
                        self._kinematics = None
                        self._kinematics_error = str(exc)
                        logger.warning(f"Kinematics unavailable: {exc}")
                else:
                    self._kinematics_error = "URDF path not configured"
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
                    self._kinematics_error = None
                    self._connected = False
    
    def is_connected(self) -> bool:
        """Check if robot is connected"""
        return self._connected

    def get_kinematics_status(self) -> Dict[str, Optional[str]]:
        """Expose kinematics readiness and failure reason."""
        return {
            "available": self._kinematics is not None,
            "reason": None if self._kinematics is not None else self._kinematics_error,
        }
    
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
                raise RuntimeError(
                    f"Kinematics not available: {self._kinematics_error or 'unknown reason'}"
                )
            
            try:
                success, errors = self._move_with_xyz_target(
                    x=x,
                    y=y,
                    z=z,
                    gripper=gripper,
                )
                if success:
                    logger.info(
                        f"Moved to XYZ: [{x:.3f}, {y:.3f}, {z:.3f}], "
                        f"error: {errors['position']:.4f}m"
                    )
                else:
                    logger.warning(
                        f"Move to XYZ failed: [{x:.3f}, {y:.3f}, {z:.3f}], "
                        f"error: {errors['position']:.4f}m"
                    )
                return success, errors["position"]
                
            except Exception as e:
                logger.error(f"Failed to move XYZ: {e}")
                raise

    def move_relative(
        self,
        dx: float = 0,
        dy: float = 0,
        dz: float = 0,
    ) -> Tuple[bool, Dict[str, Optional[float]]]:
        """Move relative to the current XYZ position."""
        position = self.get_position()
        if not position["xyz"]:
            reason = position.get("pose_unavailable_reason") or "Cannot get current XYZ position"
            raise RuntimeError(reason)
        
        current_xyz = position["xyz"]
        target_x = current_xyz[0] + dx
        target_y = current_xyz[1] + dy
        target_z = current_xyz[2] + dz

        success, position_error = self.move_xyz(target_x, target_y, target_z)
        return success, {"position": position_error}
    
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
        pose_unavailable_reason = None

        if self._kinematics:
            try:
                pose = self._kinematics.forward_kinematics(joints)
                xyz = pose["xyz"]
                rpy = pose["rpy"]
                logger.debug(f"FK calculated pose: xyz={xyz}, rpy={rpy}")
            except Exception as e:
                pose_unavailable_reason = f"FK calculation failed: {e}"
                logger.error(f"FK calculation failed: {e}", exc_info=True)
        else:
            pose_unavailable_reason = self._kinematics_error or "Kinematics not initialized"
            logger.debug("Kinematics not available for FK calculation")

        result = {
            "joints": joints,
            "xyz": xyz,
            "rpy": rpy,
            "pose": {
                "xyz": xyz,
                "rpy": rpy,
            } if xyz is not None else None,
            "kinematics_available": self._kinematics is not None,
            "pose_unavailable_reason": None if xyz is not None else pose_unavailable_reason,
            "timestamp": observation.get("timestamp", None),
        }
        self._last_position = result
        return result

    def _send_gripper_update_if_needed(
        self, current_joints: Dict[str, float], gripper: Optional[float]
    ) -> None:
        """Send a hold-position action when only the gripper still needs updating."""
        if gripper is None:
            return

        target_gripper = float(gripper)
        current_gripper = float(current_joints["gripper"])
        if np.isclose(current_gripper, target_gripper):
            return

        action = {
            f"{joint}.pos": (
                target_gripper if joint == "gripper" else float(current_joints[joint])
            )
            for joint in [
                "shoulder_pan",
                "shoulder_lift",
                "elbow_flex",
                "wrist_flex",
                "wrist_roll",
                "gripper",
            ]
        }
        self._robot.send_action(action)
        logger.info(
            "XYZ already settled; sent gripper update from %.2f to %.2f",
            current_gripper,
            target_gripper,
        )

    def _move_with_xyz_target(
        self,
        x: float,
        y: float,
        z: float,
        gripper: Optional[float] = None,
    ) -> Tuple[bool, Dict[str, Optional[float]]]:
        """Move toward the XYZ goal in small Cartesian segments."""
        target_xyz = np.asarray([x, y, z], dtype=float)
        segment_step = self.xyz_segment_step
        last_error = None
        stall_count = 0

        for attempt_idx in range(1, self.xyz_max_segment_attempts + 1):
            current = self._robot.get_observation()
            current_joints = self._extract_joints(current)
            current_pose = self._kinematics.forward_kinematics(current_joints)
            current_xyz = np.asarray(current_pose["xyz"], dtype=float)

            remaining = target_xyz - current_xyz
            remaining_norm = float(np.linalg.norm(remaining))

            if remaining_norm <= self.xyz_goal_tolerance:
                self._send_gripper_update_if_needed(current_joints, gripper)
                logger.info(
                    "XYZ move reached goal after %d segments: target=%s current=%s error=%.4fm",
                    attempt_idx - 1,
                    np.round(target_xyz, 4).tolist(),
                    np.round(current_xyz, 4).tolist(),
                    remaining_norm,
                )
                return True, {"position": remaining_norm}

            if last_error is not None:
                progress = last_error - remaining_norm
                if progress < self.xyz_progress_epsilon:
                    stall_count += 1
                else:
                    stall_count = 0

                if (
                    stall_count >= self.xyz_stall_limit
                    and remaining_norm <= self.xyz_stall_tolerance
                ):
                    self._send_gripper_update_if_needed(current_joints, gripper)
                    logger.info(
                        "XYZ move accepted after stalled fine correction: target=%s current=%s error=%.4fm stall_count=%d",
                        np.round(target_xyz, 4).tolist(),
                        np.round(current_xyz, 4).tolist(),
                        remaining_norm,
                        stall_count,
                    )
                    return True, {"position": remaining_norm}
            else:
                stall_count = 0

            direction = remaining / remaining_norm
            segment_distance = min(remaining_norm, segment_step)
            segment_target = current_xyz + direction * segment_distance

            logger.info(
                "XYZ move segment %d/%d: current=%s segment_target=%s final_target=%s remaining=%.4fm step=%.4fm",
                attempt_idx,
                self.xyz_max_segment_attempts,
                np.round(current_xyz, 4).tolist(),
                np.round(segment_target, 4).tolist(),
                np.round(target_xyz, 4).tolist(),
                remaining_norm,
                segment_distance,
            )

            last_error = remaining_norm

            ik_result = self._kinematics.solve_xyz_ik(
                current_joints=current_joints,
                xyz=segment_target.tolist(),
            )

            if not ik_result["success"]:
                if segment_step <= self.xyz_min_segment_step:
                    logger.warning(
                        "IK segment failed at minimum step %.4fm for final target %s; remaining=%.4fm best_error=%.4fm",
                        segment_step,
                        np.round(target_xyz, 4).tolist(),
                        remaining_norm,
                        ik_result["errors"]["position"],
                    )
                    return False, {"position": remaining_norm}

                new_segment_step = max(segment_step / 2.0, self.xyz_min_segment_step)
                logger.warning(
                    "IK segment failed; shrinking Cartesian step from %.4fm to %.4fm for target %s",
                    segment_step,
                    new_segment_step,
                    np.round(target_xyz, 4).tolist(),
                )
                segment_step = new_segment_step
                continue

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
            time.sleep(self.xyz_settle_time_s)
            segment_step = min(self.xyz_segment_step, max(segment_distance, segment_step * 1.5))

        logger.warning(
            "XYZ move exceeded max segments for target %s; last_error=%.4fm",
            np.round(target_xyz, 4).tolist(),
            last_error if last_error is not None else -1.0,
        )
        return False, {"position": last_error}
