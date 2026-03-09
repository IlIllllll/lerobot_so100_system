"""
Robot kinematics helpers for SO100 XYZ-only EE control.
"""
from pathlib import Path
from typing import Dict, Sequence

import numpy as np

from ..utils.lerobot_paths import ensure_lerobot_on_path
from ..utils.logger import setup_logger

logger = setup_logger("robot_kinematics", log_dir="logs")


class RobotKinematics:
    """FK/IK utilities built around lerobot's EE control kinematics."""

    default_end_effector_frame = "gripper_frame_link"
    ik_iteration_limit = 40
    ik_search_limit = 4
    ik_position_tolerance = 5e-4
    ik_damping = 1e-5
    ik_jacobian_delta_deg = 0.5
    ik_max_step_deg = np.rad2deg(0.1)
    ik_restart_std_deg = 8.0

    joint_names = (
        "shoulder_pan",
        "shoulder_lift",
        "elbow_flex",
        "wrist_flex",
        "wrist_roll",
        "gripper",
    )
    arm_joint_names = joint_names[:-1]

    def __init__(
        self,
        urdf_path: str,
        end_effector_frame: str = default_end_effector_frame,
        position_weight: float = 1.0,
        position_tolerance: float = ik_position_tolerance,
        lerobot_repo_path: str | None = None,
    ):
        urdf_file = Path(urdf_path)
        if not urdf_file.exists():
            raise FileNotFoundError(f"URDF not found: {urdf_file}")

        self.urdf_path = urdf_file
        self.position_weight = position_weight
        self.ik_position_tolerance = max(float(position_tolerance), 1e-6)
        self.end_effector_frame = end_effector_frame
        self._rng = np.random.default_rng()

        ensure_lerobot_on_path(lerobot_repo_path)
        from lerobot.model.kinematics import RobotKinematics as LeRobotKinematics

        self.robot = LeRobotKinematics(
            urdf_path=str(urdf_file),
            target_frame_name=self.end_effector_frame,
            joint_names=list(self.arm_joint_names),
        )

    def joints_from_observation(self, observation: Dict) -> Dict[str, float]:
        """Extract joint values from an observation payload."""
        return {
            "shoulder_pan": float(observation["shoulder_pan.pos"]),
            "shoulder_lift": float(observation["shoulder_lift.pos"]),
            "elbow_flex": float(observation["elbow_flex.pos"]),
            "wrist_flex": float(observation["wrist_flex.pos"]),
            "wrist_roll": float(observation["wrist_roll.pos"]),
            "gripper": float(observation["gripper.pos"]),
        }

    def forward_kinematics(self, joints: Dict[str, float]) -> Dict[str, list]:
        """Compute end-effector XYZ and RPY from joint positions."""
        joint_state = self._joint_dict_to_array(joints, include_gripper=False)
        transform = self.robot.forward_kinematics(joint_state)
        return {
            "xyz": transform[:3, 3].tolist(),
            "rpy": self.rotation_matrix_to_rpy(transform[:3, :3]).tolist(),
        }

    def solve_xyz_ik(
        self,
        current_joints: Dict[str, float],
        xyz: Sequence[float],
    ) -> Dict[str, object]:
        """Solve XYZ-only IK with LM-style numerical iterations."""
        target_xyz = np.asarray(xyz, dtype=float)
        if target_xyz.shape != (3,):
            raise ValueError(f"Expected XYZ target with 3 values, got shape {target_xyz.shape}")

        current_joint_array = self._joint_dict_to_array(current_joints, include_gripper=False)
        arm_solution_deg, success = self._solve_xyz_ik_lm(current_joint_array, target_xyz)
        arm_joints = {
            joint_name: float(angle_deg)
            for joint_name, angle_deg in zip(self.arm_joint_names, arm_solution_deg)
        }

        solved_transform = self.robot.forward_kinematics(arm_solution_deg)
        position_error = float(
            np.linalg.norm(solved_transform[:3, 3] - target_xyz)
        )

        return {
            "arm_joints": arm_joints,
            "success": success,
            "errors": {
                "position": position_error,
            },
            "pose": {
                "xyz": solved_transform[:3, 3].tolist(),
                "rpy": self.rotation_matrix_to_rpy(solved_transform[:3, :3]).tolist(),
            },
        }

    @staticmethod
    def rotation_matrix_to_rpy(rotation: np.ndarray) -> np.ndarray:
        """Convert a rotation matrix to roll, pitch, yaw in radians."""
        sy = float(np.sqrt(rotation[0, 0] ** 2 + rotation[1, 0] ** 2))
        singular = sy < 1e-6

        if not singular:
            roll = float(np.arctan2(rotation[2, 1], rotation[2, 2]))
            pitch = float(np.arctan2(-rotation[2, 0], sy))
            yaw = float(np.arctan2(rotation[1, 0], rotation[0, 0]))
        else:
            roll = float(np.arctan2(-rotation[1, 2], rotation[1, 1]))
            pitch = float(np.arctan2(-rotation[2, 0], sy))
            yaw = 0.0

        return np.array([roll, pitch, yaw])

    def _joint_dict_to_array(self, joints: Dict[str, float], include_gripper: bool) -> np.ndarray:
        """Convert a joint dict into the degree array expected by lerobot."""
        joint_names = self.joint_names if include_gripper else self.arm_joint_names
        return np.asarray([float(joints[name]) for name in joint_names], dtype=float)

    def _solve_xyz_ik_lm(
        self,
        current_joint_array_deg: np.ndarray,
        target_xyz: np.ndarray,
    ) -> tuple[np.ndarray, bool]:
        """Use a damped least-squares solver seeded by the current joints."""
        current_joint_array_deg = np.asarray(current_joint_array_deg, dtype=float)
        position_weight = max(float(self.position_weight), 1e-6)
        best_q = np.array(current_joint_array_deg, copy=True)
        current_xyz = self._forward_position(best_q)
        best_error = float(np.linalg.norm(current_xyz - target_xyz))

        logger.info(
            "IK start: current_xyz=%s target_xyz=%s current_joints=%s initial_error=%.4fm",
            np.round(current_xyz, 4).tolist(),
            np.round(target_xyz, 4).tolist(),
            np.round(current_joint_array_deg, 3).tolist(),
            best_error,
        )

        if best_error <= self.ik_position_tolerance:
            logger.info("IK shortcut success: target already within tolerance")
            return np.array(current_joint_array_deg, copy=True), True

        for search_idx in range(self.ik_search_limit):
            if search_idx == 0:
                q = np.array(current_joint_array_deg, copy=True)
            else:
                q = self._sample_restart_configuration(current_joint_array_deg)

            for _ in range(self.ik_iteration_limit):
                current_xyz = self._forward_position(q)
                error = target_xyz - current_xyz
                error_norm = float(np.linalg.norm(error))

                if error_norm < best_error:
                    best_error = error_norm
                    best_q = np.array(q, copy=True)

                if error_norm <= self.ik_position_tolerance:
                    return self._smooth_joint_motion(current_joint_array_deg, q), True

                jacobian = self._numerical_position_jacobian(q)
                lhs = (
                    position_weight * (jacobian.T @ jacobian)
                    + self.ik_damping * np.eye(len(self.arm_joint_names))
                )
                rhs = position_weight * (jacobian.T @ error)

                try:
                    delta = np.linalg.solve(lhs, rhs)
                except np.linalg.LinAlgError:
                    break

                q = q + delta

        if best_error <= self.ik_position_tolerance:
            smoothed_q = self._smooth_joint_motion(current_joint_array_deg, best_q)
            logger.info(
                "IK converged after search: best_error=%.4fm best_q=%s smoothed_q=%s",
                best_error,
                np.round(best_q, 3).tolist(),
                np.round(smoothed_q, 3).tolist(),
            )
            return smoothed_q, True

        logger.warning(
            "IK failed: target_xyz=%s current_xyz=%s current_joints=%s best_error=%.4fm best_q=%s",
            np.round(target_xyz, 4).tolist(),
            np.round(self._forward_position(current_joint_array_deg), 4).tolist(),
            np.round(current_joint_array_deg, 3).tolist(),
            best_error,
            np.round(best_q, 3).tolist(),
        )

        return np.array(current_joint_array_deg, copy=True), False

    def _forward_position(self, joint_array_deg: np.ndarray) -> np.ndarray:
        """Return end-effector XYZ for the provided arm joint angles."""
        transform = self.robot.forward_kinematics(joint_array_deg)
        return np.asarray(transform[:3, 3], dtype=float)

    def _position_error(self, joint_array_deg: np.ndarray, target_xyz: np.ndarray) -> float:
        """Compute Euclidean XYZ error for a joint configuration."""
        return float(np.linalg.norm(self._forward_position(joint_array_deg) - target_xyz))

    def _numerical_position_jacobian(self, joint_array_deg: np.ndarray) -> np.ndarray:
        """Estimate the XYZ Jacobian with central finite differences."""
        jacobian = np.zeros((3, len(self.arm_joint_names)), dtype=float)

        for joint_idx in range(len(self.arm_joint_names)):
            joint_step = np.zeros(len(self.arm_joint_names), dtype=float)
            joint_step[joint_idx] = self.ik_jacobian_delta_deg

            pos_plus = self._forward_position(joint_array_deg + joint_step)
            pos_minus = self._forward_position(joint_array_deg - joint_step)
            jacobian[:, joint_idx] = (
                (pos_plus - pos_minus) / (2.0 * self.ik_jacobian_delta_deg)
            )

        return jacobian

    def _smooth_joint_motion(
        self,
        current_joint_array_deg: np.ndarray,
        solved_joint_array_deg: np.ndarray,
    ) -> np.ndarray:
        """Mirror the reference IK's per-joint output smoothing."""
        delta = np.clip(
            solved_joint_array_deg - current_joint_array_deg,
            -self.ik_max_step_deg,
            self.ik_max_step_deg,
        )
        return current_joint_array_deg + delta

    def _sample_restart_configuration(self, center_joint_array_deg: np.ndarray) -> np.ndarray:
        """Random restart in the observed motor-angle space."""
        noise = self._rng.normal(
            loc=0.0,
            scale=self.ik_restart_std_deg,
            size=len(self.arm_joint_names),
        )
        return np.asarray(center_joint_array_deg, dtype=float) + noise
