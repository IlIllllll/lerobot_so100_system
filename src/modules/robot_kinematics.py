"""
Robot kinematics helpers for SO100 XYZ-only EE control.
"""
from pathlib import Path
from typing import Dict, Sequence

import numpy as np

from ..utils.lerobot_paths import ensure_lerobot_on_path


class RobotKinematics:
    """FK/IK utilities built around lerobot's EE control kinematics."""

    default_end_effector_frame = "jaw"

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
        lerobot_repo_path: str | None = None,
    ):
        urdf_file = Path(urdf_path)
        if not urdf_file.exists():
            raise FileNotFoundError(f"URDF not found: {urdf_file}")

        self.position_weight = position_weight
        self.end_effector_frame = end_effector_frame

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
        """Solve XYZ-only IK using lerobot's end-effector control model."""
        target_xyz = np.asarray(xyz, dtype=float)
        current_joint_array = self._joint_dict_to_array(current_joints, include_gripper=True)
        current_transform = self.robot.forward_kinematics(current_joint_array[: len(self.arm_joint_names)])

        desired_pose = np.array(current_transform, copy=True)
        desired_pose[:3, 3] = target_xyz

        solution = self.robot.inverse_kinematics(
            current_joint_pos=current_joint_array,
            desired_ee_pose=desired_pose,
            position_weight=self.position_weight,
            orientation_weight=0.0,
        )
        arm_solution_deg = solution[: len(self.arm_joint_names)]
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
