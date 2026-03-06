"""
Robot kinematics helpers for SO100 pose control.
"""
from pathlib import Path
from typing import Dict, Optional, Sequence

import numpy as np

try:
    import placo
    PLACO_AVAILABLE = True
except ImportError:
    PLACO_AVAILABLE = False


class RobotKinematics:
    """FK/IK utilities built around the SO100 URDF."""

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
        orientation_weight: float = 0.5,
    ):
        if not PLACO_AVAILABLE:
            raise RuntimeError("placo is not available")

        urdf_file = Path(urdf_path)
        if not urdf_file.exists():
            raise FileNotFoundError(f"URDF not found: {urdf_file}")

        self.robot = placo.RobotWrapper(str(urdf_file))
        self.end_effector_frame = self._resolve_end_effector_frame(end_effector_frame)
        self.position_weight = position_weight
        self.orientation_weight = orientation_weight
        self.base_dofs = self.robot.model.nq - len(self.joint_names)

        if self.base_dofs < 0:
            raise RuntimeError("Robot model has fewer DOFs than expected")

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
        full_state = self._joint_dict_to_state(joints)
        transform = self._compute_transform(full_state)
        return {
            "xyz": transform.translation.tolist(),
            "rpy": self.rotation_matrix_to_rpy(transform.rotation).tolist(),
        }

    def solve_pose_ik(
        self,
        current_joints: Dict[str, float],
        xyz: Sequence[float],
        rpy: Optional[Sequence[float]] = None,
    ) -> Dict[str, object]:
        """Solve IK for a target position and optional orientation."""
        self._joint_dict_to_state(current_joints)

        solver = placo.KinematicsSolver(self.robot)
        # The SO100 URDF is modeled with a floating base (`root_joint`).
        # Real hardware cannot move that base, so IK must only use arm joints.
        solver.mask_fbase(True)
        target_xyz = np.asarray(xyz, dtype=float)

        position_task = solver.add_position_task(self.end_effector_frame, target_xyz)
        position_task.configure("position", "soft", self.position_weight)

        target_rotation = None
        if rpy is not None:
            target_rotation = self.rpy_to_rotation_matrix(*rpy)
            orientation_task = solver.add_orientation_task(
                self.end_effector_frame, target_rotation
            )
            orientation_task.configure("orientation", "soft", self.orientation_weight)

        solver.solve(True)

        solution = self.robot.state.q[self.base_dofs:]
        arm_solution_deg = np.rad2deg(solution[: len(self.arm_joint_names)])
        arm_joints = {
            joint_name: float(angle_deg)
            for joint_name, angle_deg in zip(self.arm_joint_names, arm_solution_deg)
        }

        solved_transform = self._compute_transform(self.robot.state.q)
        position_error = float(
            np.linalg.norm(solved_transform.translation - target_xyz)
        )
        orientation_error = None
        if target_rotation is not None:
            orientation_error = float(
                self.rotation_angle_between(target_rotation, solved_transform.rotation)
            )

        return {
            "arm_joints": arm_joints,
            "errors": {
                "position": position_error,
                "orientation": orientation_error,
            },
            "pose": {
                "xyz": solved_transform.translation.tolist(),
                "rpy": self.rotation_matrix_to_rpy(solved_transform.rotation).tolist(),
            },
        }

    @staticmethod
    def rpy_to_rotation_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
        """Convert roll, pitch, yaw in radians to a rotation matrix."""
        cr, sr = np.cos(roll), np.sin(roll)
        cp, sp = np.cos(pitch), np.sin(pitch)
        cy, sy = np.cos(yaw), np.sin(yaw)

        return np.array(
            [
                [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                [-sp, cp * sr, cp * cr],
            ]
        )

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

    @staticmethod
    def rotation_angle_between(target: np.ndarray, actual: np.ndarray) -> float:
        """Return the angular distance between two rotation matrices."""
        delta = target.T @ actual
        cosine = (np.trace(delta) - 1.0) / 2.0
        cosine = float(np.clip(cosine, -1.0, 1.0))
        return float(np.arccos(cosine))

    def _joint_dict_to_state(self, joints: Dict[str, float]) -> np.ndarray:
        """Load a joint dictionary into the robot state."""
        joint_values_deg = [float(joints[name]) for name in self.joint_names]
        full_state = np.zeros(self.robot.model.nq)
        full_state[self.base_dofs :] = np.deg2rad(joint_values_deg)
        self.robot.state.q = full_state
        self.robot.update_kinematics()
        return full_state

    def _resolve_end_effector_frame(self, frame_name: str) -> str:
        """Normalize legacy end-effector names to a unique IK/FK frame."""
        available_frames = {frame.name for frame in self.robot.model.frames}

        # The SO100 URDF uses both a link and a joint named "gripper", which is
        # ambiguous for placo IK tasks. The "jaw" link is the unique gripper tip.
        if frame_name == "gripper" and self.default_end_effector_frame in available_frames:
            return self.default_end_effector_frame

        return frame_name

    def _compute_transform(self, full_state: np.ndarray):
        """Compute the end-effector transform for a given state."""
        import pinocchio as pin

        frame_id = self.robot.model.getFrameId(self.end_effector_frame, pin.FrameType.BODY)
        data = self.robot.model.createData()
        pin.framesForwardKinematics(self.robot.model, data, full_state)
        return data.oMf[frame_id]
