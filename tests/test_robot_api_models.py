import unittest
from pydantic import ValidationError

from src.api.robot import PoseMoveRequest, RelativeMoveRequest


class RobotApiModelTests(unittest.TestCase):
    def test_pose_move_request_accepts_full_pose(self):
        request = PoseMoveRequest(
            x=0.2,
            y=0.0,
            z=0.15,
            roll=0.1,
            pitch=-0.2,
            yaw=0.3,
            gripper=50.0,
        )

        self.assertEqual(request.roll, 0.1)
        self.assertEqual(request.pitch, -0.2)
        self.assertEqual(request.yaw, 0.3)
        self.assertEqual(request.gripper, 50.0)

    def test_pose_move_request_requires_rpy_fields(self):
        with self.assertRaises(ValidationError):
            PoseMoveRequest(x=0.2, y=0.0, z=0.15)

    def test_relative_move_request_defaults_orientation_offsets_to_zero(self):
        request = RelativeMoveRequest(dx=0.01, dy=-0.02, dz=0.03)

        self.assertEqual(request.droll, 0.0)
        self.assertEqual(request.dpitch, 0.0)
        self.assertEqual(request.dyaw, 0.0)


if __name__ == "__main__":
    unittest.main()
