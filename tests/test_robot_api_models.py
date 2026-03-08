import unittest

from src.api.robot import RelativeMoveRequest, XYZMoveRequest


class RobotApiModelTests(unittest.TestCase):
    def test_xyz_move_request_accepts_gripper(self):
        request = XYZMoveRequest(x=0.2, y=0.0, z=0.15, gripper=50.0)

        self.assertEqual(request.x, 0.2)
        self.assertEqual(request.y, 0.0)
        self.assertEqual(request.z, 0.15)
        self.assertEqual(request.gripper, 50.0)

    def test_relative_move_request_defaults_xyz_offsets(self):
        request = RelativeMoveRequest(dx=0.01, dy=-0.02, dz=0.03)

        self.assertEqual(request.dx, 0.01)
        self.assertEqual(request.dy, -0.02)
        self.assertEqual(request.dz, 0.03)


if __name__ == "__main__":
    unittest.main()
