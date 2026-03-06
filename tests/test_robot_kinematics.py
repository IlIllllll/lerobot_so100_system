import unittest

import numpy as np

from src.modules.robot_kinematics import RobotKinematics


class RobotKinematicsTests(unittest.TestCase):
    def test_rpy_rotation_round_trip(self):
        rpy = np.array([0.3, -0.4, 1.2])

        rotation = RobotKinematics.rpy_to_rotation_matrix(*rpy)
        recovered_rpy = RobotKinematics.rotation_matrix_to_rpy(rotation)

        self.assertTrue(np.allclose(recovered_rpy, rpy, atol=1e-6))

    def test_rotation_angle_between_identical_rotations_is_zero(self):
        rotation = RobotKinematics.rpy_to_rotation_matrix(0.1, 0.2, 0.3)
        angle = RobotKinematics.rotation_angle_between(rotation, rotation)

        self.assertEqual(angle, 0.0)


if __name__ == "__main__":
    unittest.main()
