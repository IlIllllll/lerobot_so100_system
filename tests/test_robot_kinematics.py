import unittest

import numpy as np

from src.modules.robot_kinematics import RobotKinematics


class RobotKinematicsTests(unittest.TestCase):
    def test_rotation_matrix_to_rpy_identity(self):
        rotation = np.eye(3)
        recovered_rpy = RobotKinematics.rotation_matrix_to_rpy(rotation)

        self.assertTrue(np.allclose(recovered_rpy, np.zeros(3), atol=1e-6))

    def test_rotation_matrix_to_rpy_handles_singularity(self):
        rotation = np.array(
            [
                [0.0, 0.0, 1.0],
                [0.0, 1.0, 0.0],
                [-1.0, 0.0, 0.0],
            ]
        )
        recovered_rpy = RobotKinematics.rotation_matrix_to_rpy(rotation)

        self.assertEqual(recovered_rpy.shape, (3,))


if __name__ == "__main__":
    unittest.main()
