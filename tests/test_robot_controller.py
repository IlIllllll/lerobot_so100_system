import unittest

from src.modules.robot_controller import RobotController


class FakeRobot:
    def __init__(self):
        self.actions = []

    def get_observation(self):
        return {
            "shoulder_pan.pos": 10.0,
            "shoulder_lift.pos": 20.0,
            "elbow_flex.pos": 30.0,
            "wrist_flex.pos": 40.0,
            "wrist_roll.pos": 50.0,
            "gripper.pos": 60.0,
            "timestamp": 123.456,
        }

    def send_action(self, action):
        self.actions.append(action)


class FakeKinematics:
    def joints_from_observation(self, observation):
        return {
            "shoulder_pan": float(observation["shoulder_pan.pos"]),
            "shoulder_lift": float(observation["shoulder_lift.pos"]),
            "elbow_flex": float(observation["elbow_flex.pos"]),
            "wrist_flex": float(observation["wrist_flex.pos"]),
            "wrist_roll": float(observation["wrist_roll.pos"]),
            "gripper": float(observation["gripper.pos"]),
        }

    def forward_kinematics(self, joints):
        assert joints["shoulder_pan"] == 10.0
        return {
            "xyz": [0.2, 0.0, 0.15],
            "rpy": [0.1, -0.2, 0.3],
        }


class RobotControllerTests(unittest.TestCase):
    def test_get_position_returns_pose_fields(self):
        controller = RobotController()
        controller._connected = True
        controller._robot = FakeRobot()
        controller._kinematics = FakeKinematics()

        position = controller.get_position()

        self.assertEqual(position["xyz"], [0.2, 0.0, 0.15])
        self.assertEqual(position["rpy"], [0.1, -0.2, 0.3])
        self.assertEqual(
            position["pose"],
            {
                "xyz": [0.2, 0.0, 0.15],
                "rpy": [0.1, -0.2, 0.3],
            },
        )
        self.assertEqual(position["joints"]["gripper"], 60.0)

    def test_move_xyz_sends_gripper_when_xyz_already_at_goal(self):
        controller = RobotController()
        controller._connected = True
        controller._robot = FakeRobot()
        controller._kinematics = FakeKinematics()

        success, position_error = controller.move_xyz(0.2, 0.0, 0.15, gripper=30)

        self.assertTrue(success)
        self.assertEqual(position_error, 0.0)
        self.assertEqual(len(controller._robot.actions), 1)
        self.assertEqual(controller._robot.actions[0]["gripper.pos"], 30.0)
        self.assertEqual(controller._robot.actions[0]["shoulder_pan.pos"], 10.0)


if __name__ == "__main__":
    unittest.main()
