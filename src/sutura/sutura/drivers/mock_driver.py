from sutura.drivers.base_driver import BaseArmDriver

# Same pose as pyniryo 1.0.5 `move_to_home_pose` for the Ned1 (rad).
HOME = [0.0, 0.3, -1.3, 0.0, 0.0, 0.0]


class MockArmDriver(BaseArmDriver):
    """
    Mock driver for the robotic arm, simulating its behavior for testing purposes.
    This driver provides methods to connect, disconnect, send joint position commands,
    retrieve joint positions and torques, and perform an emergency stop.
    """

    def __init__(self, num_joints: int = 6):
        self.num_joints = num_joints
        self._current_positions = [0.0] * num_joints
        self._current_torques = [0.0] * num_joints
        self.is_connected = False

    def connect(self) -> bool:
        self.is_connected = True
        return True

    def disconnect(self) -> None:
        self.is_connected = False

    def set_joint_positions(self, joint_angles: list[float]) -> bool:
        if not self.is_connected or len(joint_angles) != self.num_joints:
            return False
        # Simulate the robotic arm moving to the desired positions
        self._current_positions = list(joint_angles)
        return True

    def move_to_home(self) -> bool:
        if not self.is_connected or self.num_joints != len(HOME):
            return False
        self._current_positions = list(HOME)
        return True

    def get_joint_positions(self) -> list[float]:
        return self._current_positions

    def get_joint_torques(self) -> list[float]:
        # Simulate some arbitrary torque values for testing purposes
        return [0.1] * self.num_joints

    def emergency_stop(self) -> None:
        self.set_joint_positions(self._current_positions)