"""
ArmDriverNode with the mock driver: the emergency stop latch lives in the node and must work
for any driver, even one without its own latch (the mock has none). No network, no robot.

The callbacks are called directly; the command worker thread is the real one.
The whole file is skipped (pytestmark, never at module level) when rclpy is not available.
"""

import threading
import time

import pytest

try:
    import rclpy
    from std_msgs.msg import Float32MultiArray
    from std_srvs.srv import Trigger

    from sutura.drivers.arm_driver_node import ArmDriverNode
except ImportError:  # No ROS 2 environment sourced.
    rclpy = None

pytestmark = pytest.mark.skipif(
    rclpy is None,
    reason="rclpy is not available: source /opt/ros/jazzy/setup.bash to run the node tests",
)

HOME = [0.0, 0.3, -1.3, 0.0, 0.0, 0.0]
POSE_A = [0.1, 0.3, -1.3, 0.0, 0.0, 0.0]
POSE_B = [0.2, 0.3, -1.3, 0.0, 0.0, 0.0]


class LoggerSpy:
    """Records log messages (the real rclpy logger keeps none)."""

    def __init__(self):
        self.lines = []

    def _add(self, level, message):
        self.lines.append((level, message))

    def debug(self, message, *args, **kwargs):
        self._add('DEBUG', message)

    def info(self, message, *args, **kwargs):
        self._add('INFO', message)

    def warn(self, message, *args, **kwargs):
        self._add('WARN', message)

    warning = warn

    def error(self, message, *args, **kwargs):
        self._add('ERROR', message)


class JointStateSpy:
    def __init__(self):
        self.published = []

    def publish(self, msg):
        self.published.append(msg)


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    if not rclpy.ok():
        rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()


@pytest.fixture
def node():
    n = ArmDriverNode()  # arm.type defaults to 'mock'
    n.joint_state_pub = JointStateSpy()
    spy = LoggerSpy()
    n.get_logger = lambda: spy  # the node calls self.get_logger() every time
    yield n
    n.destroy_node()


def wait_for(predicate, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.01)
    return predicate()


def settle_worker(node):
    """Waits until the worker has nothing queued, then gives it time to act on a dequeued item."""
    wait_for(lambda: node._commands.empty())
    time.sleep(0.3)


def command(node, positions):
    node._command_callback(Float32MultiArray(data=list(positions)))


def call(callback):
    return callback(None, Trigger.Response())


def positions(node):
    return [round(v, 6) for v in node.driver.get_joint_positions()]


def logged(node, text):
    return any(text in message for _, message in node.get_logger().lines)


# ----------------------------------------------------------------------
def test_mock_driver_has_no_latch_of_its_own(node):
    # The tests below only prove something if the driver itself cannot block commands.
    assert not hasattr(node.driver, 'estop_latched')
    assert not hasattr(node.driver, 'reset_emergency_stop')


def test_command_is_applied_before_emergency_stop(node):
    command(node, POSE_A)
    assert wait_for(lambda: positions(node) == POSE_A)


def test_emergency_stop_blocks_the_next_command(node):
    command(node, POSE_A)
    assert wait_for(lambda: positions(node) == POSE_A)

    response = call(node._estop_callback)
    assert response.success is True

    command(node, POSE_B)
    settle_worker(node)
    assert positions(node) == POSE_A
    assert logged(node, "Command ignored: emergency stop latched.")


def test_emergency_stop_blocks_home(node):
    command(node, POSE_A)
    assert wait_for(lambda: positions(node) == POSE_A)
    call(node._estop_callback)

    response = call(node._home_callback)
    assert response.success is False
    assert "Emergency stop latched" in response.message
    settle_worker(node)
    assert positions(node) == POSE_A


def test_worker_drops_a_command_queued_before_the_stop(node):
    # A command that was already in the queue (or dequeued) when the stop arrived must not run.
    calls = []
    real = node.driver.set_joint_positions
    node.driver.set_joint_positions = lambda goal: calls.append(goal) or real(goal)

    call(node._estop_callback)
    node._commands.put(('move', POSE_B))
    settle_worker(node)

    # (MockArmDriver.emergency_stop itself re-sends the current pose, which is not the queued goal.)
    assert POSE_B not in calls
    assert positions(node) == [0.0] * 6


def test_emergency_stop_empties_the_queue(node):
    # Keep the worker busy so that a command stays queued, then stop.
    release = []
    real = node.driver.set_joint_positions

    def slow(goal):
        # Block only the worker thread; MockArmDriver.emergency_stop also calls this method.
        if threading.current_thread() is node._worker:
            wait_for(lambda: release, timeout=3.0)
        return real(goal)

    node.driver.set_joint_positions = slow
    command(node, POSE_A)                      # picked up by the worker, blocks in slow()
    assert wait_for(lambda: node._commands.empty())
    command(node, POSE_B)                      # stays queued behind it
    assert not node._commands.empty()

    call(node._estop_callback)
    assert node._commands.empty()
    release.append(True)


def test_reset_releases_commands_and_home(node):
    command(node, POSE_A)
    assert wait_for(lambda: positions(node) == POSE_A)
    call(node._estop_callback)

    response = call(node._reset_estop_callback)
    assert response.success is True

    command(node, POSE_B)
    assert wait_for(lambda: positions(node) == POSE_B)

    response = call(node._home_callback)
    assert response.success is True
    assert wait_for(lambda: positions(node) == HOME)


def test_status_goes_to_estop_and_back_to_ready(node):
    node._publish_state()
    assert node._last_status == 'READY'

    call(node._estop_callback)
    assert node._current_status() == 'ESTOP'
    node._publish_state()
    assert node._last_status == 'ESTOP'

    call(node._reset_estop_callback)
    assert node._current_status() == 'READY'
    node._publish_state()
    assert node._last_status == 'READY'


def test_home_with_mock_reaches_the_home_pose(node):
    response = call(node._home_callback)
    assert response.success is True
    assert wait_for(lambda: positions(node) == HOME)

    node._publish_state()
    assert [round(v, 6) for v in node.joint_state_pub.published[-1].position] == HOME


def test_emergency_stop_latches_even_if_the_driver_stop_raises(node):
    def broken():
        raise RuntimeError("driver stop failed")

    node.driver.emergency_stop = broken
    response = call(node._estop_callback)
    assert response.success is True            # the node latch exists and is on
    assert "driver stop failed" in response.message

    command(node, POSE_A)
    settle_worker(node)
    assert positions(node) == [0.0] * 6


def test_reset_without_a_stop_is_harmless(node):
    response = call(node._reset_estop_callback)
    assert response.success is True
    command(node, POSE_A)
    assert wait_for(lambda: positions(node) == POSE_A)
