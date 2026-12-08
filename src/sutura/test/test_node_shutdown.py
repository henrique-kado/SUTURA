"""
Ctrl+C (SIGINT) on a running node must disconnect and exit with code 0, without a traceback.

In ROS 2 Jazzy the rclpy SIGINT handler already shuts the context down, so a second
rclpy.shutdown() in main() raises RCLError ("rcl_shutdown already called"). Each node runs in a
child process (real rclpy, mock driver, no network) and receives SIGINT once it is spinning.
Skipped (pytestmark, never at module level) without rclpy, and on Windows, where SIGINT cannot be
sent to a child process this way.
"""

import os
import signal
import subprocess
import sys
import threading
import time

import pytest

try:
    import rclpy  # noqa: F401
    import sutura
except ImportError:  # No ROS 2 environment sourced.
    rclpy = None

pytestmark = [
    pytest.mark.skipif(
        rclpy is None,
        reason="rclpy is not available: source /opt/ros/jazzy/setup.bash to run the node tests",
    ),
    pytest.mark.skipif(sys.platform == 'win32', reason="SIGINT cannot be sent to a child process on Windows"),
]

START_TIMEOUT_S = 40.0
EXIT_TIMEOUT_S = 20.0

NODES = [
    # (id, import path of main(), log line that proves the node is up and spinning)
    ('arm_driver_node', 'sutura.drivers.arm_driver_node', 'Hardware status: READY'),
    ('planning_node', 'sutura.planning.planning_node', 'SUTURA Planning Node rodando'),
]


def run_and_interrupt(module: str, ready_text: str):
    """Starts main() of `module`, sends SIGINT after `ready_text` is logged. Returns (code, output)."""
    package_root = os.path.dirname(os.path.dirname(os.path.abspath(sutura.__file__)))
    env = dict(os.environ)
    env['PYTHONPATH'] = os.pathsep.join([package_root] + ([env['PYTHONPATH']] if env.get('PYTHONPATH') else []))
    env['PYTHONUNBUFFERED'] = '1'
    env['RCUTILS_LOGGING_USE_STDOUT'] = '0'
    env['RCUTILS_LOGGING_BUFFERED_STREAM'] = '0'

    proc = subprocess.Popen(
        [sys.executable, '-c', f'from {module} import main; main()'],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env,
    )
    lines = []
    ready = threading.Event()

    def reader():
        for line in proc.stdout:
            lines.append(line)
            if ready_text in line:
                ready.set()

    thread = threading.Thread(target=reader, daemon=True)
    thread.start()
    try:
        if not ready.wait(START_TIMEOUT_S):
            proc.kill()
            pytest.fail(f"{module} did not report '{ready_text}' in {START_TIMEOUT_S}s:\n{''.join(lines)}")
        time.sleep(1.0)  # Let spin() run for a moment.
        proc.send_signal(signal.SIGINT)
        try:
            code = proc.wait(EXIT_TIMEOUT_S)
        except subprocess.TimeoutExpired:
            proc.kill()
            pytest.fail(f"{module} did not exit {EXIT_TIMEOUT_S}s after SIGINT:\n{''.join(lines)}")
        thread.join(timeout=5.0)
        return code, ''.join(lines)
    finally:
        if proc.poll() is None:
            proc.kill()


@pytest.mark.parametrize('name,module,ready_text', NODES, ids=[n[0] for n in NODES])
def test_sigint_exits_cleanly(name, module, ready_text):
    code, output = run_and_interrupt(module, ready_text)
    assert 'Traceback' not in output, output
    assert 'RCLError' not in output, output
    assert code == 0, f"{name} exited with {code}:\n{output}"
