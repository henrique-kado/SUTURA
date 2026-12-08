"""
ned1_smoke_test with a fake driver: no network, no robot, no pyniryo, no real waiting.
"""

import csv

import pytest

from sutura.drivers import ned1_smoke_test as smoke
from sutura.drivers.ned1_smoke_test import (
    EXIT_ERROR,
    EXIT_FAIL,
    EXIT_PASS,
    main,
    signed_errors,
    summarize_errors,
)

START = [0.0, 0.5, -1.0, 0.0, 0.0, 0.0]
ZERO = [0.0] * 6


class FakeDriver:
    """Positions after a motion are goal + an error vector.

    `immediate_error` applies to the first reading after a motion (the one taken right after
    the blocking command returns); `settled_error` to every later reading. Both can be a
    function of the 1-based motion number (out/back of each cycle count separately).
    """

    instances = []

    def __init__(self, ip_address, velocity_percent, max_step_rad, *,
                 immediate_error=ZERO, settled_error=ZERO, connect_ok=True, motion_ok=True,
                 drop_after_motion=False):
        self.ip_address, self.velocity_percent, self.max_step_rad = ip_address, velocity_percent, max_step_rad
        self._immediate, self._settled = immediate_error, settled_error
        self._connect_ok, self._motion_ok, self._drop = connect_ok, motion_ok, drop_after_motion
        self.positions = list(START)
        self.is_connected = False
        self.last_error = None
        self.goals = []
        self.motions = 0
        self.reads_since_motion = 0
        self.disconnected = False
        FakeDriver.instances.append(self)

    def _err(self, spec):
        return spec(self.motions) if callable(spec) else spec

    def connect(self):
        self.is_connected = self._connect_ok
        if not self._connect_ok:
            self.last_error = "Connection failed: fake"
        return self._connect_ok

    def disconnect(self):
        self.disconnected = True

    def move_to_home(self):
        self.positions = [0.0, 0.3, -1.3, 0.0, 0.0, 0.0]
        return True

    def set_joint_positions(self, goal):
        if not self._motion_ok:
            self.last_error = "Command rejected: fake"
            return False
        self.motions += 1
        self.goals.append(list(goal))
        self._goal = list(goal)
        self.reads_since_motion = 0
        if self._drop:
            self.is_connected = False
        return True

    def get_joint_positions(self):
        if not self.motions:
            return list(self.positions)
        spec = self._immediate if self.reads_since_motion == 0 else self._settled
        self.reads_since_motion += 1
        return [g + e for g, e in zip(self._goal, self._err(spec))]


def vec(joint, value):
    out = [0.0] * 6
    out[joint - 1] = value
    return out


def run(argv, capsys, **driver_kwargs):
    """Runs main() with a fake driver and a recording clock/sleep. Returns (code, output, driver, sleeps)."""
    FakeDriver.instances.clear()
    sleeps = []
    clock_state = [0.0]

    def sleep(seconds):
        sleeps.append(seconds)
        clock_state[0] += seconds

    def clock():
        clock_state[0] += 0.01
        return clock_state[0]

    code = main(
        ['--yes'] + argv,
        driver_factory=lambda **kw: FakeDriver(**kw, **driver_kwargs),
        sleep=sleep,
        clock=clock,
    )
    out = capsys.readouterr().out
    return code, out, FakeDriver.instances[-1], sleeps


# ----------------------------------------------------------------------
# helpers
# ----------------------------------------------------------------------
def test_signed_errors_are_read_minus_target():
    assert signed_errors([1.0, 2.0], [0.5, 2.5]) == [0.5, -0.5]


def test_summarize_errors_mean_and_max_of_absolute_values():
    goal = [0.0] * 6
    readings = [vec(1, 0.1), vec(1, -0.3), vec(2, 0.2)]
    mean, worst = summarize_errors(readings, goal)
    assert mean[0] == pytest.approx((0.1 + 0.3 + 0.0) / 3)
    assert worst[0] == pytest.approx(0.3)
    assert worst[1] == pytest.approx(0.2)
    assert worst[2:] == [0.0] * 4


# ----------------------------------------------------------------------
# verdict and exit code
# ----------------------------------------------------------------------
def test_pass_when_settled_error_of_moved_joint_is_below_tolerance(capsys):
    code, out, driver, _ = run(['--joint', '1'], capsys, settled_error=vec(1, 0.004))
    assert code == EXIT_PASS == 0
    assert "PASS" in out and "tolerance 0.0100" in out
    assert driver.disconnected


def test_fail_when_settled_error_of_moved_joint_exceeds_tolerance(capsys):
    code, out, _, _ = run(['--joint', '1'], capsys, settled_error=vec(1, 0.0227))
    assert code == EXIT_FAIL == 2
    assert "FAIL" in out and "0.0227" in out and "tolerance 0.0100" in out
    assert "Smoke test OK" not in out


def test_error_equal_to_tolerance_is_a_fail(capsys):
    # Exactly representable values: the criterion is strict (error < tolerance).
    code, out, _, _ = run(['--joint', '1', '--delta', '0.25', '--tolerance', '0.125'], capsys,
                          settled_error=vec(1, 0.125))
    assert code == EXIT_FAIL
    assert "FAIL" in out


def test_tolerance_argument_is_used(capsys):
    code, out, _, _ = run(['--joint', '1', '--tolerance', '0.05'], capsys, settled_error=vec(1, 0.0227))
    assert code == EXIT_PASS
    assert "tolerance 0.0500" in out


def test_large_error_right_after_return_does_not_matter_if_it_settles(capsys):
    code, out, _, _ = run(['--joint', '1'], capsys,
                          immediate_error=vec(1, 0.05), settled_error=vec(1, 0.002))
    assert code == EXIT_PASS
    assert "+0.0500" in out  # still shown


def test_error_on_another_joint_is_reported_and_highlighted_but_does_not_decide(capsys):
    settled = [0.0, 0.0, 0.02, 0.0, 0.0, 0.0]
    code, out, _, _ = run(['--joint', '1'], capsys, settled_error=settled)
    assert code == EXIT_PASS
    assert "largest settled error: J3 0.0200 rad; moved joint J1: 0.0000 rad" in out
    assert "J3 0.0200*" in out


def test_fail_if_any_cycle_or_direction_is_bad(capsys):
    # 3 cycles x (out, back) = 6 motions; only the 5th motion (cycle 3, out) is off.
    def settled(motion):
        return vec(1, 0.03) if motion == 5 else ZERO

    code, out, driver, _ = run(['--joint', '1', '--repeat', '3'], capsys, settled_error=settled)
    assert driver.motions == 6
    assert code == EXIT_FAIL
    assert "6 movements" in out


def test_worst_joint_is_the_one_with_largest_settled_max_error(capsys):
    settled = [0.0, 0.0, 0.0, 0.0, 0.012, 0.0]
    _, out, _, _ = run(['--joint', '2'], capsys, settled_error=settled)
    assert "largest settled error: J5 0.0120 rad" in out


# ----------------------------------------------------------------------
# readings and timing
# ----------------------------------------------------------------------
def test_settle_and_sample_spacing(capsys):
    _, _, driver, sleeps = run(['--settle', '1.5', '--samples', '4', '--repeat', '2'], capsys)
    # per motion: one settle, then 3 gaps between 4 samples; 4 motions
    assert sleeps.count(1.5) == 4
    assert sleeps.count(smoke.SAMPLE_INTERVAL_S) == 4 * 3
    assert driver.motions == 4


def test_goals_are_out_then_back_to_the_start_pose(capsys):
    _, _, driver, _ = run(['--joint', '3', '--delta', '-0.1', '--repeat', '2'], capsys)
    out_goal = list(START)
    out_goal[2] += -0.1
    assert driver.goals == [out_goal, START, out_goal, START]


def test_home_option_moves_home_first_and_uses_it_as_start(capsys):
    _, _, driver, _ = run(['--home', '--joint', '6'], capsys)
    assert driver.goals[1] == [0.0, 0.3, -1.3, 0.0, 0.0, 0.0]


# ----------------------------------------------------------------------
# csv
# ----------------------------------------------------------------------
def test_csv_has_one_row_per_reading_with_positions_and_targets(tmp_path, capsys):
    path = tmp_path / "j1.csv"
    settled = vec(1, 0.003)
    code, _, driver, _ = run(
        ['--joint', '1', '--delta', '0.1', '--samples', '3', '--repeat', '2', '--csv', str(path)],
        capsys, immediate_error=vec(1, 0.02), settled_error=settled)
    assert code == EXIT_PASS
    with open(path, newline='') as handle:
        rows = list(csv.reader(handle))
    header, data = rows[0], rows[1:]
    assert header[:5] == ['cycle', 'phase', 'reading', 't_since_command_s', 't_since_motion_end_s']
    assert header[5:] == [f'pos_j{j}' for j in range(1, 7)] + [f'target_j{j}' for j in range(1, 7)]
    assert len(data) == 2 * 2 * (1 + 3)  # cycles x phases x (immediate + samples)
    first = data[0]
    assert first[:3] == ['1', 'out', 'immediate']
    assert float(first[5]) == pytest.approx(START[0] + 0.1 + 0.02)  # pos_j1
    assert float(first[11]) == pytest.approx(START[0] + 0.1)        # target_j1
    assert data[1][2] == 'settled' and float(data[1][5]) == pytest.approx(START[0] + 0.1 + 0.003)
    assert [r[1] for r in data[:8]] == ['out'] * 4 + ['back'] * 4
    assert {r[0] for r in data} == {'1', '2'}
    # times grow within a motion
    times = [float(r[3]) for r in data[:4]]
    assert times == sorted(times)


def test_unwritable_csv_fails_before_connecting(tmp_path, capsys):
    FakeDriver.instances.clear()
    code = main(['--yes', '--csv', str(tmp_path / "missing_dir" / "x.csv")],
                driver_factory=lambda **kw: FakeDriver(**kw))
    assert code == EXIT_ERROR
    assert "cannot write --csv" in capsys.readouterr().out
    assert FakeDriver.instances == []


# ----------------------------------------------------------------------
# failures are never reported as PASS
# ----------------------------------------------------------------------
def test_connection_failure_exit_1(capsys):
    code, out, _, _ = run([], capsys, connect_ok=False)
    assert code == EXIT_ERROR
    assert "FAILED" in out and "PASS" not in out


def test_rejected_motion_exit_1_and_disconnects(capsys):
    code, out, driver, _ = run([], capsys, motion_ok=False)
    assert code == EXIT_ERROR
    assert "FAILED (out)" in out
    assert driver.disconnected


def test_link_lost_after_motion_is_not_a_pass(capsys):
    code, out, driver, _ = run([], capsys, drop_after_motion=True)
    assert code == EXIT_ERROR
    assert "link to the robot lost" in out
    assert "PASS" not in out
    assert driver.disconnected


def test_declining_the_confirmation_does_nothing(monkeypatch, capsys):
    FakeDriver.instances.clear()
    monkeypatch.setattr('builtins.input', lambda _prompt: 'n')
    code = main([], driver_factory=lambda **kw: FakeDriver(**kw))
    assert code == EXIT_PASS
    assert FakeDriver.instances[-1].motions == 0
    assert FakeDriver.instances[-1].is_connected is False


# ----------------------------------------------------------------------
# arguments
# ----------------------------------------------------------------------
@pytest.mark.parametrize("bad", [
    ['--samples', '0'], ['--repeat', '0'], ['--settle', '-1'], ['--tolerance', '0'],
    ['--delta', '0.5'], ['--joint', '7'],
])
def test_invalid_arguments_exit_1_not_2(bad, capsys):
    # Exit code 2 is reserved for a measured FAIL.
    with pytest.raises(SystemExit) as info:
        main(bad, driver_factory=lambda **kw: FakeDriver(**kw))
    assert info.value.code == EXIT_ERROR
    capsys.readouterr()


def test_defaults_match_the_brief(capsys):
    code, _, driver, sleeps = run([], capsys)
    assert code == EXIT_PASS
    assert driver.velocity_percent == 10 and driver.ip_address == '169.254.200.200'
    assert sleeps.count(1.0) == 2                       # --settle 1.0, out and back
    assert sleeps.count(smoke.SAMPLE_INTERVAL_S) == 2 * 4  # --samples 5
    assert driver.motions == 2                          # --repeat 1
    assert smoke.DEFAULT_TOLERANCE_RAD == 0.01
