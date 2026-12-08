"""
Ned1 hardware smoke test, without ROS.

Connects, calibrates if needed, reads joints, then moves ONE joint by a small offset
and back, one or more times. Every motion asks for confirmation first.

For each movement the test reports the per-joint error (read position minus target):
  * right after the blocking command returns ("after return"), and
  * from `--samples` readings taken after a `--settle` wait ("settled").
The final verdict is PASS or FAIL against `--tolerance`, and is based on the settled
readings of the joint that was moved, in every cycle and in both directions.

    ros2 run sutura ned1_smoke_test --joint 1 --delta 0.1 --velocity 10 \\
        --settle 1.0 --samples 5 --repeat 3 --csv j1.csv
    # or, without building the package:
    python3 -m sutura.drivers.ned1_smoke_test --ip 169.254.200.200

Exit code: 0 = PASS (or nothing to do), 1 = connection, motion or usage error, 2 = FAIL.

The default IP is the robot's address over direct Ethernet (hotspot mode: 10.10.10.10).
Requires pyniryo 1.0.5 (see docs/drivers/ned1.md).
"""

import argparse
import csv
import logging
import sys
import time
from typing import Callable

from sutura.drivers.ned1_driver import Ned1ArmDriver

EXIT_PASS = 0
EXIT_ERROR = 1
EXIT_FAIL = 2

SAMPLE_INTERVAL_S = 0.2
DEFAULT_TOLERANCE_RAD = 0.01  # CONFIRMAR: criterion of the DRIVER-02 script, not validated on hardware.
NUM_JOINTS = 6


class _Parser(argparse.ArgumentParser):
    """Usage errors exit with 1, so that exit code 2 can only mean "measured FAIL"."""

    def error(self, message):
        self.print_usage(sys.stderr)
        self.exit(EXIT_ERROR, f"{self.prog}: error: {message}\n")


class _MotionFailed(Exception):
    """The driver refused or failed a motion command."""


class _LinkLost(Exception):
    """The driver reports that the robot is no longer connected (readings would be stale)."""


def _confirm(question: str, assume_yes: bool) -> bool:
    if assume_yes:
        return True
    return input(f"{question} [y/N] ").strip().lower() == 'y'


# ----------------------------------------------------------------------
# Pure helpers (unit tested)
# ----------------------------------------------------------------------
def signed_errors(read: list[float], goal: list[float]) -> list[float]:
    """Per-joint error, read minus goal (rad)."""
    return [r - g for r, g in zip(read, goal)]


def summarize_errors(readings: list[list[float]], goal: list[float]) -> tuple[list[float], list[float]]:
    """Per-joint mean and maximum absolute error over several readings."""
    abs_errors = [[abs(e) for e in signed_errors(read, goal)] for read in readings]
    count = len(abs_errors)
    mean = [sum(row[j] for row in abs_errors) / count for j in range(NUM_JOINTS)]
    worst = [max(row[j] for row in abs_errors) for j in range(NUM_JOINTS)]
    return mean, worst


def _vector(values: list[float], fmt: str, highlight: int | None = None) -> str:
    cells = []
    for index, value in enumerate(values):
        mark = '*' if index == highlight else ' '
        cells.append(f"J{index + 1} {format(value, fmt)}{mark}")
    return "  ".join(cells)


# ----------------------------------------------------------------------
# Measurement
# ----------------------------------------------------------------------
def _read(driver) -> list[float]:
    positions = driver.get_joint_positions()
    # While the link is down the driver returns its last cached positions: not a measurement.
    if not getattr(driver, 'is_connected', True):
        raise _LinkLost(getattr(driver, 'last_error', None) or "Link to the robot lost.")
    return positions


def _measure_movement(driver, goal, cycle, phase, args, csv_writer, sleep, clock) -> dict:
    """Sends one blocking motion to `goal` and measures the error. Returns the summary."""
    t_command = clock()
    if not driver.set_joint_positions(goal):
        raise _MotionFailed(f"FAILED ({phase}): {driver.last_error}")
    t_done = clock()

    def log_row(kind: str, positions: list[float]) -> None:
        if csv_writer is None:
            return
        now = clock()
        csv_writer.writerow(
            [cycle, phase, kind, f"{now - t_command:.3f}", f"{now - t_done:.3f}"]
            + [f"{v:.6f}" for v in positions]
            + [f"{v:.6f}" for v in goal]
        )

    immediate = _read(driver)
    log_row('immediate', immediate)

    sleep(args.settle)
    settled = []
    for index in range(args.samples):
        if index:
            sleep(SAMPLE_INTERVAL_S)
        reading = _read(driver)
        settled.append(reading)
        log_row('settled', reading)

    mean, worst = summarize_errors(settled, goal)
    return {
        'immediate': signed_errors(immediate, goal),
        'mean': mean,
        'max': worst,
    }


def _report_movement(cycle, cycles, phase, goal, joint_index, result) -> None:
    worst_joint = max(range(NUM_JOINTS), key=lambda j: result['max'][j])
    print(f"[cycle {cycle}/{cycles}] {phase}: target joint_{joint_index + 1} = {goal[joint_index]:+.4f} rad")
    print("  after return, signed error (read - target, rad):")
    print(f"    {_vector(result['immediate'], '+.4f')}")
    print("  settled, mean |error| (rad):")
    print(f"    {_vector(result['mean'], '.4f')}")
    print("  settled, max |error| (rad), * = largest:")
    print(f"    {_vector(result['max'], '.4f', worst_joint)}")
    print(f"  largest settled error: J{worst_joint + 1} {result['max'][worst_joint]:.4f} rad; "
          f"moved joint J{joint_index + 1}: {result['max'][joint_index]:.4f} rad")


def _verdict(results: list[dict], joint_index: int, tolerance: float) -> tuple[bool, str]:
    """PASS only if the settled max |error| of the moved joint is < tolerance in every movement."""
    worst = max(r['max'][joint_index] for r in results)
    passed = worst < tolerance
    relation = '<' if passed else '>='
    text = (f"{'PASS' if passed else 'FAIL'}: moved joint J{joint_index + 1}, worst settled max |error| "
            f"{worst:.4f} rad {relation} tolerance {tolerance:.4f} rad "
            f"({len(results)} movements)")
    return passed, text


# ----------------------------------------------------------------------
def main(
    argv: list[str] | None = None,
    *,
    driver_factory: Callable[..., object] = Ned1ArmDriver,
    sleep: Callable[[float], None] = time.sleep,
    clock: Callable[[], float] = time.monotonic,
) -> int:
    parser = _Parser(description="Ned1 hardware smoke test")
    parser.add_argument('--ip', default='169.254.200.200', help="Robot IP address (hotspot: 10.10.10.10)")
    parser.add_argument('--joint', type=int, default=1, choices=range(1, 7), help="Joint to move (1-6)")
    parser.add_argument('--delta', type=float, default=0.1, help="Offset in radians (|delta| <= 0.3)")
    parser.add_argument('--velocity', type=int, default=10, help="Max velocity percentage (1-100)")
    parser.add_argument('--home', action='store_true', help="Go to home pose before the test")
    parser.add_argument('--settle', type=float, default=1.0,
                        help="Seconds to wait after each motion before the settled readings (default 1.0)")
    parser.add_argument('--samples', type=int, default=5,
                        help=f"Settled readings per motion, {SAMPLE_INTERVAL_S} s apart (default 5)")
    parser.add_argument('--repeat', type=int, default=1, help="Out/back cycles (default 1)")
    parser.add_argument('--tolerance', type=float, default=DEFAULT_TOLERANCE_RAD,
                        help=f"PASS limit in rad for the settled error of the moved joint (default {DEFAULT_TOLERANCE_RAD})")
    parser.add_argument('--csv', metavar='FILE', default=None,
                        help="Write one row per reading (cycle, phase, times, 6 positions, 6 targets)")
    parser.add_argument('--yes', action='store_true', help="Skip confirmations")
    args = parser.parse_args(argv)

    if abs(args.delta) > 0.3:
        parser.error("--delta is limited to 0.3 rad for a smoke test.")
    if args.settle < 0:
        parser.error("--settle must be >= 0.")
    if args.samples < 1:
        parser.error("--samples must be >= 1.")
    if args.repeat < 1:
        parser.error("--repeat must be >= 1.")
    if args.tolerance <= 0:
        parser.error("--tolerance must be > 0.")

    csv_file = None
    csv_writer = None
    if args.csv:
        try:
            csv_file = open(args.csv, 'w', newline='')  # Fails early, before touching the robot.
        except OSError as exc:
            print(f"FAILED: cannot write --csv file: {exc}")
            return EXIT_ERROR
        csv_writer = csv.writer(csv_file)
        csv_writer.writerow(
            ['cycle', 'phase', 'reading', 't_since_command_s', 't_since_motion_end_s']
            + [f'pos_j{j}' for j in range(1, NUM_JOINTS + 1)]
            + [f'target_j{j}' for j in range(1, NUM_JOINTS + 1)]
        )

    try:
        return _run(args, csv_writer, driver_factory, sleep, clock)
    finally:
        if csv_file is not None:
            csv_file.close()


def _run(args, csv_writer, driver_factory, sleep, clock) -> int:
    logging.basicConfig(level=logging.INFO, format='[%(levelname)s] %(message)s')
    driver = driver_factory(ip_address=args.ip, velocity_percent=args.velocity, max_step_rad=0.35)
    joint_index = args.joint - 1

    print("Keep the power switch within reach. The arm may move during calibration.")
    if not _confirm("Connect to the robot?", args.yes):
        return EXIT_PASS
    if not driver.connect():
        print(f"FAILED: {driver.last_error}")
        return EXIT_ERROR

    try:
        start = driver.get_joint_positions()
        print("Current joints (rad):", ", ".join(f"{v:.3f}" for v in start))

        if args.home and _confirm("Move to home pose?", args.yes):
            if not driver.move_to_home():
                print(f"FAILED: {driver.last_error}")
                return EXIT_ERROR
            start = _read(driver)

        target = list(start)
        target[joint_index] += args.delta
        if not _confirm(
            f"Move joint_{args.joint} by {args.delta:+.3f} rad and back, {args.repeat} cycle(s)?", args.yes
        ):
            return EXIT_PASS

        results = []
        for cycle in range(1, args.repeat + 1):
            for phase, goal in (("out", target), ("back", start)):
                result = _measure_movement(driver, goal, cycle, phase, args, csv_writer, sleep, clock)
                _report_movement(cycle, args.repeat, phase, goal, joint_index, result)
                results.append(result)

        passed, text = _verdict(results, joint_index, args.tolerance)
        print(text)
        return EXIT_PASS if passed else EXIT_FAIL
    except _MotionFailed as exc:
        print(str(exc))
        return EXIT_ERROR
    except _LinkLost as exc:
        print(f"FAILED: link to the robot lost, measurement aborted: {exc}")
        return EXIT_ERROR
    finally:
        driver.disconnect()


if __name__ == '__main__':
    sys.exit(main())
