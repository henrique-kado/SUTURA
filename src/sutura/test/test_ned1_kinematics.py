"""Tests of the Ned1 forward kinematics (reference values from the DRIVER-10 brief)."""

import math

import numpy as np
import pytest

from sutura.utils import ned1_kinematics as kin
from sutura.utils.ned1_kinematics import (
    forward_kinematics,
    tip_error_mm,
    tool_position_mm,
)

HOME = [0.0, 0.3, -1.3, 0.0, 0.0, 0.0]
P3 = [0.0, 0.0, -0.9, 0.0, -0.5, 0.0]
P4 = [0.4, -0.2, -0.6, 0.0, -0.6, 0.0]


@pytest.mark.parametrize(
    ('q', 'expected'),
    [
        (HOME, (130.5, 0.0, 176.3)),
        (P3, (199.7, 0.0, 189.6)),
        (P4, (238.4, 100.8, 200.7)),
    ],
)
def test_reference_poses_within_half_millimetre(q, expected):
    position = tool_position_mm(q)
    assert np.allclose(position, expected, atol=0.5), position


def test_joint_3_sensitivity_at_home():
    shifted = list(HOME)
    shifted[2] += 0.01
    shift = np.linalg.norm(tool_position_mm(shifted) - tool_position_mm(HOME))
    assert shift == pytest.approx(2.79, abs=0.05)


def test_tip_error_is_zero_for_equal_vectors():
    assert tip_error_mm(P4, list(P4)) == 0.0


def test_tip_error_matches_sensitivity():
    shifted = list(HOME)
    shifted[2] += 0.01
    assert tip_error_mm(HOME, shifted) == pytest.approx(2.79, abs=0.05)


def test_rotation_part_is_orthonormal():
    pose = forward_kinematics(P4)
    rotation = pose[:3, :3]
    assert np.allclose(rotation @ rotation.T, np.eye(3), atol=1e-9)
    assert np.linalg.det(rotation) == pytest.approx(1.0)
    assert np.allclose(pose[3], [0, 0, 0, 1])


def test_joint_6_does_not_move_the_tool_origin():
    other = list(HOME)
    other[5] = 1.0
    assert np.allclose(tool_position_mm(HOME), tool_position_mm(other), atol=1e-6)


def test_tool_offset_is_expressed_in_the_tool_frame_and_in_metres():
    pose = forward_kinematics(HOME)
    offset_m = (0.0, 0.0, 0.05)
    expected = pose[:3, 3] + pose[:3, :3] @ np.array(offset_m) * 1000.0
    assert np.allclose(tool_position_mm(HOME, offset_m), expected, atol=1e-6)
    assert np.linalg.norm(tool_position_mm(HOME, offset_m) - tool_position_mm(HOME)) == (
        pytest.approx(50.0)
    )


def test_offset_along_joint_6_axis_stays_still_and_off_axis_offset_moves():
    # The joint_6 axis is the x axis of tool_link (hand_tool_joint rpy = (-pi/2, -pi/2, 0)).
    other = list(HOME)
    other[5] = 1.0
    assert tip_error_mm(HOME, other, (0.03, 0.0, 0.0)) == pytest.approx(0.0, abs=1e-6)
    # Off-axis point at 30 mm: chord of a 1 rad rotation, 2 * 30 * sin(0.5) mm.
    expected = 2 * 30.0 * math.sin(0.5)
    assert tip_error_mm(HOME, other, (0.0, 0.0, 0.03)) == pytest.approx(expected, abs=1e-6)


@pytest.mark.parametrize('bad', [[], [0.0] * 5, [0.0] * 7])
def test_wrong_length_raises_value_error(bad):
    with pytest.raises(ValueError):
        forward_kinematics(bad)
    with pytest.raises(ValueError):
        tool_position_mm(bad)
    with pytest.raises(ValueError):
        tip_error_mm(bad, HOME)
    with pytest.raises(ValueError):
        tip_error_mm(HOME, bad)


def test_wrong_offset_length_raises_value_error():
    with pytest.raises(ValueError):
        forward_kinematics(HOME, (0.0, 0.0))


# --- checks of the equations derived in docs/drivers/ned1_cinematica.md -------------------

def _rpy_closed_form(phi, theta, psi):
    """Developed form of R(phi, theta, psi), Jaulin INMOOC eq. (2.1)."""
    cf, sf = math.cos(phi), math.sin(phi)
    ct, st = math.cos(theta), math.sin(theta)
    cp, sp = math.cos(psi), math.sin(psi)
    return np.array([
        [ct * cp, -cf * sp + st * cp * sf, sp * sf + st * cp * cf],
        [ct * sp, cp * cf + st * sp * sf, -cp * sf + st * cf * sp],
        [-st, ct * sf, ct * cf],
    ])


@pytest.mark.parametrize('angles', [(0.3, -0.7, 1.1), (math.pi, -math.pi / 2, math.pi), (0, 0, 0)])
def test_rpy_matrix_matches_closed_form(angles):
    assert np.allclose(kin._rpy_matrix(*angles), _rpy_closed_form(*angles), atol=1e-12)


def test_exp_of_k_axis_is_the_elementary_z_rotation():
    q = 0.83
    expected = np.array([[math.cos(q), -math.sin(q), 0], [math.sin(q), math.cos(q), 0], [0, 0, 1]])
    assert np.allclose(kin._exp_so3((0.0, 0.0, q)), expected, atol=1e-12)


def _rho(a):
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])


def _planar_closed_form_mm(q):
    """Closed form for joint_4 = 0, valid for any joint_1 and joint_6 (see the document)."""
    d0 = np.array([0.0, 0.1715])
    a1 = np.array([0.012, 0.221])
    b = np.array([0.235, 0.0325])
    a3 = np.array([0.0412, 0.00925])
    r = d0 + _rho(q[1]) @ (a1 + _rho(q[2]) @ (b + _rho(q[4]) @ a3))
    return 1000.0 * np.array([r[0] * math.cos(q[0]), r[0] * math.sin(q[0]), r[1]])


@pytest.mark.parametrize(
    'q', [HOME, P3, P4, [0.7, 0.1, 0.5, 0.0, 0.4, 1.1], [-0.5, -0.1, -0.2, 0.0, -0.3, -2.0]]
)
def test_planar_closed_form_matches_the_chain_when_joint_4_is_zero(q):
    assert np.allclose(_planar_closed_form_mm(q), tool_position_mm(q), atol=1e-6)


def test_position_jacobian_column_is_axis_cross_lever_arm():
    # d p / d q_i = z_{i-1} ^ (p_tool - o_{i-1}), all in base_link (derivation in the document).
    q = np.array([0.2, 0.1, -0.5, 0.8, 0.4, 0.3])
    p_tool = tool_position_mm(q)
    frame = np.eye(4)
    for i, (fixed, angle) in enumerate(zip(kin._JOINT_FIXED_TRANSFORMS, q, strict=True)):
        frame = frame @ fixed
        axis = frame[:3, 2].copy()
        origin = frame[:3, 3] * 1000.0
        step = np.zeros(6)
        step[i] = 1e-6
        numeric = (tool_position_mm(q + step) - tool_position_mm(q - step)) / 2e-6
        assert np.allclose(numeric, np.cross(axis, p_tool - origin), atol=1e-4), f'joint_{i + 1}'
        frame = frame @ kin._rot_z(float(angle))
