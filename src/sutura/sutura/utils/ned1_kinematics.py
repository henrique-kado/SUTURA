"""Forward kinematics of the Niryo Ned1 (pure numpy, no ROS, no pyniryo).

The chain is the one of the robot software 3.1.1: ned_ros tag v3.1.1,
``niryo_robot_description/urdf/ned/niryo_ned.urdf.xacro`` and ``niryo_ned_param.urdf.xacro``.
Every joint rotates about the local z axis. URDF origins are in metres and rpy in radians.
Joint angles are in rad.

Notation follows L. Jaulin, "Mobile robotics: Inertial" (INMOOC, ENSTA Bretagne):
  * ``R_{Rk}^{R0}`` is the rotation matrix whose columns are the axes of frame Rk written in R0,
    so that ``u|R0 = R_{Rk}^{R0} . u|Rk`` (section 1.9, eq. 1.9);
  * ``Exp(alpha n) = exp(alpha n^)`` is the Rodrigues formula (section 1.6, eq. 1.5);
  * roll-pitch-yaw: ``R(phi, theta, psi) = Exp(psi k) . Exp(theta j) . Exp(phi i)``
    (section 2.1, eq. 2.1). This is also the URDF rpy convention.
A joint turning by q about its local z axis contributes ``Exp(q k) = Rz(q)``.

The result is the pose of ``tool_link`` in ``base_link`` as a 4x4 homogeneous matrix whose
translation is in millimetres (project convention: positions in mm, angles in rad).
The joint_6 axis is the x axis of ``tool_link``: a tool offset along x stays still when joint_6
turns, an offset along y or z does not.

The derivation of the equations is in ``docs/drivers/ned1_cinematica.md``.
"""

from __future__ import annotations

import math
from collections.abc import Sequence

import numpy as np

Vector = Sequence[float] | np.ndarray

NUM_JOINTS = 6

_PI = math.pi
_HALF_PI = math.pi / 2.0

# (xyz in metres, rpy in rad) of each joint origin, parent -> child, in joint order.
# joint_1 base_link -> shoulder_link, joint_2 shoulder_link -> arm_link,
# joint_3 arm_link -> elbow_link, joint_4 elbow_link -> forearm_link,
# joint_5 forearm_link -> wrist_link, joint_6 wrist_link -> hand_link.
JOINT_ORIGINS: tuple[tuple[tuple[float, float, float], tuple[float, float, float]], ...] = (
    ((0.0, 0.0, 0.1065), (0.0, 0.0, 0.0)),
    ((0.0, 0.0, 0.065), (_HALF_PI, -_HALF_PI, 0.0)),
    ((0.221, -0.012, 0.0), (0.0, 0.0, -_HALF_PI)),
    ((0.047, 0.0325, 0.0), (0.0, _HALF_PI, 0.0)),
    ((0.0, 0.0, 0.188), (_PI, -_HALF_PI, _PI)),
    ((0.0197, 0.00925, 0.0), (0.0, _HALF_PI, 0.0)),
)

# Fixed joint hand_tool_joint: hand_link -> tool_link.
TOOL_ORIGIN: tuple[tuple[float, float, float], tuple[float, float, float]] = (
    (0.0, 0.0, 0.0215),
    (-_HALF_PI, -_HALF_PI, 0.0),
)

_M_TO_MM = 1000.0


def _wedge(w: Vector) -> np.ndarray:
    """Skew-symmetric matrix w^ such that w^ . x = w ^ x (cross product)."""
    wx, wy, wz = w
    return np.array([[0.0, -wz, wy], [wz, 0.0, -wx], [-wy, wx, 0.0]])


def _exp_so3(w: Sequence[float]) -> np.ndarray:
    """Exp(w) = exp(w^) by the Rodrigues formula: I + sin(a) n^ + (1 - cos(a)) n^ . n^."""
    vector = np.asarray(w, dtype=float)
    alpha = float(np.linalg.norm(vector))
    if alpha == 0.0:
        return np.eye(3)
    n_wedge = _wedge(vector / alpha)
    return np.eye(3) + math.sin(alpha) * n_wedge + (1.0 - math.cos(alpha)) * n_wedge @ n_wedge


def _rpy_matrix(phi: float, theta: float, psi: float) -> np.ndarray:
    """R(phi, theta, psi) = Exp(psi k) . Exp(theta j) . Exp(phi i) (roll, pitch, yaw)."""
    return _exp_so3((0.0, 0.0, psi)) @ _exp_so3((0.0, theta, 0.0)) @ _exp_so3((phi, 0.0, 0.0))


def _origin_transform(xyz: Vector, rpy: Sequence[float]) -> np.ndarray:
    """Homogeneous transform [R p; 0 1] of a URDF origin, translation in metres."""
    t = np.eye(4)
    t[:3, :3] = _rpy_matrix(*rpy)
    t[:3, 3] = xyz
    return t


def _rot_z(angle: float) -> np.ndarray:
    """Homogeneous transform of a rotation of ``angle`` about the local z axis, Exp(angle k)."""
    t = np.eye(4)
    t[:3, :3] = _exp_so3((0.0, 0.0, angle))
    return t


_JOINT_FIXED_TRANSFORMS = tuple(_origin_transform(xyz, rpy) for xyz, rpy in JOINT_ORIGINS)
_TOOL_TRANSFORM = _origin_transform(*TOOL_ORIGIN)


def _check_joints(q: Vector) -> np.ndarray:
    values = np.asarray(q, dtype=float)
    if values.shape != (NUM_JOINTS,):
        raise ValueError(f'expected {NUM_JOINTS} joint angles, got shape {values.shape}')
    return values


def _check_offset(tool_offset_m: Vector) -> np.ndarray:
    offset = np.asarray(tool_offset_m, dtype=float)
    if offset.shape != (3,):
        raise ValueError(f'tool_offset_m must have 3 values, got shape {offset.shape}')
    return offset


def forward_kinematics(
    q: Vector, tool_offset_m: Vector = (0.0, 0.0, 0.0)
) -> np.ndarray:
    """Pose of ``tool_link`` (plus a fixed offset) in ``base_link``.

    Args:
        q: six joint angles in rad (joint_1 to joint_6).
        tool_offset_m: fixed offset in metres, expressed in the ``tool_link`` frame
            (for the future needle).

    Returns:
        4x4 homogeneous matrix; the translation column is in millimetres.

    Raises:
        ValueError: if ``q`` does not have 6 values or ``tool_offset_m`` does not have 3.
    """
    angles = _check_joints(q)
    offset = _check_offset(tool_offset_m)
    pose = np.eye(4)
    for fixed, angle in zip(_JOINT_FIXED_TRANSFORMS, angles, strict=True):
        pose = pose @ fixed @ _rot_z(float(angle))
    pose = pose @ _TOOL_TRANSFORM
    pose = pose @ _origin_transform(offset, (0.0, 0.0, 0.0))
    pose[:3, 3] *= _M_TO_MM
    return pose


def tool_position_mm(
    q: Vector, tool_offset_m: Vector = (0.0, 0.0, 0.0)
) -> np.ndarray:
    """Position (x, y, z) in mm of the tool point in ``base_link``."""
    return forward_kinematics(q, tool_offset_m)[:3, 3].copy()


def tip_error_mm(
    q_target: Vector,
    q_read: Vector,
    tool_offset_m: Vector = (0.0, 0.0, 0.0),
) -> float:
    """Euclidean distance in mm between the tool positions of two joint vectors."""
    diff = tool_position_mm(q_target, tool_offset_m) - tool_position_mm(q_read, tool_offset_m)
    return float(np.linalg.norm(diff))
