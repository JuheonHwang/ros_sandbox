"""SE(3) / quaternion / camera-convention utilities for the DT scanner.

Pure numpy (no rclpy, no scipy) so every function can be unit-tested anywhere.

Conventions (IMPLEMENTATION_PLAN.md Section 2.5):
    ``T_a_b`` is a 4x4 homogeneous transform that maps points expressed in
    frame ``b`` into frame ``a`` (``p_a = T_a_b @ p_b``).  ``T_map_X`` is
    therefore the camera-to-world (c2w) pose of frame ``X`` in ``map``.

Camera axis conventions:
    * ROS optical / OpenCV / COLMAP : +X right, +Y down, +Z forward.
    * OpenGL / Nerfstudio / Blender  : +X right, +Y up,   -Z forward.

Quaternion conventions:
    * ROS ``geometry_msgs/Quaternion`` : (x, y, z, w)
    * COLMAP ``qvec``                  : (w, x, y, z), we return qw >= 0.
"""

from __future__ import annotations

import math
from typing import Optional, Sequence, Tuple

import numpy as np

__all__ = [
    "OPENCV_TO_OPENGL",
    "quaternion_xyzw_to_matrix",
    "quaternion_wxyz_to_matrix",
    "matrix_to_quaternion_wxyz",
    "rpy_to_matrix",
    "make_transform",
    "invert_se3",
    "transform_stamped_to_matrix",
    "matrix_to_transform_dict",
    "rotation_angle_deg",
    "compute_pose_delta",
    "should_capture",
    "validate_se3",
    "orthonormalize_rotation",
    "ros_optical_c2w_to_colmap_w2c",
    "colmap_w2c_to_c2w",
    "ros_optical_c2w_to_opengl_c2w",
    "opengl_c2w_to_ros_optical_c2w",
    "as_matrix4",
]

#: Right-multiplying a c2w pose by this flips the camera's Y and Z axes,
#: converting OpenCV/ROS-optical camera axes into OpenGL camera axes (and back:
#: it is its own inverse).
OPENCV_TO_OPENGL = np.diag([1.0, -1.0, -1.0, 1.0])

_THRESH_EPS = 1e-9


# --------------------------------------------------------------------------- #
# Quaternions / rotations
# --------------------------------------------------------------------------- #
def quaternion_xyzw_to_matrix(q: Sequence[float]) -> np.ndarray:
    """ROS-order quaternion (x, y, z, w) -> 3x3 rotation matrix.

    The quaternion is normalised first; a zero quaternion raises ValueError.
    """
    x, y, z, w = (float(v) for v in q)
    return quaternion_wxyz_to_matrix((w, x, y, z))


def quaternion_wxyz_to_matrix(q: Sequence[float]) -> np.ndarray:
    """Hamilton quaternion (w, x, y, z) -> 3x3 rotation matrix."""
    w, x, y, z = (float(v) for v in q)
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n < 1e-12 or not math.isfinite(n):
        raise ValueError(f"invalid quaternion {q!r}")
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def matrix_to_quaternion_wxyz(R: np.ndarray) -> np.ndarray:
    """3x3 rotation matrix -> unit quaternion (w, x, y, z) with w >= 0.

    Uses Shepperd's method (numerically stable for every rotation, including
    180 deg).  The input is assumed to be (close to) orthonormal.
    """
    R = np.asarray(R, dtype=np.float64)
    if R.shape != (3, 3):
        raise ValueError(f"expected 3x3 rotation, got {R.shape}")
    m00, m01, m02 = R[0]
    m10, m11, m12 = R[1]
    m20, m21, m22 = R[2]
    tr = m00 + m11 + m22
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0  # s = 4 w
        w = 0.25 * s
        x = (m21 - m12) / s
        y = (m02 - m20) / s
        z = (m10 - m01) / s
    elif m00 > m11 and m00 > m22:
        s = math.sqrt(1.0 + m00 - m11 - m22) * 2.0  # s = 4 x
        w = (m21 - m12) / s
        x = 0.25 * s
        y = (m01 + m10) / s
        z = (m02 + m20) / s
    elif m11 > m22:
        s = math.sqrt(1.0 + m11 - m00 - m22) * 2.0  # s = 4 y
        w = (m02 - m20) / s
        x = (m01 + m10) / s
        y = 0.25 * s
        z = (m12 + m21) / s
    else:
        s = math.sqrt(1.0 + m22 - m00 - m11) * 2.0  # s = 4 z
        w = (m10 - m01) / s
        x = (m02 + m20) / s
        y = (m12 + m21) / s
        z = 0.25 * s
    q = np.array([w, x, y, z], dtype=np.float64)
    q /= np.linalg.norm(q)
    if q[0] < 0.0:
        q = -q
    return q


def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """URDF fixed-axis roll/pitch/yaw -> rotation ``Rz(yaw) @ Ry(pitch) @ Rx(roll)``."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]], dtype=np.float64)
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]], dtype=np.float64)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]], dtype=np.float64)
    return Rz @ Ry @ Rx


def make_transform(
    xyz: Sequence[float] = (0.0, 0.0, 0.0),
    rpy: Optional[Sequence[float]] = None,
    R: Optional[np.ndarray] = None,
) -> np.ndarray:
    """Build a 4x4 transform from a translation and either URDF rpy or a 3x3 R."""
    T = np.eye(4, dtype=np.float64)
    if R is not None:
        T[:3, :3] = np.asarray(R, dtype=np.float64)
    elif rpy is not None:
        T[:3, :3] = rpy_to_matrix(*rpy)
    T[:3, 3] = np.asarray(xyz, dtype=np.float64).reshape(3)
    return T


def as_matrix4(T) -> np.ndarray:
    """Coerce a nested list / array into a float64 (4, 4) array (raises on bad shape)."""
    M = np.asarray(T, dtype=np.float64)
    if M.shape != (4, 4):
        raise ValueError(f"expected a 4x4 matrix, got shape {M.shape}")
    return M


def invert_se3(T: np.ndarray) -> np.ndarray:
    """Closed-form inverse of a rigid transform: [R t; 0 1]^-1 = [R^T -R^T t; 0 1]."""
    T = as_matrix4(T)
    R = T[:3, :3]
    t = T[:3, 3]
    Ti = np.eye(4, dtype=np.float64)
    Ti[:3, :3] = R.T
    Ti[:3, 3] = -R.T @ t
    return Ti


def orthonormalize_rotation(R: np.ndarray) -> np.ndarray:
    """Project a near-rotation onto SO(3) (SVD, det fixed to +1)."""
    U, _, Vt = np.linalg.svd(np.asarray(R, dtype=np.float64))
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(U @ Vt)) or 1.0])
    return U @ D @ Vt


# --------------------------------------------------------------------------- #
# ROS message helpers (duck-typed: no rclpy/geometry_msgs import required)
# --------------------------------------------------------------------------- #
def transform_stamped_to_matrix(tf_msg) -> np.ndarray:
    """``geometry_msgs/TransformStamped`` (or ``Transform``) -> 4x4 float64.

    The result is ``T_{header.frame_id}_{child_frame_id}``: it maps points from
    the child frame into the parent frame.  For ``tf2_ros.Buffer.lookup_transform(
    target, source, t)`` this is ``T_target_source``.

    Accepts any object exposing ``.transform.translation.{x,y,z}`` and
    ``.transform.rotation.{x,y,z,w}`` (or those attributes directly), and also
    plain dicts with the same nesting, which keeps it testable without ROS.
    """

    def _get(obj, name):
        return obj[name] if isinstance(obj, dict) else getattr(obj, name)

    tr = tf_msg
    try:
        tr = _get(tf_msg, "transform")
    except (AttributeError, KeyError, TypeError):
        pass
    t = _get(tr, "translation")
    q = _get(tr, "rotation")
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = quaternion_xyzw_to_matrix(
        (_get(q, "x"), _get(q, "y"), _get(q, "z"), _get(q, "w"))
    )
    T[:3, 3] = [float(_get(t, "x")), float(_get(t, "y")), float(_get(t, "z"))]
    return T


def matrix_to_transform_dict(T: np.ndarray) -> dict:
    """4x4 -> {'translation': {x,y,z}, 'rotation': {x,y,z,w}} (ROS ordering)."""
    T = as_matrix4(T)
    w, x, y, z = matrix_to_quaternion_wxyz(T[:3, :3])
    return {
        "translation": {"x": float(T[0, 3]), "y": float(T[1, 3]), "z": float(T[2, 3])},
        "rotation": {"x": float(x), "y": float(y), "z": float(z), "w": float(w)},
    }


# --------------------------------------------------------------------------- #
# Motion metrics / keyframe policy
# --------------------------------------------------------------------------- #
def rotation_angle_deg(R: np.ndarray) -> float:
    """Geodesic angle of a rotation matrix in degrees: arccos((tr(R) - 1) / 2)."""
    R = np.asarray(R, dtype=np.float64)
    c = (float(np.trace(R)) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def compute_pose_delta(T_prev: np.ndarray, T_curr: np.ndarray) -> Tuple[float, float]:
    """Translation distance (m) and geodesic rotation angle (deg) between poses.

    ``delta_translation = ||t_curr - t_prev||`` (Euclidean, in the common
    parent frame) and ``delta_rotation = angle(R_prev^T R_curr)``.
    """
    A = as_matrix4(T_prev)
    B = as_matrix4(T_curr)
    dt = float(np.linalg.norm(B[:3, 3] - A[:3, 3]))
    R_rel = A[:3, :3].T @ B[:3, :3]
    return dt, rotation_angle_deg(R_rel)


def should_capture(
    T_prev: Optional[np.ndarray],
    T_curr: np.ndarray,
    min_translation_m: float = 0.3,
    min_rotation_deg: float = 15.0,
) -> Tuple[bool, float, float]:
    """Keyframe motion filter.

    Returns ``(capture, delta_translation_m, delta_rotation_deg)``.
    ``T_prev is None`` (first frame) -> ``(True, 0.0, 0.0)``.  Thresholds are
    inclusive: capture when ``dt >= min_translation_m`` or ``dr >= min_rotation_deg``
    (compared with a 1e-9 tolerance so exact-threshold motions are captured).
    """
    if T_prev is None:
        return True, 0.0, 0.0
    dt, dr = compute_pose_delta(T_prev, T_curr)
    # _THRESH_EPS keeps "exactly at threshold" inclusive despite float round-off
    # (e.g. a 15 deg rotation evaluating to 14.999999999999998 deg).
    capture = (dt >= min_translation_m - _THRESH_EPS) or (dr >= min_rotation_deg - _THRESH_EPS)
    return capture, dt, dr


def validate_se3(T, atol: float = 1e-5) -> bool:
    """True iff ``T`` is a finite 4x4 rigid transform.

    Checks: shape (4, 4), all finite, bottom row == [0, 0, 0, 1],
    ``||R^T R - I||_max <= atol`` and ``|det(R) - 1| <= atol``.
    """
    try:
        M = np.asarray(T, dtype=np.float64)
    except (TypeError, ValueError):
        return False
    if M.shape != (4, 4) or not np.all(np.isfinite(M)):
        return False
    if not np.allclose(M[3], [0.0, 0.0, 0.0, 1.0], atol=atol, rtol=0.0):
        return False
    R = M[:3, :3]
    if np.max(np.abs(R.T @ R - np.eye(3))) > atol:
        return False
    return abs(float(np.linalg.det(R)) - 1.0) <= atol


# --------------------------------------------------------------------------- #
# Camera convention conversions
# --------------------------------------------------------------------------- #
def ros_optical_c2w_to_colmap_w2c(T_map_opt: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """ROS optical c2w pose -> COLMAP world-to-camera ``(qvec, tvec)``.

    ROS optical and COLMAP share camera axes (+X right, +Y down, +Z forward),
    so this is a plain inversion: ``T_opt_map = inv(T_map_opt)``,
    ``qvec = quat(R_opt_map)`` as (qw, qx, qy, qz) with qw >= 0 and
    ``tvec = t_opt_map = -R^T C`` (C = camera centre in map).
    """
    T_opt_map = invert_se3(T_map_opt)
    qvec = matrix_to_quaternion_wxyz(T_opt_map[:3, :3])
    tvec = T_opt_map[:3, 3].copy()
    return qvec, tvec


def colmap_w2c_to_c2w(qvec: Sequence[float], tvec: Sequence[float]) -> np.ndarray:
    """COLMAP (qvec[w,x,y,z], tvec) -> 4x4 c2w in the OpenCV camera convention."""
    T_w2c = np.eye(4, dtype=np.float64)
    T_w2c[:3, :3] = quaternion_wxyz_to_matrix(qvec)
    T_w2c[:3, 3] = np.asarray(tvec, dtype=np.float64).reshape(3)
    return invert_se3(T_w2c)


def ros_optical_c2w_to_opengl_c2w(T_map_opt: np.ndarray) -> np.ndarray:
    """ROS/OpenCV optical c2w -> OpenGL/Nerfstudio c2w: ``T @ diag(1, -1, -1, 1)``.

    The world frame (map, +Z up) is unchanged; only the camera's Y/Z axes flip.
    """
    return as_matrix4(T_map_opt) @ OPENCV_TO_OPENGL


def opengl_c2w_to_ros_optical_c2w(T_gl: np.ndarray) -> np.ndarray:
    """Inverse of :func:`ros_optical_c2w_to_opengl_c2w` (the flip is involutive)."""
    return as_matrix4(T_gl) @ OPENCV_TO_OPENGL
