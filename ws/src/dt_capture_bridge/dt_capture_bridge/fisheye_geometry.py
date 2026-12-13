"""Equidistant fisheye geometry, dual-fisheye -> ERP stitching, fisheye -> pinhole.

Pure numpy / OpenCV / PyYAML (no rclpy) so it can be unit-tested anywhere.
``cv2`` is only needed by the image-resampling functions and ``yaml`` only by
:meth:`FisheyeIntrinsics.from_yaml`; both are imported lazily.

Camera model (IMPLEMENTATION_PLAN.md Section 2.4) -- OpenCV fisheye /
COLMAP ``OPENCV_FISHEYE`` / Nerfstudio ``OPENCV_FISHEYE``::

    theta   = atan2(sqrt(x^2 + y^2), z)            # angle from the optical axis
    theta_d = theta * (1 + k1 th^2 + k2 th^4 + k3 th^6 + k4 th^8)
    u = fx * theta_d * x / r + cx,  v = fy * theta_d * y / r + cy

with all distortion coefficients zero this is the ideal equidistant model
``r = f * theta``.  Points are in the ROS optical frame (+X right, +Y down,
+Z forward).

Pixel coordinate convention: continuous coordinates whose origin is the
*top-left corner* of the top-left pixel, i.e. pixel ``(i, j)`` has its centre at
``(i + 0.5, j + 0.5)``.  This is the COLMAP / Nerfstudio convention and the one
in which ``cx = width / 2`` is the exact image centre (Section 2.4 uses
``cx = cy = 512.0`` for a 1024 x 1024 image).  Internally we subtract 0.5
before calling ``cv2.remap`` (whose convention puts pixel centres on integers).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, asdict
from functools import lru_cache
from typing import List, Optional, Sequence, Tuple

import numpy as np

from .pose_utils import make_transform

__all__ = [
    "FisheyeIntrinsics",
    "project_equidistant",
    "unproject_equidistant",
    "default_rig_extrinsics",
    "erp_pixel_directions",
    "ERP_GL_FROM_RIG",
    "RIG_FROM_ERP_GL",
    "stitch_dual_fisheye_to_erp",
    "pinhole_intrinsics",
    "pinhole_view_rotation",
    "fisheye_to_pinhole_views",
    "pinhole_view_valid_mask",
    "DEFAULT_PINHOLE_YAW_DEG",
    "DEFAULT_PINHOLE_PITCH_DEG",
]

_HALF_PI_SAFE = 1e-12
#: Tolerance for the image-bounds check: the Section 2.4 fx is rounded to 6
#: decimals, so a ray exactly at the 100 deg cutoff lands ~1e-5 px outside.
_BOUNDS_TOL_PX = 1e-3


# --------------------------------------------------------------------------- #
# Intrinsics
# --------------------------------------------------------------------------- #
@dataclass
class FisheyeIntrinsics:
    """Fisheye intrinsics as specified in ``fisheye_intrinsics.yaml`` (Section 2.4)."""

    model: str = "equidistant"
    width: int = 1024
    height: int = 1024
    fov_deg: float = 200.0
    fx: float = 293.354396
    fy: float = 293.354396
    cx: float = 512.0
    cy: float = 512.0
    distortion_coeffs: Tuple[float, float, float, float] = field(
        default_factory=lambda: (0.0, 0.0, 0.0, 0.0)
    )
    #: Field of view that actually contains image data (<= ``fov_deg``).  ``fov_deg``
    #: is the nominal lens FOV that defines the projection (fx = (w/2) / (fov/2));
    #: Gazebo Harmonic's wideanglecamera ignores ``<cutoff_angle>`` and blacks out
    #: everything beyond 90 deg off-axis, so the usable image circle is smaller than
    #: the nominal one.  ``None`` means "same as ``fov_deg``".  Only validity
    #: (masks, ERP blending) uses this value; the projection itself does not.
    valid_fov_deg: Optional[float] = None

    def __post_init__(self) -> None:
        self.model = str(self.model)
        if self.model.lower() not in ("equidistant", "opencv_fisheye", "fisheye"):
            raise ValueError(f"unsupported fisheye model {self.model!r} (expected 'equidistant')")
        self.width = int(self.width)
        self.height = int(self.height)
        self.fov_deg = float(self.fov_deg)
        self.fx, self.fy = float(self.fx), float(self.fy)
        self.cx, self.cy = float(self.cx), float(self.cy)
        d = [float(v) for v in (self.distortion_coeffs or [])]
        if len(d) > 4:
            raise ValueError(f"expected <= 4 distortion coeffs (k1..k4), got {len(d)}")
        self.distortion_coeffs = tuple(d + [0.0] * (4 - len(d)))
        if self.width <= 0 or self.height <= 0 or self.fx <= 0 or self.fy <= 0:
            raise ValueError("width/height/fx/fy must be positive")
        if not 0.0 < self.fov_deg < 360.0:
            raise ValueError(f"fov_deg must be in (0, 360), got {self.fov_deg}")
        if self.valid_fov_deg is not None:
            self.valid_fov_deg = float(self.valid_fov_deg)
            if not 0.0 < self.valid_fov_deg <= self.fov_deg:
                raise ValueError(
                    f"valid_fov_deg must be in (0, fov_deg={self.fov_deg}], got {self.valid_fov_deg}")

    # -- constructors ------------------------------------------------------ #
    @classmethod
    def default(cls) -> "FisheyeIntrinsics":
        """The Section 2.4 reference values (1024x1024, 200 deg, f = 512 / (100 deg in rad))."""
        return cls()

    @classmethod
    def from_dict(cls, d: dict) -> "FisheyeIntrinsics":
        if "fisheye_camera" in d and isinstance(d["fisheye_camera"], dict):
            d = d["fisheye_camera"]
        known = {k: d[k] for k in (
            "model", "width", "height", "fov_deg", "fx", "fy", "cx", "cy", "distortion_coeffs",
            "valid_fov_deg"
        ) if k in d}
        return cls(**known)

    @classmethod
    def from_yaml(cls, path: str) -> "FisheyeIntrinsics":
        """Load ``fisheye_intrinsics.yaml`` (top-level key ``fisheye_camera``)."""
        import yaml  # lazy

        with open(path, "r", encoding="utf-8") as f:
            data = yaml.safe_load(f)
        if not isinstance(data, dict):
            raise ValueError(f"{path}: not a YAML mapping")
        if "fisheye_camera" not in data:
            raise ValueError(f"{path}: missing top-level key 'fisheye_camera'")
        return cls.from_dict(data["fisheye_camera"])

    # -- helpers ----------------------------------------------------------- #
    def to_dict(self) -> dict:
        d = asdict(self)
        d["distortion_coeffs"] = list(self.distortion_coeffs)
        return d

    @property
    def max_theta_rad(self) -> float:
        """Half of the *usable* field of view in radians (``valid_fov_deg`` if set,
        else the nominal ``fov_deg``): rays beyond this angle carry no image data."""
        fov = self.fov_deg if self.valid_fov_deg is None else self.valid_fov_deg
        return math.radians(fov) / 2.0

    @property
    def K(self) -> np.ndarray:
        return np.array(
            [[self.fx, 0.0, self.cx], [0.0, self.fy, self.cy], [0.0, 0.0, 1.0]],
            dtype=np.float64,
        )

    @property
    def D(self) -> np.ndarray:
        return np.asarray(self.distortion_coeffs, dtype=np.float64)

    def _key(self) -> tuple:
        return (self.width, self.height, self.fov_deg, self.fx, self.fy, self.cx, self.cy,
                tuple(self.distortion_coeffs), self.valid_fov_deg)


# --------------------------------------------------------------------------- #
# Projection / unprojection
# --------------------------------------------------------------------------- #
def _distort_theta(theta: np.ndarray, k: Sequence[float]) -> np.ndarray:
    t2 = theta * theta
    k1, k2, k3, k4 = k
    return theta * (1.0 + t2 * (k1 + t2 * (k2 + t2 * (k3 + t2 * k4))))


def _undistort_theta(theta_d: np.ndarray, k: Sequence[float], iters: int = 20) -> np.ndarray:
    """Invert theta_d = f(theta) with Newton iterations (identity when k == 0)."""
    if not any(k):
        return theta_d.copy()
    k1, k2, k3, k4 = k
    theta = theta_d.copy()
    for _ in range(iters):
        t2 = theta * theta
        f = theta * (1 + t2 * (k1 + t2 * (k2 + t2 * (k3 + t2 * k4)))) - theta_d
        df = 1 + t2 * (3 * k1 + t2 * (5 * k2 + t2 * (7 * k3 + t2 * 9 * k4)))
        step = f / np.where(np.abs(df) < 1e-12, 1e-12, df)
        theta = theta - step
        if np.all(np.abs(step) < 1e-12):
            break
    return theta


def project_equidistant(
    points_xyz: np.ndarray, intr: FisheyeIntrinsics
) -> Tuple[np.ndarray, np.ndarray]:
    """Project optical-frame points / directions into the fisheye image.

    Args:
        points_xyz: (N, 3) points or ray directions in the camera's ROS optical
            frame (+X right, +Y down, +Z forward).  Only the direction matters.
        intr: fisheye intrinsics.

    Returns:
        ``(uv, valid)``: ``uv`` (N, 2) float64 pixel coordinates (top-left-corner
        convention, see module docstring) and ``valid`` (N,) bool, True when the
        point is finite, not at the origin, within the lens cutoff
        (``theta <= fov/2``) and inside ``[0, width] x [0, height]``.
        ``uv`` is still filled (finite where possible) for invalid points.
    """
    P = np.asarray(points_xyz, dtype=np.float64).reshape(-1, 3)
    x, y, z = P[:, 0], P[:, 1], P[:, 2]
    r = np.hypot(x, y)
    theta = np.arctan2(r, z)
    theta_d = _distort_theta(theta, intr.distortion_coeffs)
    with np.errstate(invalid="ignore", divide="ignore"):
        scale = np.where(r > _HALF_PI_SAFE, theta_d / np.maximum(r, _HALF_PI_SAFE), 0.0)
    u = intr.fx * x * scale + intr.cx
    v = intr.fy * y * scale + intr.cy
    uv = np.stack([u, v], axis=1)
    norm = np.sqrt(r * r + z * z)
    valid = (
        np.all(np.isfinite(P), axis=1)
        & (norm > _HALF_PI_SAFE)
        & (theta <= intr.max_theta_rad + 1e-9)
        & (u >= -_BOUNDS_TOL_PX) & (u <= intr.width + _BOUNDS_TOL_PX)
        & (v >= -_BOUNDS_TOL_PX) & (v <= intr.height + _BOUNDS_TOL_PX)
    )
    return uv, valid


def unproject_equidistant(uv: np.ndarray, intr: FisheyeIntrinsics) -> np.ndarray:
    """Pixel coordinates (N, 2) -> unit ray directions (N, 3) in the optical frame.

    Inverse of :func:`project_equidistant` for ``theta`` in ``[0, pi)``; no
    validity masking is applied (pixels outside the image circle map to rays
    beyond the lens cutoff).
    """
    UV = np.asarray(uv, dtype=np.float64).reshape(-1, 2)
    mx = (UV[:, 0] - intr.cx) / intr.fx
    my = (UV[:, 1] - intr.cy) / intr.fy
    theta_d = np.hypot(mx, my)
    theta = _undistort_theta(theta_d, intr.distortion_coeffs)
    s = np.sin(theta)
    with np.errstate(invalid="ignore", divide="ignore"):
        k = np.where(theta_d > _HALF_PI_SAFE, s / np.maximum(theta_d, _HALF_PI_SAFE), 0.0)
    rays = np.stack([mx * k, my * k, np.cos(theta)], axis=1)
    rays /= np.linalg.norm(rays, axis=1, keepdims=True)
    return rays


# --------------------------------------------------------------------------- #
# Rig extrinsics (Section 2.3)
# --------------------------------------------------------------------------- #
_OPTICAL_RPY = (-math.pi / 2.0, 0.0, -math.pi / 2.0)


def default_rig_extrinsics() -> Tuple[np.ndarray, np.ndarray]:
    """``(T_rig_front_optical, T_rig_rear_optical)`` from the Section 2.3 URDF.

    front: cam_rig -> fisheye_front_link xyz (0.03, 0, 0) rpy 0
           -> optical rpy (-pi/2, 0, -pi/2)   => optical +Z = rig +X
    rear : cam_rig -> fisheye_rear_link xyz (-0.03, 0, 0) rpy (0, 0, pi)
           -> optical rpy (-pi/2, 0, -pi/2)   => optical +Z = rig -X
    """
    link_T_opt = make_transform((0.0, 0.0, 0.0), _OPTICAL_RPY)
    T_front = make_transform((0.03, 0.0, 0.0), (0.0, 0.0, 0.0)) @ link_T_opt
    T_rear = make_transform((-0.03, 0.0, 0.0), (0.0, 0.0, math.pi)) @ link_T_opt
    return T_front, T_rear


# --------------------------------------------------------------------------- #
# Equirectangular (ERP)
# --------------------------------------------------------------------------- #
#: Rotation from the OpenGL camera frame used for ERP frames in
#: ``transforms.json`` to the rig frame.  Columns are the OpenGL camera axes in
#: rig coordinates: +X_gl (image right) = -Y_rig, +Y_gl (up) = +Z_rig,
#: +Z_gl (backwards) = -X_rig.  ``T_map_erp_gl = T_map_cam_rig @ [[RIG_FROM_ERP_GL,0],[0,1]]``.
RIG_FROM_ERP_GL = np.array(
    [[0.0, 0.0, -1.0],
     [-1.0, 0.0, 0.0],
     [0.0, 1.0, 0.0]], dtype=np.float64)
ERP_GL_FROM_RIG = RIG_FROM_ERP_GL.T.copy()


def erp_pixel_directions(out_width: int, out_height: int) -> np.ndarray:
    """Unit ray directions (H, W, 3) in the **rig** frame for every ERP pixel centre.

    ERP axis convention (rig frame = ``cam_rig_link``, REP-103: +X forward,
    +Y left, +Z up)::

        lon = atan2(y, x)  in (-pi, pi],  lat = asin(z)  in [-pi/2, pi/2]
        u   = (pi - lon) / (2 pi) * W        (column, pixel-corner convention)
        v   = (pi/2 - lat) / pi * H          (row)

    i.e. the image centre looks along rig +X (forward), the left/right image
    edges look backwards (-X), moving right in the image turns right (towards
    -Y), and the top row is straight up (+Z).  This matches Nerfstudio's
    ``EQUIRECTANGULAR`` camera (image centre = OpenGL -Z, right = +X_gl,
    up = +Y_gl) when the frame's c2w is ``T_map_cam_rig @ RIG_FROM_ERP_GL``.
    """
    u = (np.arange(out_width, dtype=np.float64) + 0.5) / out_width
    v = (np.arange(out_height, dtype=np.float64) + 0.5) / out_height
    lon = math.pi - 2.0 * math.pi * u  # (W,)
    lat = math.pi / 2.0 - math.pi * v  # (H,)
    lon_g, lat_g = np.meshgrid(lon, lat)
    cl = np.cos(lat_g)
    return np.stack([cl * np.cos(lon_g), cl * np.sin(lon_g), np.sin(lat_g)], axis=-1)


def _theta_and_uv(dirs_cam: np.ndarray, intr: FisheyeIntrinsics):
    flat = dirs_cam.reshape(-1, 3)
    uv, valid = project_equidistant(flat, intr)
    theta = np.arctan2(np.hypot(flat[:, 0], flat[:, 1]), flat[:, 2])
    return uv, valid, theta


def _blend_weights(theta_f, valid_f, theta_r, valid_r, max_theta, blend):
    m_f = np.clip(max_theta - theta_f, 0.0, None)
    m_r = np.clip(max_theta - theta_r, 0.0, None)
    both = valid_f & valid_r
    w_f = np.where(valid_f, 1.0, 0.0)
    if blend == "none":
        w_f = np.where(both, (m_f >= m_r).astype(np.float64), w_f)
    else:
        s = m_f / np.maximum(m_f + m_r, 1e-12)
        if blend == "cosine":
            s = 0.5 - 0.5 * np.cos(math.pi * s)
        elif blend != "linear":
            raise ValueError(f"blend must be 'cosine', 'linear' or 'none', got {blend!r}")
        w_f = np.where(both, s, w_f)
    w_r = np.where(valid_r, 1.0 - w_f, 0.0)
    w_f = np.where(valid_f, w_f, 0.0)
    return w_f, w_r


@lru_cache(maxsize=8)
def _erp_maps_cached(intr_key, out_w, out_h, T_front_bytes, T_rear_bytes, blend, depth):
    intr = FisheyeIntrinsics(
        width=intr_key[0], height=intr_key[1], fov_deg=intr_key[2], fx=intr_key[3],
        fy=intr_key[4], cx=intr_key[5], cy=intr_key[6], distortion_coeffs=intr_key[7],
        valid_fov_deg=intr_key[8])
    T_rf = np.frombuffer(T_front_bytes, dtype=np.float64).reshape(4, 4)
    T_rr = np.frombuffer(T_rear_bytes, dtype=np.float64).reshape(4, 4)
    d_rig = erp_pixel_directions(out_w, out_h).reshape(-1, 3)
    out = []
    for T in (T_rf, T_rr):
        R = T[:3, :3]
        if depth is None:
            d_cam = d_rig @ R  # == (R^T d)^T, rotation only (camera at rig origin)
        else:
            p_rig = d_rig * float(depth)
            d_cam = (p_rig - T[:3, 3]) @ R  # R^T (p - t): point on the depth sphere
        uv, valid, theta = _theta_and_uv(d_cam, intr)
        out.append((uv, valid, theta))
    (uv_f, val_f, th_f), (uv_r, val_r, th_r) = out
    w_f, w_r = _blend_weights(th_f, val_f, th_r, val_r, intr.max_theta_rad, blend)

    def _maps(uv):
        mx = (uv[:, 0] - 0.5).reshape(out_h, out_w).astype(np.float32)
        my = (uv[:, 1] - 0.5).reshape(out_h, out_w).astype(np.float32)
        return mx, my

    fx_, fy_ = _maps(uv_f)
    rx_, ry_ = _maps(uv_r)
    return (fx_, fy_, rx_, ry_,
            w_f.reshape(out_h, out_w).astype(np.float32),
            w_r.reshape(out_h, out_w).astype(np.float32))


def _remap(img: np.ndarray, mx: np.ndarray, my: np.ndarray) -> np.ndarray:
    import cv2  # lazy

    return cv2.remap(img, mx, my, interpolation=cv2.INTER_LINEAR,
                     borderMode=cv2.BORDER_CONSTANT, borderValue=0)


def _to_dtype(img_f: np.ndarray, dtype) -> np.ndarray:
    if np.issubdtype(dtype, np.integer):
        info = np.iinfo(dtype)
        return np.clip(np.rint(img_f), info.min, info.max).astype(dtype)
    return img_f.astype(dtype)


def _check_image(img: np.ndarray, intr: FisheyeIntrinsics, name: str) -> None:
    if img is None or img.ndim not in (2, 3):
        raise ValueError(f"{name}: expected an HxW or HxWxC image")
    if img.shape[0] != intr.height or img.shape[1] != intr.width:
        raise ValueError(
            f"{name}: image is {img.shape[1]}x{img.shape[0]}, intrinsics say "
            f"{intr.width}x{intr.height}")


def stitch_dual_fisheye_to_erp(
    front_img: np.ndarray,
    rear_img: np.ndarray,
    intr: FisheyeIntrinsics,
    out_width: int = 2048,
    out_height: int = 1024,
    T_rig_front_optical: Optional[np.ndarray] = None,
    T_rig_rear_optical: Optional[np.ndarray] = None,
    blend: str = "cosine",
    assume_depth_m: Optional[float] = None,
) -> np.ndarray:
    """Stitch front + rear 200 deg fisheye images into a 360x180 ERP panorama.

    The panorama is centred on the rig frame (``cam_rig_link``); see
    :func:`erp_pixel_directions` for the exact axis / pixel convention
    (centre column = rig +X forward, top row = rig +Z up, image-right = rig -Y).

    Args:
        front_img, rear_img: HxW or HxWxC images matching ``intr`` (any dtype).
        intr: shared fisheye intrinsics of both cameras.
        out_width, out_height: ERP size (normally ``out_width == 2 * out_height``).
        T_rig_front_optical, T_rig_rear_optical: 4x4 optical-frame poses in the
            rig frame; default to :func:`default_rig_extrinsics` (Section 2.3).
        blend: ``"cosine"`` (default), ``"linear"`` or ``"none"``.  In the
            overlap band (each lens sees 10 deg past the 90 deg seam) the weight
            of each camera is proportional to its angular margin to its own
            cutoff, then shaped by a raised cosine; ``"none"`` takes the camera
            with the larger margin (hard seam).
        assume_depth_m: if None, the two lens centres (+/-3 cm) are treated as
            coincident with the rig origin (rotation-only mapping).  If given,
            each ERP ray is intersected with a sphere of this radius and that
            point is projected into each camera, which removes the baseline
            parallax for scene points at that depth.

    Returns:
        ERP image of shape (out_height, out_width[, C]) with the input dtype;
        directions seen by neither lens are 0.
    """
    front_img = np.asarray(front_img)
    rear_img = np.asarray(rear_img)
    _check_image(front_img, intr, "front_img")
    _check_image(rear_img, intr, "rear_img")
    if front_img.shape != rear_img.shape:
        raise ValueError("front and rear images must have the same shape")
    T_def_f, T_def_r = default_rig_extrinsics()
    T_f = np.ascontiguousarray(T_def_f if T_rig_front_optical is None else T_rig_front_optical,
                               dtype=np.float64)
    T_r = np.ascontiguousarray(T_def_r if T_rig_rear_optical is None else T_rig_rear_optical,
                               dtype=np.float64)
    if T_f.shape != (4, 4) or T_r.shape != (4, 4):
        raise ValueError("rig extrinsics must be 4x4")
    depth = None if assume_depth_m is None else float(assume_depth_m)
    fx_, fy_, rx_, ry_, w_f, w_r = _erp_maps_cached(
        intr._key(), int(out_width), int(out_height), T_f.tobytes(), T_r.tobytes(),
        str(blend), depth)

    src_f = front_img.astype(np.float32)
    src_r = rear_img.astype(np.float32)
    a = _remap(src_f, fx_, fy_)
    b = _remap(src_r, rx_, ry_)
    if a.ndim == 3:
        out = a * w_f[..., None] + b * w_r[..., None]
    else:
        out = a * w_f + b * w_r
    return _to_dtype(out, front_img.dtype)


# --------------------------------------------------------------------------- #
# Fisheye -> virtual pinhole views
# --------------------------------------------------------------------------- #
#: Default view set: forward, right, left, up, down (degrees, zipped pairwise).
#: 45 deg offsets with a 90 deg pinhole keep every output pixel within the
#: 100 deg lens cutoff of a 200 deg fisheye (max ~90.0 deg at the outer edge
#: centre), so no black borders.
DEFAULT_PINHOLE_YAW_DEG: Tuple[float, ...] = (0.0, 45.0, -45.0, 0.0, 0.0)
DEFAULT_PINHOLE_PITCH_DEG: Tuple[float, ...] = (0.0, 0.0, 0.0, 45.0, -45.0)


def pinhole_intrinsics(out_size: int, fov_deg: float) -> np.ndarray:
    """K (3x3) of a square virtual pinhole with horizontal = vertical FOV ``fov_deg``.

    ``f = (out_size / 2) / tan(fov / 2)``, ``cx = cy = out_size / 2``
    (pixel-corner convention, same as COLMAP / Nerfstudio).
    """
    if not 0.0 < fov_deg < 180.0:
        raise ValueError(f"pinhole fov_deg must be in (0, 180), got {fov_deg}")
    f = (out_size / 2.0) / math.tan(math.radians(fov_deg) / 2.0)
    c = out_size / 2.0
    return np.array([[f, 0.0, c], [0.0, f, c], [0.0, 0.0, 1.0]], dtype=np.float64)


def pinhole_view_rotation(yaw_deg: float, pitch_deg: float) -> np.ndarray:
    """``R_fisheye_from_view``: virtual-view optical axes in the fisheye optical frame.

    ``R = Ry(yaw) @ Rx(pitch)`` in the optical frame (+X right, +Y down,
    +Z forward): positive yaw turns the view to the right (+X), positive pitch
    tilts it up (-Y).  The view keeps the optical convention (no roll), so a
    view c2w pose is ``T_map_fisheye_optical @ [[R, 0], [0, 1]]``.
    """
    y, p = math.radians(yaw_deg), math.radians(pitch_deg)
    Ry = np.array([[math.cos(y), 0.0, math.sin(y)], [0.0, 1.0, 0.0],
                   [-math.sin(y), 0.0, math.cos(y)]])
    Rx = np.array([[1.0, 0.0, 0.0], [0.0, math.cos(p), -math.sin(p)],
                   [0.0, math.sin(p), math.cos(p)]])
    return Ry @ Rx


def _broadcast_views(yaw_deg, pitch_deg) -> List[Tuple[float, float]]:
    yaws = [float(v) for v in np.atleast_1d(yaw_deg)]
    pitches = [float(v) for v in np.atleast_1d(pitch_deg)]
    if len(yaws) == 1 and len(pitches) > 1:
        yaws = yaws * len(pitches)
    if len(pitches) == 1 and len(yaws) > 1:
        pitches = pitches * len(yaws)
    if len(yaws) != len(pitches):
        raise ValueError(
            f"yaw_deg ({len(yaws)}) and pitch_deg ({len(pitches)}) must have equal length")
    return list(zip(yaws, pitches))


@lru_cache(maxsize=32)
def _pinhole_maps_cached(intr_key, out_size, fov_deg, yaw, pitch):
    intr = FisheyeIntrinsics(
        width=intr_key[0], height=intr_key[1], fov_deg=intr_key[2], fx=intr_key[3],
        fy=intr_key[4], cx=intr_key[5], cy=intr_key[6], distortion_coeffs=intr_key[7],
        valid_fov_deg=intr_key[8])
    K = pinhole_intrinsics(out_size, fov_deg)
    R = pinhole_view_rotation(yaw, pitch)
    c = (np.arange(out_size, dtype=np.float64) + 0.5)
    uu, vv = np.meshgrid(c, c)
    rays = np.stack([(uu - K[0, 2]) / K[0, 0], (vv - K[1, 2]) / K[1, 1],
                     np.ones_like(uu)], axis=-1).reshape(-1, 3)
    rays_f = rays @ R.T  # R @ ray for each row
    uv, valid = project_equidistant(rays_f, intr)
    mx = (uv[:, 0] - 0.5).reshape(out_size, out_size).astype(np.float32)
    my = (uv[:, 1] - 0.5).reshape(out_size, out_size).astype(np.float32)
    mask = valid.reshape(out_size, out_size)
    return mx, my, mask, K, R


def pinhole_view_valid_mask(
    intr: FisheyeIntrinsics, out_size: int, fov_deg: float, yaw_deg: float, pitch_deg: float
) -> Tuple[np.ndarray, np.ndarray]:
    """``(valid (out_size, out_size) bool, K)`` for one virtual view: True where the
    view's ray falls inside the fisheye lens cutoff / image."""
    _, _, mask, K, _ = _pinhole_maps_cached(
        intr._key(), int(out_size), float(fov_deg), float(yaw_deg), float(pitch_deg))
    return mask.copy(), K.copy()


def fisheye_to_pinhole_views(
    img: np.ndarray,
    intr: FisheyeIntrinsics,
    out_size: int = 512,
    fov_deg: float = 90.0,
    yaw_deg: Sequence[float] = DEFAULT_PINHOLE_YAW_DEG,
    pitch_deg: Sequence[float] = DEFAULT_PINHOLE_PITCH_DEG,
) -> List[Tuple[np.ndarray, np.ndarray, np.ndarray]]:
    """Resample an equidistant fisheye image into virtual pinhole views.

    ``yaw_deg`` / ``pitch_deg`` are zipped pairwise (a length-1 sequence or a
    scalar is broadcast); see :func:`pinhole_view_rotation` for the sign
    convention.  Pixels whose ray falls outside the lens cutoff are 0.

    Returns:
        list of ``(image, K (3, 3), R_fisheye_from_view (3, 3))`` per view;
        ``image`` has shape (out_size, out_size[, C]) and the input dtype.
    """
    img = np.asarray(img)
    _check_image(img, intr, "img")
    out = []
    src = img.astype(np.float32)
    for yaw, pitch in _broadcast_views(yaw_deg, pitch_deg):
        mx, my, mask, K, R = _pinhole_maps_cached(
            intr._key(), int(out_size), float(fov_deg), yaw, pitch)
        view = _remap(src, mx, my)
        if view.ndim == 3:
            view = view * mask[..., None]
        else:
            view = view * mask
        out.append((_to_dtype(view, img.dtype), K.copy(), R.copy()))
    return out
