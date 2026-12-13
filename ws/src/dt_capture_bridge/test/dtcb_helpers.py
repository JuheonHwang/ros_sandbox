"""dt_capture_bridge 테스트 공용 헬퍼 (conftest.py 가 sys.path 를 잡은 뒤 import 된다).

- 설치본이 아니라 **소스 트리**의 모듈을 테스트하도록 패키지 루트를 sys.path 맨 앞에 넣는다.
  (`colcon test` 와 `pytest ws/src/dt_capture_bridge/test` 둘 다 같은 코드를 보게 된다)
- 합성 세션(Section 2.5 레이아웃)을 만드는 `write_session` 을 제공한다.

여기 있는 기하 상수는 구현(`fisheye_geometry.default_rig_extrinsics` 등)을 부르지 않고
IMPLEMENTATION_PLAN.md Section 2.3 의 숫자에서 직접 적은 것이다. 구현과 같은 코드로 기대값을
만들면 구현이 틀려도 테스트가 통과하기 때문이다.
"""

import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest

PKG_ROOT = Path(__file__).resolve().parents[1]
SRC_ROOT = PKG_ROOT.parent          # ws/src
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))


# --- Section 2.3: cam_rig_link 기준 광학 프레임 (열 = 광학 x(우), y(하), z(전방) 축) ---
# front: 전방 = rig +X, 우 = rig -Y, 하 = rig -Z
R_RIG_FRONT_OPTICAL = np.array([[0.0, 0.0, 1.0],
                                [-1.0, 0.0, 0.0],
                                [0.0, -1.0, 0.0]])
# rear (yaw = pi): 전방 = rig -X, 우 = rig +Y, 하 = rig -Z
R_RIG_REAR_OPTICAL = np.array([[0.0, 0.0, -1.0],
                               [1.0, 0.0, 0.0],
                               [0.0, -1.0, 0.0]])
T_RIG_FRONT_XYZ = (0.03, 0.0, 0.0)
T_RIG_REAR_XYZ = (-0.03, 0.0, 0.0)
# base_footprint -> base_link 0.075, base_link -> cam_rig_link 0.28
CAM_RIG_HEIGHT = 0.075 + 0.28

# --- Section 2.4 ---
SPEC_INTRINSICS = {
    "model": "equidistant",
    "width": 1024,
    "height": 1024,
    "fov_deg": 200.0,
    "fx": 293.354396,
    "fy": 293.354396,
    "cx": 512.0,
    "cy": 512.0,
    "distortion_coeffs": [0.0, 0.0, 0.0, 0.0],
}


def se3(R=None, t=(0.0, 0.0, 0.0)):
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    T[:3, 3] = t
    return T


def rot_z(deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rot_y(deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def rot_x(deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def rot_axis_angle(axis, deg):
    """Rodrigues 공식 (구현의 쿼터니언 경로와 독립)."""
    k = np.asarray(axis, dtype=float)
    k = k / np.linalg.norm(k)
    a = math.radians(deg)
    K = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    return np.eye(3) + math.sin(a) * K + (1.0 - math.cos(a)) * (K @ K)


def random_rotation(rng):
    """균등 분포에 가까운 임의 회전 (QR 분해, det = +1)."""
    Q, R = np.linalg.qr(rng.normal(size=(3, 3)))
    Q = Q * np.sign(np.diag(R))
    if np.linalg.det(Q) < 0:
        Q[:, 0] = -Q[:, 0]
    return Q


def rig_poses(x, y, yaw_deg, z=CAM_RIG_HEIGHT):
    """로봇이 (x, y) 에서 yaw 를 향할 때의 (T_map_cam_rig, T_map_front_optical, T_map_rear_optical)."""
    T_rig = se3(rot_z(yaw_deg), (x, y, z))
    T_front = T_rig @ se3(R_RIG_FRONT_OPTICAL, T_RIG_FRONT_XYZ)
    T_rear = T_rig @ se3(R_RIG_REAR_OPTICAL, T_RIG_REAR_XYZ)
    return T_rig, T_front, T_rear


def small_intrinsics_dict(size=128, fov_deg=200.0):
    """Section 2.4 와 같은 모델(equidistant, 200 deg)을 작은 해상도로 줄인 것 (테스트 속도용)."""
    f = (size / 2.0) / math.radians(fov_deg / 2.0)
    return {"model": "equidistant", "width": size, "height": size, "fov_deg": fov_deg,
            "fx": f, "fy": f, "cx": size / 2.0, "cy": size / 2.0,
            "distortion_coeffs": [0.0, 0.0, 0.0, 0.0]}


def textured_image(size, seed):
    """단색이 아닌 합성 영상 (BGR uint8): 그라데이션 + 격자 + 약한 잡음."""
    rng = np.random.default_rng(seed)
    yy, xx = np.mgrid[0:size, 0:size]
    img = np.zeros((size, size, 3), dtype=np.float64)
    img[..., 0] = 40 + 180 * xx / size
    img[..., 1] = 40 + 180 * yy / size
    img[..., 2] = 60 + 120 * (((xx // 16) + (yy // 16) + seed) % 2)
    img += rng.normal(0.0, 3.0, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)


# 방 안을 도는 궤적: (x, y, yaw_deg). 이웃한 점끼리 0.3 m 이상 또는 15 deg 이상 떨어져 있다.
DEFAULT_TRAJECTORY = (
    (0.0, -3.0, 0.0),
    (0.4, -3.0, 0.0),
    (0.8, -2.9, 20.0),
    (1.1, -2.6, 55.0),
    (1.1, -2.6, 100.0),
    (0.9, -2.2, 135.0),
)


def write_session(session_dir, *, size=128, trajectory=DEFAULT_TRAJECTORY, intrinsics=None,
                  write_meta=True):
    """Section 2.5 레이아웃의 합성 세션을 만든다. 반환: 키프레임 dict 목록 (행렬은 ndarray)."""
    cv2 = pytest.importorskip("cv2")
    session_dir = Path(session_dir)
    (session_dir / "images").mkdir(parents=True, exist_ok=True)
    intr = dict(intrinsics or small_intrinsics_dict(size))
    keyframes = []
    prev = None
    lines = []
    for i, (x, y, yaw) in enumerate(trajectory):
        T_rig, T_front, T_rear = rig_poses(x, y, yaw)
        front_rel = f"images/{i:06d}_front.png"
        rear_rel = f"images/{i:06d}_rear.png"
        assert cv2.imwrite(str(session_dir / front_rel), textured_image(intr["width"], 2 * i))
        assert cv2.imwrite(str(session_dir / rear_rel), textured_image(intr["width"], 2 * i + 1))
        if prev is None:
            d_t, d_r = 0.0, 0.0
        else:
            d_t = float(np.linalg.norm(T_rig[:3, 3] - prev[:3, 3]))
            R_rel = prev[:3, :3].T @ T_rig[:3, :3]
            d_r = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R_rel) - 1.0) / 2.0))))
        prev = T_rig
        kf = {
            "index": i,
            "stamp_sec": 10.0 + 1.5 * i,
            "front_image": front_rel,
            "rear_image": rear_rel,
            "T_map_cam_rig": T_rig,
            "T_map_front_optical": T_front,
            "T_map_rear_optical": T_rear,
            "delta_translation_m": d_t,
            "delta_rotation_deg": d_r,
        }
        keyframes.append(kf)
        lines.append(json.dumps({k: (v.tolist() if hasattr(v, "tolist") else v)
                                 for k, v in kf.items()}))
    (session_dir / "keyframes.jsonl").write_text("\n".join(lines) + "\n", encoding="utf-8")
    if write_meta:
        meta = {
            "schema_version": 1,
            "status": "finalized",
            "session_dir": str(session_dir),
            "num_keyframes": len(keyframes),
            "keyframes_file": "keyframes.jsonl",
            "images_dir": "images",
            "intrinsics_path": None,
            "intrinsics": intr,
            "frames": {
                "map_frame": "map",
                "cam_rig_frame": "cam_rig_link",
                "front_optical_frame": "fisheye_front_optical_frame",
                "rear_optical_frame": "fisheye_rear_optical_frame",
            },
            "parameters": {"min_translation_m": 0.3, "min_rotation_deg": 15.0},
        }
        (session_dir / "session_meta.json").write_text(json.dumps(meta, indent=2),
                                                       encoding="utf-8")
    return keyframes
