"""pose_utils: SE(3) 거리/회전각, ROS optical <-> COLMAP w2c <-> OpenGL c2w 변환.

기대값은 구현과 다른 경로(Rodrigues 공식, 축을 직접 적은 행렬, 가능하면 scipy)로 만든다.
"""

import math
from types import SimpleNamespace

import numpy as np
import pytest

from dt_capture_bridge import pose_utils as pu
from dtcb_helpers import (R_RIG_FRONT_OPTICAL, R_RIG_REAR_OPTICAL, random_rotation,
                          rig_poses, rot_axis_angle, rot_x, rot_y, rot_z, se3)


@pytest.fixture
def rng():
    return np.random.default_rng(20261213)


def _quat_wxyz_to_R(q):
    """교과서 공식을 그대로 옮긴 독립 구현 (Hamilton, w x y z)."""
    w, x, y, z = q
    return np.array([
        [w * w + x * x - y * y - z * z, 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), w * w - x * x + y * y - z * z, 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), w * w - x * x - y * y + z * z],
    ])


# --------------------------------------------------------------------------- #
# 기본 빌딩 블록
# --------------------------------------------------------------------------- #
def test_rpy_is_urdf_fixed_axis_convention():
    # URDF rpy = 고정축 X(roll) -> Y(pitch) -> Z(yaw) == Rz @ Ry @ Rx
    r, p, y = 0.3, -0.7, 1.9
    expected = rot_z(math.degrees(y)) @ rot_y(math.degrees(p)) @ rot_x(math.degrees(r))
    assert np.allclose(pu.rpy_to_matrix(r, p, y), expected, atol=1e-12)


def test_optical_frame_rpy_gives_z_forward_x_right_y_down():
    # Section 2.3: *_optical_frame rpy = (-pi/2, 0, -pi/2).
    # 링크 좌표(+X 전방, +Y 좌, +Z 상)에서 광학 z=+X(전방), x=-Y(우), y=-Z(하)
    R = pu.rpy_to_matrix(-math.pi / 2, 0.0, -math.pi / 2)
    assert np.allclose(R, R_RIG_FRONT_OPTICAL, atol=1e-12)
    # 후면: 링크가 yaw = pi 로 돌아가 있다
    R_rear = pu.rpy_to_matrix(0.0, 0.0, math.pi) @ R
    assert np.allclose(R_rear, R_RIG_REAR_OPTICAL, atol=1e-12)


def test_make_transform_and_invert(rng):
    for _ in range(20):
        R = random_rotation(rng)
        t = rng.uniform(-5, 5, 3)
        T = pu.make_transform(t, R=R)
        assert np.allclose(T, se3(R, t))
        Ti = pu.invert_se3(T)
        assert np.allclose(T @ Ti, np.eye(4), atol=1e-12)
        assert np.allclose(Ti @ T, np.eye(4), atol=1e-12)
    T = pu.make_transform((1, 2, 3), rpy=(0, 0, math.pi / 2))
    assert np.allclose(T @ [1, 0, 0, 1], [1, 3, 3, 1], atol=1e-12)


def test_quaternion_roundtrip_and_sign(rng):
    for _ in range(200):
        R = random_rotation(rng)
        q = pu.matrix_to_quaternion_wxyz(R)
        assert q.shape == (4,)
        assert abs(np.linalg.norm(q) - 1.0) < 1e-12
        assert q[0] >= 0.0
        assert np.allclose(_quat_wxyz_to_R(q), R, atol=1e-10)
        assert np.allclose(pu.quaternion_wxyz_to_matrix(q), R, atol=1e-10)
        assert np.allclose(pu.quaternion_xyzw_to_matrix([q[1], q[2], q[3], q[0]]), R, atol=1e-10)


@pytest.mark.parametrize("axis", [(1, 0, 0), (0, 1, 0), (0, 0, 1), (1, 1, 0), (1, -2, 3)])
def test_quaternion_at_180_degrees(axis):
    # trace = -1 인 경우 (Shepperd 분기) — 후면 카메라가 정확히 이 근처다
    R = rot_axis_angle(axis, 180.0)
    q = pu.matrix_to_quaternion_wxyz(R)
    assert abs(q[0]) < 1e-9
    assert np.allclose(_quat_wxyz_to_R(q), R, atol=1e-9)


def test_quaternion_rejects_zero():
    with pytest.raises(ValueError):
        pu.quaternion_wxyz_to_matrix((0, 0, 0, 0))
    with pytest.raises(ValueError):
        pu.matrix_to_quaternion_wxyz(np.eye(4))


def test_quaternion_matches_scipy(rng):
    Rotation = pytest.importorskip("scipy.spatial.transform").Rotation
    for _ in range(50):
        R = random_rotation(rng)
        x, y, z, w = Rotation.from_matrix(R).as_quat()  # scipy: (x, y, z, w)
        q_ref = np.array([w, x, y, z])
        if q_ref[0] < 0:
            q_ref = -q_ref
        q = pu.matrix_to_quaternion_wxyz(R)
        assert np.allclose(q, q_ref, atol=1e-9) or np.allclose(q, -q_ref, atol=1e-9)


# --------------------------------------------------------------------------- #
# transform_stamped_to_matrix
# --------------------------------------------------------------------------- #
def _fake_tf(t, q_xyzw):
    return SimpleNamespace(transform=SimpleNamespace(
        translation=SimpleNamespace(x=t[0], y=t[1], z=t[2]),
        rotation=SimpleNamespace(x=q_xyzw[0], y=q_xyzw[1], z=q_xyzw[2], w=q_xyzw[3])))


def test_transform_stamped_to_matrix_duck_typed():
    # yaw 90 deg: q = (0, 0, sin45, cos45) in ROS (x, y, z, w) 순서
    s = math.sqrt(0.5)
    T = pu.transform_stamped_to_matrix(_fake_tf((1.0, 2.0, 3.0), (0.0, 0.0, s, s)))
    assert T.shape == (4, 4) and T.dtype == np.float64
    assert np.allclose(T, se3(rot_z(90.0), (1.0, 2.0, 3.0)), atol=1e-12)
    # 자식 프레임의 +X 축은 부모에서 +Y 를 향한다 (child -> parent 변환)
    assert np.allclose(T[:3, :3] @ [1, 0, 0], [0, 1, 0], atol=1e-12)


def test_transform_stamped_to_matrix_accepts_dict_and_bare_transform():
    s = math.sqrt(0.5)
    d = {"transform": {"translation": {"x": 1, "y": 2, "z": 3},
                       "rotation": {"x": 0, "y": 0, "z": s, "w": s}}}
    expected = se3(rot_z(90.0), (1, 2, 3))
    assert np.allclose(pu.transform_stamped_to_matrix(d), expected, atol=1e-12)
    assert np.allclose(pu.transform_stamped_to_matrix(d["transform"]), expected, atol=1e-12)


def test_transform_stamped_to_matrix_real_message(rng):
    geometry_msgs = pytest.importorskip("geometry_msgs.msg")
    R = random_rotation(rng)
    w, x, y, z = pu.matrix_to_quaternion_wxyz(R)
    msg = geometry_msgs.TransformStamped()
    msg.header.frame_id = "map"
    msg.child_frame_id = "cam_rig_link"
    msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = \
        0.5, -1.5, 0.355
    msg.transform.rotation.x, msg.transform.rotation.y = float(x), float(y)
    msg.transform.rotation.z, msg.transform.rotation.w = float(z), float(w)
    T = pu.transform_stamped_to_matrix(msg)
    assert np.allclose(T, se3(R, (0.5, -1.5, 0.355)), atol=1e-9)
    assert pu.validate_se3(T)


def test_matrix_to_transform_dict_roundtrip(rng):
    T = se3(random_rotation(rng), (0.1, 0.2, 0.3))
    assert np.allclose(pu.transform_stamped_to_matrix(pu.matrix_to_transform_dict(T)), T,
                       atol=1e-10)


# --------------------------------------------------------------------------- #
# compute_pose_delta
# --------------------------------------------------------------------------- #
def test_pose_delta_identity_is_zero(rng):
    T = se3(random_rotation(rng), rng.uniform(-3, 3, 3))
    dt, dr = pu.compute_pose_delta(T, T)
    assert dt == 0.0
    assert dr < 1e-5


@pytest.mark.parametrize("angle", [0.5, 5.0, 14.9, 15.0, 45.0, 90.0, 135.0, 179.0, 180.0])
@pytest.mark.parametrize("axis", [(0, 0, 1), (0, 1, 0), (1, 0, 0), (1, 2, -3)])
def test_pose_delta_rotation_angle_is_geodesic(angle, axis, rng):
    R0 = random_rotation(rng)
    t0 = rng.uniform(-3, 3, 3)
    d = np.array([0.3, -0.4, 1.2])  # |d| = 1.3
    A = se3(R0, t0)
    B = se3(R0 @ rot_axis_angle(axis, angle), t0 + d)
    dt, dr = pu.compute_pose_delta(A, B)
    assert dt == pytest.approx(1.3, abs=1e-12)
    assert dr == pytest.approx(angle, abs=1e-5)
    # 대칭이고, 공통 좌표계를 바꿔도(왼쪽에 같은 변환을 곱해도) 불변
    dt2, dr2 = pu.compute_pose_delta(B, A)
    assert (dt2, dr2) == (pytest.approx(dt, abs=1e-12), pytest.approx(dr, abs=1e-6))
    G = se3(random_rotation(rng), rng.uniform(-3, 3, 3))
    dt3, dr3 = pu.compute_pose_delta(G @ A, G @ B)
    assert dt3 == pytest.approx(dt, abs=1e-9)
    assert dr3 == pytest.approx(dr, abs=1e-5)


def test_pose_delta_angle_never_exceeds_180():
    _, dr = pu.compute_pose_delta(np.eye(4), se3(rot_z(270.0)))
    assert dr == pytest.approx(90.0, abs=1e-9)


def test_pose_delta_accepts_nested_lists_and_rejects_bad_shape():
    A = np.eye(4).tolist()
    B = se3(rot_z(30.0), (0, 0.5, 0)).tolist()
    dt, dr = pu.compute_pose_delta(A, B)
    assert dt == pytest.approx(0.5) and dr == pytest.approx(30.0, abs=1e-9)
    with pytest.raises(ValueError):
        pu.compute_pose_delta(np.eye(3), np.eye(4))


def test_rotation_angle_clips_roundoff():
    # trace 가 반올림으로 3 을 살짝 넘어도 NaN 이 되면 안 된다
    R = np.eye(3) * (1.0 + 1e-15)
    assert pu.rotation_angle_deg(R) == 0.0
    assert pu.rotation_angle_deg(-np.eye(3) + 2 * np.diag([0, 0, 1.0])) == pytest.approx(180.0)


# --------------------------------------------------------------------------- #
# validate_se3
# --------------------------------------------------------------------------- #
def test_validate_se3_accepts_rigid(rng):
    for _ in range(20):
        assert pu.validate_se3(se3(random_rotation(rng), rng.uniform(-10, 10, 3)))
    assert pu.validate_se3(np.eye(4).tolist())


def test_validate_se3_rejects_non_rigid(rng):
    R = random_rotation(rng)
    scaled = se3(R * 1.01)
    reflected = se3(R @ np.diag([1.0, 1.0, -1.0]))       # det = -1 (왼손 좌표계)
    sheared = se3(R + np.array([[0, 1e-3, 0], [0, 0, 0], [0, 0, 0]]))
    bad_row = se3(R)
    bad_row[3] = [0, 0, 0.1, 1]
    nan = se3(R)
    nan[0, 3] = np.nan
    inf = se3(R)
    inf[1, 1] = np.inf
    for bad in (scaled, reflected, sheared, bad_row, nan, inf):
        assert not pu.validate_se3(bad)
    assert abs(np.linalg.det(reflected[:3, :3]) + 1.0) < 1e-9
    for wrong_shape in (np.eye(3), np.zeros((4, 3)), [1, 2, 3], "not a matrix", None):
        assert not pu.validate_se3(wrong_shape)


def test_validate_se3_tolerance_is_about_1e_5():
    # 계약: ||R^T R - I|| < 1e-5 수준. 1e-7 흔들림은 통과, 1e-3 은 실패.
    R_ok = np.eye(3) + 1e-7 * np.array([[0, 1, 0], [0, 0, 0], [0, 0, 0]])
    R_bad = np.eye(3) + 1e-3 * np.array([[0, 1, 0], [0, 0, 0], [0, 0, 0]])
    assert pu.validate_se3(se3(R_ok))
    assert not pu.validate_se3(se3(R_bad))


def test_orthonormalize_rotation(rng):
    R = random_rotation(rng)
    noisy = R + rng.normal(0, 1e-3, (3, 3))
    fixed = pu.orthonormalize_rotation(noisy)
    assert np.allclose(fixed.T @ fixed, np.eye(3), atol=1e-12)
    assert np.linalg.det(fixed) == pytest.approx(1.0)
    assert np.allclose(fixed, R, atol=1e-2)


# --------------------------------------------------------------------------- #
# ROS optical c2w -> COLMAP w2c
# --------------------------------------------------------------------------- #
def test_colmap_w2c_semantics(rng):
    for _ in range(50):
        T_map_opt = se3(random_rotation(rng), rng.uniform(-5, 5, 3))
        C = T_map_opt[:3, 3]
        right, down, forward = T_map_opt[:3, 0], T_map_opt[:3, 1], T_map_opt[:3, 2]
        qvec, tvec = pu.ros_optical_c2w_to_colmap_w2c(T_map_opt)
        assert qvec.shape == (4,) and tvec.shape == (3,)
        assert abs(np.linalg.norm(qvec) - 1.0) < 1e-12
        assert qvec[0] >= 0.0                      # (qw, qx, qy, qz), qw >= 0
        R_w2c = _quat_wxyz_to_R(qvec)
        assert np.linalg.det(R_w2c) == pytest.approx(1.0)
        # 카메라 중심은 카메라 좌표 원점으로: R C + t = 0  <=>  t = -R C
        assert np.allclose(R_w2c @ C + tvec, 0.0, atol=1e-10)
        assert np.allclose(tvec, -R_w2c @ C, atol=1e-10)
        assert np.allclose(-R_w2c.T @ tvec, C, atol=1e-10)
        # 월드 점이 카메라 축 방향으로 들어온다 (x 우, y 하, z 전방)
        p = C + 2.0 * forward + 0.3 * right - 0.1 * down
        assert np.allclose(R_w2c @ p + tvec, [0.3, -0.1, 2.0], atol=1e-10)
        # 왕복
        assert np.allclose(pu.colmap_w2c_to_c2w(qvec, tvec), T_map_opt, atol=1e-10)


def test_colmap_identity_and_known_pose():
    q, t = pu.ros_optical_c2w_to_colmap_w2c(np.eye(4))
    assert np.allclose(q, [1, 0, 0, 0]) and np.allclose(t, 0)
    # 카메라가 map (1, 2, 3) 에 있고 축이 map 과 같으면 w2c 는 순수 이동 -C
    q, t = pu.ros_optical_c2w_to_colmap_w2c(se3(None, (1, 2, 3)))
    assert np.allclose(q, [1, 0, 0, 0]) and np.allclose(t, [-1, -2, -3])


def test_colmap_for_front_and_rear_cameras():
    # 로봇이 map 원점에서 +X 를 본다. 전면 카메라 앞 1 m 의 점은 z_cam = +1,
    # 후면 카메라에서는 뒤쪽(z_cam < 0)이어야 한다.
    _, T_front, T_rear = rig_poses(0.0, 0.0, 0.0)
    p_ahead = np.array([0.03 + 1.0, 0.0, T_front[2, 3]])
    for T, expected_z in ((T_front, 1.0), (T_rear, -1.06)):
        q, t = pu.ros_optical_c2w_to_colmap_w2c(T)
        p_cam = _quat_wxyz_to_R(q) @ p_ahead + t
        assert p_cam == pytest.approx([0.0, 0.0, expected_z], abs=1e-9)
    # map 에서 로봇 왼쪽(+Y)의 점: 전면 영상에서는 왼쪽(x<0), 후면 영상에서는 오른쪽(x>0)
    p_left = np.array([0.0, 1.0, T_front[2, 3]])
    qf, tf = pu.ros_optical_c2w_to_colmap_w2c(T_front)
    qr, tr = pu.ros_optical_c2w_to_colmap_w2c(T_rear)
    assert (_quat_wxyz_to_R(qf) @ p_left + tf)[0] == pytest.approx(-1.0)
    assert (_quat_wxyz_to_R(qr) @ p_left + tr)[0] == pytest.approx(1.0)
    # map 에서 위(+Z)의 점은 두 영상 모두 위쪽(y<0)
    p_up = np.array([0.0, 0.0, T_front[2, 3] + 1.0])
    assert (_quat_wxyz_to_R(qf) @ p_up + tf)[1] == pytest.approx(-1.0)
    assert (_quat_wxyz_to_R(qr) @ p_up + tr)[1] == pytest.approx(-1.0)


# --------------------------------------------------------------------------- #
# ROS optical c2w -> OpenGL c2w
# --------------------------------------------------------------------------- #
def test_opengl_c2w_axes(rng):
    assert np.array_equal(pu.OPENCV_TO_OPENGL, np.diag([1.0, -1.0, -1.0, 1.0]))
    for _ in range(50):
        T = se3(random_rotation(rng), rng.uniform(-5, 5, 3))
        G = pu.ros_optical_c2w_to_opengl_c2w(T)
        assert np.allclose(G, T @ np.diag([1.0, -1.0, -1.0, 1.0]), atol=1e-12)
        assert np.allclose(G[:3, 3], T[:3, 3])               # 카메라 중심은 그대로
        assert np.allclose(G[:3, 0], T[:3, 0])               # +X 우: 그대로
        assert np.allclose(G[:3, 1], -T[:3, 1])              # GL +Y(상) = -광학 Y(하)
        assert np.allclose(-G[:3, 2], T[:3, 2])              # GL 은 -Z 를 본다 = 광학 +Z
        assert np.linalg.det(G[:3, :3]) == pytest.approx(1.0)  # 여전히 오른손 좌표계
        assert pu.validate_se3(G)
        assert np.allclose(G[3], [0, 0, 0, 1])
        assert np.allclose(pu.opengl_c2w_to_ros_optical_c2w(G), T, atol=1e-12)


def test_opengl_does_not_mutate_input():
    T = se3(rot_z(30.0), (1, 2, 3))
    before = T.copy()
    pu.ros_optical_c2w_to_opengl_c2w(T)
    pu.ros_optical_c2w_to_colmap_w2c(T)
    assert np.array_equal(T, before)


def test_colmap_and_opengl_describe_the_same_camera(rng):
    # ROS optical c2w -> COLMAP w2c -> c2w -> OpenGL  ==  ROS optical c2w -> OpenGL
    for _ in range(30):
        T = se3(random_rotation(rng), rng.uniform(-5, 5, 3))
        q, t = pu.ros_optical_c2w_to_colmap_w2c(T)
        via_colmap = pu.ros_optical_c2w_to_opengl_c2w(pu.colmap_w2c_to_c2w(q, t))
        assert np.allclose(via_colmap, pu.ros_optical_c2w_to_opengl_c2w(T), atol=1e-10)


def test_as_matrix4():
    assert pu.as_matrix4(np.eye(4).tolist()).dtype == np.float64
    with pytest.raises(ValueError):
        pu.as_matrix4(np.eye(3))
