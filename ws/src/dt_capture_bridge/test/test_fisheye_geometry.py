"""fisheye_geometry: equidistant 투영/역투영, 듀얼 어안 -> ERP 스티칭, 어안 -> 핀홀 뷰.

스티칭/핀홀 테스트는 "방향마다 색이 정해진 무한히 먼 환경"을 독립적으로 구현한 equidistant
모델로 렌더링해 입력 영상을 만들고, 출력 픽셀이 그 픽셀이 본다고 약속한 방향의 색과 같은지
확인한다. 좌우/상하/전후가 한 곳이라도 뒤집히면 색이 달라진다.
"""

import math

import numpy as np
import pytest

from dt_capture_bridge import fisheye_geometry as fg
from dt_capture_bridge.fisheye_geometry import FisheyeIntrinsics
from dtcb_helpers import (R_RIG_FRONT_OPTICAL, R_RIG_REAR_OPTICAL, SPEC_INTRINSICS,
                          T_RIG_FRONT_XYZ, T_RIG_REAR_XYZ, se3, small_intrinsics_dict)

CUTOFF_RAD = 1.74532925  # Section 2.4: 100 deg


@pytest.fixture
def rng():
    return np.random.default_rng(7)


@pytest.fixture(scope="module")
def spec():
    return FisheyeIntrinsics.default()


def small_intr(size=128, fov_deg=200.0):
    return FisheyeIntrinsics.from_dict(small_intrinsics_dict(size, fov_deg))


# --------------------------------------------------------------------------- #
# Intrinsics (Section 2.4)
# --------------------------------------------------------------------------- #
def test_default_intrinsics_match_section_2_4(spec):
    d = spec.to_dict()
    for k, v in SPEC_INTRINSICS.items():
        assert d[k] == v, k
    # fx = (width / 2) / (fov_rad / 2): 영상 경계(512 px)가 100 deg.
    # 정확한 값은 512 / radians(100) = 293.3543911...; Section 2.4 에 적힌 293.354396 과는
    # 4.9e-6 px 차이가 난다(계획서 숫자의 마지막 자리 오차). 실용상 무의미하므로 1e-5 로 비교한다.
    exact = (spec.width / 2) / math.radians(spec.fov_deg / 2)
    assert spec.fx == pytest.approx(exact, abs=1e-5)
    assert spec.fy == pytest.approx(exact, abs=1e-5)
    assert spec.max_theta_rad == pytest.approx(CUTOFF_RAD, abs=1e-8)
    assert np.allclose(spec.K, [[293.354396, 0, 512], [0, 293.354396, 512], [0, 0, 1]])
    assert np.array_equal(spec.D, np.zeros(4))


def test_yaml_loader_reads_repo_file(spec_intrinsics_yaml, spec):
    pytest.importorskip("yaml")
    loaded = FisheyeIntrinsics.from_yaml(str(spec_intrinsics_yaml))
    # 저장소 YAML 은 Section 2.4 값 + Gazebo 실측 유효 화각(valid_fov_deg)을 담는다.
    assert loaded.to_dict() == {**SPEC_INTRINSICS, "valid_fov_deg": 176.0}
    assert spec.to_dict() == {**SPEC_INTRINSICS, "valid_fov_deg": None}


def test_valid_fov_limits_validity_but_not_projection():
    """valid_fov_deg 는 유효 영역(마스크/블렌딩)만 줄이고 투영식(fx)은 바꾸지 않는다."""
    nominal = FisheyeIntrinsics.default()
    limited = FisheyeIntrinsics(valid_fov_deg=176.0)
    assert nominal.max_theta_rad == pytest.approx(math.radians(100.0))
    assert limited.max_theta_rad == pytest.approx(math.radians(88.0))
    assert limited._key() != nominal._key()
    # 광축에서 80 / 89 / 95 도 떨어진 광선
    th = np.radians([80.0, 89.0, 95.0])
    rays = np.stack([np.sin(th), np.zeros(3), np.cos(th)], axis=1)
    uv_n, valid_n = fg.project_equidistant(rays, nominal)
    uv_l, valid_l = fg.project_equidistant(rays, limited)
    np.testing.assert_allclose(uv_n, uv_l)
    assert valid_n.tolist() == [True, True, True]
    assert valid_l.tolist() == [True, False, False]
    with pytest.raises(ValueError):
        FisheyeIntrinsics(valid_fov_deg=201.0)
    with pytest.raises(ValueError):
        FisheyeIntrinsics(valid_fov_deg=0.0)


def test_yaml_loader_errors(tmp_path):
    pytest.importorskip("yaml")
    p = tmp_path / "bad.yaml"
    p.write_text("camera:\n  width: 10\n", encoding="utf-8")
    with pytest.raises(ValueError):
        FisheyeIntrinsics.from_yaml(str(p))
    p.write_text("- 1\n- 2\n", encoding="utf-8")
    with pytest.raises(ValueError):
        FisheyeIntrinsics.from_yaml(str(p))
    with pytest.raises(OSError):
        FisheyeIntrinsics.from_yaml(str(tmp_path / "missing.yaml"))


def test_intrinsics_validation():
    with pytest.raises(ValueError):
        FisheyeIntrinsics(model="pinhole")
    with pytest.raises(ValueError):
        FisheyeIntrinsics(width=0)
    with pytest.raises(ValueError):
        FisheyeIntrinsics(fov_deg=360.0)
    with pytest.raises(ValueError):
        FisheyeIntrinsics(distortion_coeffs=(0, 0, 0, 0, 0))
    assert FisheyeIntrinsics(distortion_coeffs=(0.1,)).distortion_coeffs == (0.1, 0.0, 0.0, 0.0)
    # from_dict 는 top-level 키가 있든 없든 받는다
    assert FisheyeIntrinsics.from_dict({"fisheye_camera": SPEC_INTRINSICS}).to_dict() == \
        FisheyeIntrinsics.from_dict(SPEC_INTRINSICS).to_dict()


# --------------------------------------------------------------------------- #
# 투영 / 역투영
# --------------------------------------------------------------------------- #
def test_project_known_points(spec):
    f = spec.fx
    pts = np.array([
        [0.0, 0.0, 1.0],     # 광축 -> 영상 중심
        [1.0, 0.0, 1.0],     # 오른쪽 45 deg -> +u
        [0.0, 1.0, 1.0],     # 아래 45 deg   -> +v (광학 y 는 아래)
        [-1.0, 0.0, 0.0],    # 왼쪽 90 deg
        [0.0, -1.0, 0.0],    # 위 90 deg
        [0.0, 0.0, 5.0],     # 거리는 무관
    ])
    uv, valid = fg.project_equidistant(pts, spec)
    assert valid.all()
    assert np.allclose(uv[0], [512.0, 512.0])
    assert np.allclose(uv[1], [512.0 + f * math.pi / 4, 512.0])
    assert np.allclose(uv[2], [512.0, 512.0 + f * math.pi / 4])
    assert np.allclose(uv[3], [512.0 - f * math.pi / 2, 512.0])
    assert np.allclose(uv[4], [512.0, 512.0 - f * math.pi / 2])
    assert np.allclose(uv[5], [512.0, 512.0])


def test_equidistant_radius_is_linear_in_theta(spec):
    # r = f * theta (핀홀의 f * tan(theta) 가 아니다)
    thetas = np.radians(np.linspace(1.0, 99.0, 50))
    pts = np.stack([np.sin(thetas), np.zeros_like(thetas), np.cos(thetas)], 1)
    uv, valid = fg.project_equidistant(pts, spec)
    assert valid.all()
    assert np.allclose(uv[:, 0] - spec.cx, spec.fx * thetas, atol=1e-9)
    assert np.allclose(uv[:, 1], spec.cy)


def test_cutoff_and_image_bounds(spec):
    def ray(theta_deg, phi_deg=0.0):
        t, p = math.radians(theta_deg), math.radians(phi_deg)
        return [math.sin(t) * math.cos(p), math.sin(t) * math.sin(p), math.cos(t)]

    pts = np.array([ray(99.9), ray(100.0), ray(100.1), ray(150.0), ray(180.0),
                    ray(99.9, 45.0), ray(99.9, 137.0),
                    [0.0, 0.0, 0.0], [np.nan, 0.0, 1.0]])
    uv, valid = fg.project_equidistant(pts, spec)
    # 100 deg 경계의 광선은 정확히 영상 가장자리(u = 1024)에 떨어진다 (fx 반올림 오차 이내)
    assert uv[1, 0] == pytest.approx(1024.0, abs=1e-4)
    assert list(valid) == [True, True, False, False, False, True, True, False, False]
    # 200 deg 원형 영상은 1024x1024 정사각형에 내접한다: 대각 방향도 원 안이면 유효
    assert np.hypot(*(uv[5] - 512.0)) < 512.0


def test_roundtrip_pixel_to_ray_to_pixel(spec, rng):
    # 영상 원(반지름 512 px) 안의 임의 픽셀
    r = 512.0 * np.sqrt(rng.uniform(0, 1, 5000))
    phi = rng.uniform(0, 2 * math.pi, 5000)
    uv = np.stack([512.0 + r * np.cos(phi), 512.0 + r * np.sin(phi)], 1)
    rays = fg.unproject_equidistant(uv, spec)
    assert np.allclose(np.linalg.norm(rays, axis=1), 1.0, atol=1e-12)
    uv2, valid = fg.project_equidistant(rays, spec)
    assert valid.all()
    assert np.max(np.abs(uv2 - uv)) < 1e-4
    # 스케일을 바꿔도(단위 벡터가 아니어도) 같은 픽셀
    uv3, _ = fg.project_equidistant(rays * rng.uniform(0.1, 20.0, (5000, 1)), spec)
    assert np.max(np.abs(uv3 - uv)) < 1e-4


def test_roundtrip_ray_to_pixel_to_ray(spec, rng):
    theta = rng.uniform(0, math.radians(100.0), 5000)
    phi = rng.uniform(0, 2 * math.pi, 5000)
    rays = np.stack([np.sin(theta) * np.cos(phi), np.sin(theta) * np.sin(phi), np.cos(theta)], 1)
    uv, valid = fg.project_equidistant(rays, spec)
    assert valid.all()
    back = fg.unproject_equidistant(uv, spec)
    assert np.max(np.abs(back - rays)) < 1e-4
    ang = np.degrees(np.arccos(np.clip(np.sum(back * rays, axis=1), -1, 1)))
    assert ang.max() < 1e-4


def test_roundtrip_exact_center_and_grid(spec):
    assert np.allclose(fg.unproject_equidistant([[512.0, 512.0]], spec), [[0, 0, 1]])
    uv, valid = fg.project_equidistant([[0, 0, 1]], spec)
    assert valid[0] and np.allclose(uv, [[512.0, 512.0]])
    # 픽셀 중심 격자 (i + 0.5)
    c = np.arange(0, 1024, 37) + 0.5
    uu, vv = np.meshgrid(c, c)
    uv = np.stack([uu.ravel(), vv.ravel()], 1)
    inside = np.hypot(uv[:, 0] - 512, uv[:, 1] - 512) <= 512.0
    uv2, valid = fg.project_equidistant(fg.unproject_equidistant(uv, spec), spec)
    assert np.max(np.abs(uv2[inside] - uv[inside])) < 1e-4
    assert valid[inside].all()
    # 영상 원 밖(네 귀퉁이)의 픽셀은 컷오프 밖의 광선 -> 유효하지 않다
    assert not valid[~inside].any()


def test_roundtrip_with_distortion(rng):
    intr = FisheyeIntrinsics(distortion_coeffs=(-0.02, 0.003, -0.0004, 0.00002))
    theta = rng.uniform(0, math.radians(95.0), 2000)
    phi = rng.uniform(0, 2 * math.pi, 2000)
    rays = np.stack([np.sin(theta) * np.cos(phi), np.sin(theta) * np.sin(phi), np.cos(theta)], 1)
    uv, _ = fg.project_equidistant(rays, intr)
    # OpenCV fisheye 정의: theta_d = theta (1 + k1 th^2 + k2 th^4 + k3 th^6 + k4 th^8)
    k1, k2, k3, k4 = intr.distortion_coeffs
    theta_d = theta * (1 + k1 * theta**2 + k2 * theta**4 + k3 * theta**6 + k4 * theta**8)
    assert np.allclose(np.hypot(uv[:, 0] - intr.cx, uv[:, 1] - intr.cy), intr.fx * theta_d,
                       atol=1e-8)
    back = fg.unproject_equidistant(uv, intr)
    assert np.max(np.abs(back - rays)) < 1e-4


def test_project_matches_opencv_fisheye(spec, rng):
    cv2 = pytest.importorskip("cv2")
    if not hasattr(cv2, "fisheye"):
        pytest.skip("cv2.fisheye 없음")
    # cv2.fisheye.projectPoints 는 z > 0 인 점만 다룬다 (x/z, y/z 로 정규화)
    theta = rng.uniform(0, math.radians(80.0), 200)
    phi = rng.uniform(0, 2 * math.pi, 200)
    pts = np.stack([np.sin(theta) * np.cos(phi), np.sin(theta) * np.sin(phi), np.cos(theta)], 1)
    ref, _ = cv2.fisheye.projectPoints(pts.reshape(-1, 1, 3), np.zeros(3), np.zeros(3),
                                       spec.K, spec.D)
    uv, _ = fg.project_equidistant(pts, spec)
    assert np.max(np.abs(uv - ref.reshape(-1, 2))) < 1e-4


# --------------------------------------------------------------------------- #
# 리그 외부 파라미터 (Section 2.3)
# --------------------------------------------------------------------------- #
def test_default_rig_extrinsics_match_section_2_3():
    T_f, T_r = fg.default_rig_extrinsics()
    assert np.allclose(T_f, se3(R_RIG_FRONT_OPTICAL, T_RIG_FRONT_XYZ), atol=1e-12)
    assert np.allclose(T_r, se3(R_RIG_REAR_OPTICAL, T_RIG_REAR_XYZ), atol=1e-12)
    # 전면 광축 = rig +X, 후면 광축 = rig -X, 베이스라인 0.06 m, 상대 회전 180 deg
    assert np.allclose(T_f[:3, 2], [1, 0, 0]) and np.allclose(T_r[:3, 2], [-1, 0, 0])
    assert np.linalg.norm(T_f[:3, 3] - T_r[:3, 3]) == pytest.approx(0.06)
    R_rel = T_f[:3, :3].T @ T_r[:3, :3]
    assert math.degrees(math.acos((np.trace(R_rel) - 1) / 2)) == pytest.approx(180.0)


# --------------------------------------------------------------------------- #
# 방향 -> 색 환경 (독립 구현)
# --------------------------------------------------------------------------- #
def env_color(dirs_rig):
    """rig 좌표 단위 방향 -> 색 (3채널, 0..255 float). 매끄럽고 방향마다 다르다."""
    d = np.asarray(dirs_rig, dtype=np.float64)
    return 127.5 + 100.0 * d  # 채널 0/1/2 = rig x/y/z 성분


def render_fisheye(intr, R_rig_optical):
    """독립적인 equidistant 모델로 env_color 를 어안 영상(uint8, HxWx3)으로 렌더링."""
    v, u = np.mgrid[0:intr.height, 0:intr.width]
    mx = (u + 0.5 - intr.cx) / intr.fx
    my = (v + 0.5 - intr.cy) / intr.fy
    theta = np.hypot(mx, my)                 # r = f * theta
    phi = np.arctan2(my, mx)
    d_opt = np.stack([np.sin(theta) * np.cos(phi), np.sin(theta) * np.sin(phi), np.cos(theta)], -1)
    d_rig = d_opt @ R_rig_optical.T
    img = env_color(d_rig)
    img[theta > math.radians(intr.fov_deg / 2)] = 0.0   # 렌즈 컷오프 밖은 검정
    return np.clip(np.rint(img), 0, 255).astype(np.uint8)


def erp_dirs(width, height):
    """ERP 픽셀 중심이 보는 rig 방향 — 모듈 문서의 규약을 독립적으로 적은 것.

    가운데 열 = rig +X(전방), 오른쪽으로 갈수록 로봇의 오른쪽(-Y), 맨 윗줄 = +Z.
    """
    u = (np.arange(width) + 0.5) / width
    v = (np.arange(height) + 0.5) / height
    lon = math.pi - 2 * math.pi * u
    lat = math.pi / 2 - math.pi * v
    lon, lat = np.meshgrid(lon, lat)
    return np.stack([np.cos(lat) * np.cos(lon), np.cos(lat) * np.sin(lon), np.sin(lat)], -1)


# --------------------------------------------------------------------------- #
# ERP 스티칭
# --------------------------------------------------------------------------- #
def test_erp_pixel_directions_convention():
    W, H = 64, 32
    d = fg.erp_pixel_directions(W, H)
    assert d.shape == (H, W, 3)
    assert np.allclose(np.linalg.norm(d, axis=-1), 1.0)
    assert np.allclose(d, erp_dirs(W, H), atol=1e-12)
    mid_row = d[H // 2 - 1: H // 2 + 1].mean(axis=0)
    assert mid_row[W // 2 - 1: W // 2 + 1].mean(axis=0)[0] > 0.99      # 가운데 = 전방 +X
    assert mid_row[0][0] < -0.99 and mid_row[-1][0] < -0.99            # 양 끝 = 후방 -X
    assert mid_row[3 * W // 4][1] < -0.9                               # 오른쪽 1/4 = 로봇 오른쪽 -Y
    assert mid_row[W // 4][1] > 0.9                                    # 왼쪽 1/4 = 로봇 왼쪽 +Y
    assert d[0, :, 2].min() > 0.99 and d[-1, :, 2].max() < -0.99       # 위 = +Z, 아래 = -Z


@pytest.mark.parametrize("blend", ["cosine", "linear", "none"])
def test_stitch_reproduces_environment(blend):
    pytest.importorskip("cv2")
    intr = small_intr(256)
    front = render_fisheye(intr, R_RIG_FRONT_OPTICAL)
    rear = render_fisheye(intr, R_RIG_REAR_OPTICAL)
    W, H = 256, 128
    erp = fg.stitch_dual_fisheye_to_erp(front, rear, intr, out_width=W, out_height=H, blend=blend)
    assert erp.shape == (H, W, 3)
    assert erp.dtype == np.uint8
    expected = env_color(erp_dirs(W, H))
    err = np.abs(erp.astype(np.float64) - expected)
    # 200 deg 렌즈 두 개는 전 방향을 덮는다: 빈 픽셀이 없어야 한다
    assert erp.reshape(-1, 3).max(axis=1).min() > 0
    # 쌍선형 보간 + uint8 반올림 오차만 남아야 한다 (축이 뒤집히면 수십~수백 단위로 틀린다)
    assert np.percentile(err, 99) < 3.0
    assert err.max() < 8.0


def test_stitch_front_and_rear_land_in_the_right_place():
    pytest.importorskip("cv2")
    intr = small_intr(128)
    red = np.zeros((128, 128, 3), np.uint8)
    red[..., 2] = 200                      # 전면 영상 = 빨강 (BGR)
    blue = np.zeros((128, 128, 3), np.uint8)
    blue[..., 0] = 200                     # 후면 영상 = 파랑
    erp = fg.stitch_dual_fisheye_to_erp(red, blue, intr, out_width=128, out_height=64,
                                        blend="none")
    centre = erp[32, 64]
    edge_l, edge_r = erp[32, 1], erp[32, 126]
    assert centre[2] > 190 and centre[0] < 10            # 가운데(전방) = 전면 카메라
    for px in (edge_l, edge_r):                          # 좌우 끝(후방) = 후면 카메라
        assert px[0] > 190 and px[2] < 10
    # 겹침 구간(옆 방향, 경도 +-90 deg)에서 cosine 블렌딩은 두 색을 섞는다
    blended = fg.stitch_dual_fisheye_to_erp(red, blue, intr, out_width=128, out_height=64,
                                            blend="cosine")
    side = blended[32, 32].astype(int)                   # 경도 +90 deg (로봇 왼쪽)
    assert 60 < side[0] < 140 and 60 < side[2] < 140
    assert side[0] + side[2] == pytest.approx(200, abs=3)  # 가중치 합 = 1
    # 겹침 밖에서는 블렌딩해도 그대로
    assert np.array_equal(blended[32, 64], erp[32, 64])


def test_stitch_leaves_uncovered_directions_black():
    pytest.importorskip("cv2")
    intr = small_intr(128, fov_deg=160.0)   # 각 렌즈 80 deg: 옆/위/아래에 빈 띠가 생긴다
    front = render_fisheye(intr, R_RIG_FRONT_OPTICAL)
    rear = render_fisheye(intr, R_RIG_REAR_OPTICAL)
    W, H = 128, 64
    erp = fg.stitch_dual_fisheye_to_erp(front, rear, intr, out_width=W, out_height=H)
    d = erp_dirs(W, H)
    off_axis = np.degrees(np.arccos(np.clip(np.abs(d[..., 0]), 0, 1)))  # +-X 축과의 각
    covered = off_axis < 78.0
    empty = off_axis > 82.0
    assert empty.any() and covered.any()
    assert erp[empty].max() == 0
    assert np.abs(erp[covered].astype(float) - env_color(d)[covered]).max() < 8.0


def test_stitch_parallax_option_and_grayscale():
    pytest.importorskip("cv2")
    intr = small_intr(128)
    front = render_fisheye(intr, R_RIG_FRONT_OPTICAL)
    rear = render_fisheye(intr, R_RIG_REAR_OPTICAL)
    far = fg.stitch_dual_fisheye_to_erp(front, rear, intr, 128, 64, assume_depth_m=1000.0)
    inf = fg.stitch_dual_fisheye_to_erp(front, rear, intr, 128, 64, assume_depth_m=None)
    # 아주 먼 깊이를 가정하면 회전만 쓰는 매핑과 같아진다
    assert np.abs(far.astype(int) - inf.astype(int)).max() <= 1
    gray = fg.stitch_dual_fisheye_to_erp(front[..., 1], rear[..., 1], intr, 128, 64)
    assert gray.shape == (64, 128) and gray.dtype == np.uint8
    assert np.abs(gray.astype(int) - inf[..., 1].astype(int)).max() <= 1
    # float 입력은 float 로 나온다
    f32 = fg.stitch_dual_fisheye_to_erp(front.astype(np.float32), rear.astype(np.float32),
                                        intr, 128, 64)
    assert f32.dtype == np.float32


def test_stitch_input_validation():
    pytest.importorskip("cv2")
    intr = small_intr(128)
    img = np.zeros((128, 128, 3), np.uint8)
    with pytest.raises(ValueError):
        fg.stitch_dual_fisheye_to_erp(np.zeros((64, 64, 3), np.uint8), img, intr)
    with pytest.raises(ValueError):
        fg.stitch_dual_fisheye_to_erp(img, img[..., 0], intr)
    with pytest.raises(ValueError):
        fg.stitch_dual_fisheye_to_erp(img, img, intr, blend="median")
    with pytest.raises(ValueError):
        fg.stitch_dual_fisheye_to_erp(img, img, intr, T_rig_front_optical=np.eye(3))


def test_default_erp_size_is_2_to_1(spec):
    cv2 = pytest.importorskip("cv2")  # noqa: F841
    img = np.full((1024, 1024), 128, np.uint8)
    erp = fg.stitch_dual_fisheye_to_erp(img, img, spec)
    assert erp.shape == (1024, 2048)
    # 단색 입력 -> 전 방향이 덮이므로 단색 출력
    assert erp.min() >= 127 and erp.max() <= 129


# --------------------------------------------------------------------------- #
# 핀홀 뷰
# --------------------------------------------------------------------------- #
def test_pinhole_intrinsics():
    K = fg.pinhole_intrinsics(512, 90.0)
    assert np.allclose(K, [[256.0, 0, 256.0], [0, 256.0, 256.0], [0, 0, 1]])
    K60 = fg.pinhole_intrinsics(400, 60.0)
    assert K60[0, 0] == pytest.approx(200.0 / math.tan(math.radians(30.0)))
    for bad in (0.0, 180.0, 200.0):
        with pytest.raises(ValueError):
            fg.pinhole_intrinsics(512, bad)


def test_pinhole_view_rotation_convention():
    # +yaw = 오른쪽(+X), +pitch = 위(-Y) — 광학 프레임 기준
    assert np.allclose(fg.pinhole_view_rotation(0, 0), np.eye(3))
    assert np.allclose(fg.pinhole_view_rotation(90, 0) @ [0, 0, 1], [1, 0, 0], atol=1e-12)
    assert np.allclose(fg.pinhole_view_rotation(0, 90) @ [0, 0, 1], [0, -1, 0], atol=1e-12)
    for yaw, pitch in ((30, 0), (-45, 20), (10, -60)):
        R = fg.pinhole_view_rotation(yaw, pitch)
        assert np.allclose(R.T @ R, np.eye(3), atol=1e-12)
        assert np.linalg.det(R) == pytest.approx(1.0)
        if pitch == 0:
            assert np.allclose(R @ [0, 1, 0], [0, 1, 0])   # yaw 만으로는 roll 이 생기지 않는다


def test_default_pinhole_views_shapes_and_coverage():
    pytest.importorskip("cv2")
    intr = small_intr(256)
    img = render_fisheye(intr, np.eye(3))
    views = fg.fisheye_to_pinhole_views(img, intr, out_size=96)
    assert len(views) == len(fg.DEFAULT_PINHOLE_YAW_DEG) == len(fg.DEFAULT_PINHOLE_PITCH_DEG) == 5
    for (view, K, R), yaw, pitch in zip(views, fg.DEFAULT_PINHOLE_YAW_DEG,
                                        fg.DEFAULT_PINHOLE_PITCH_DEG):
        assert view.shape == (96, 96, 3) and view.dtype == np.uint8
        assert np.allclose(K, fg.pinhole_intrinsics(96, 90.0))
        assert np.allclose(R, fg.pinhole_view_rotation(yaw, pitch))
        mask, K2 = fg.pinhole_view_valid_mask(intr, 96, 90.0, yaw, pitch)
        assert np.allclose(K2, K)
        # 기본 뷰 세트는 200 deg 렌즈 안에 완전히 들어간다 (검은 테두리 없음)
        assert mask.all()


@pytest.mark.parametrize("yaw,pitch", [(0.0, 0.0), (45.0, 0.0), (-45.0, 0.0), (0.0, 45.0),
                                       (0.0, -45.0), (30.0, 20.0)])
def test_pinhole_view_reproduces_environment(yaw, pitch):
    pytest.importorskip("cv2")
    intr = small_intr(512)
    # 어안의 광학 프레임을 그대로 "rig" 로 삼는다: env 색 = 광학 프레임 방향
    img = render_fisheye(intr, np.eye(3))
    N = 64
    (view, K, R), = fg.fisheye_to_pinhole_views(img, intr, out_size=N, fov_deg=90.0,
                                                yaw_deg=[yaw], pitch_deg=[pitch])
    # 독립적인 핀홀 모델: 픽셀 (i+0.5) -> 뷰 광선 -> 어안 광학 프레임
    v, u = np.mgrid[0:N, 0:N]
    rays = np.stack([(u + 0.5 - N / 2) / (N / 2), (v + 0.5 - N / 2) / (N / 2),
                     np.ones((N, N))], -1)
    rays /= np.linalg.norm(rays, axis=-1, keepdims=True)
    y, p = math.radians(yaw), math.radians(pitch)
    Ry = np.array([[math.cos(y), 0, math.sin(y)], [0, 1, 0], [-math.sin(y), 0, math.cos(y)]])
    Rx = np.array([[1, 0, 0], [0, math.cos(p), -math.sin(p)], [0, math.sin(p), math.cos(p)]])
    expected = env_color(rays @ (Ry @ Rx).T)
    err = np.abs(view.astype(np.float64) - expected)
    assert np.percentile(err, 99) < 3.0
    assert err.max() < 8.0
    # 뷰 중심은 (yaw, pitch) 방향을 본다
    centre_dir = (Ry @ Rx) @ [0, 0, 1]
    assert np.allclose(view[N // 2 - 1:N // 2 + 1, N // 2 - 1:N // 2 + 1].mean(axis=(0, 1)),
                       env_color(centre_dir), atol=3.0)


def test_pinhole_view_beyond_cutoff_is_masked():
    pytest.importorskip("cv2")
    intr = small_intr(128)
    img = np.full((128, 128), 200, np.uint8)
    (view, _K, _R), = fg.fisheye_to_pinhole_views(img, intr, out_size=64, fov_deg=90.0,
                                                  yaw_deg=90.0, pitch_deg=0.0)
    mask, _ = fg.pinhole_view_valid_mask(intr, 64, 90.0, 90.0, 0.0)
    # 옆(90 deg)을 보는 90 deg 뷰: 오른쪽 절반 가까이가 100 deg 컷오프 밖이다
    assert view.shape == (64, 64)
    assert not mask.all() and mask.any()
    assert (view[~mask] == 0).all()
    assert (view[mask] >= 199).mean() > 0.95
    assert not mask[:, -1].any() and mask[:, 0].all()


def test_pinhole_argument_broadcast_and_validation():
    pytest.importorskip("cv2")
    intr = small_intr(128)
    img = np.zeros((128, 128, 3), np.uint8)
    assert len(fg.fisheye_to_pinhole_views(img, intr, 32, yaw_deg=[0, 30, -30], pitch_deg=0)) == 3
    assert len(fg.fisheye_to_pinhole_views(img, intr, 32, yaw_deg=10, pitch_deg=[0, 20])) == 2
    with pytest.raises(ValueError):
        fg.fisheye_to_pinhole_views(img, intr, 32, yaw_deg=[0, 1, 2], pitch_deg=[0, 1])
    with pytest.raises(ValueError):
        fg.fisheye_to_pinhole_views(np.zeros((64, 64, 3), np.uint8), intr, 32)
