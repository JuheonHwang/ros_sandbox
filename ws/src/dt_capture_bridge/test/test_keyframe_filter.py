"""키프레임 모션 필터(0.3 m / 15 deg 경계)와 ScanCoverageVisualizer 마커 검증.

모션 필터의 판정 함수는 `pose_utils.should_capture` 이고 `keyframe_capture_node._consider`
가 그것을 그대로 부른다 (노드 쪽 연결은 test_keyframe_capture_node.py 가 확인).
"""

import inspect
import math
import re

import numpy as np
import pytest

from dt_capture_bridge.pose_utils import should_capture
from dtcb_helpers import PKG_ROOT, rig_poses, rot_axis_angle, rot_x, rot_y, rot_z, se3

MIN_T = 0.3     # Section 5 / [O-3]
MIN_R = 15.0


# --------------------------------------------------------------------------- #
# 임계값 경계
# --------------------------------------------------------------------------- #
def test_first_frame_is_always_captured():
    capture, dt, dr = should_capture(None, se3(rot_z(40.0), (1, 2, 3)))
    assert (capture, dt, dr) == (True, 0.0, 0.0)


def test_defaults_are_0p3_m_and_15_deg():
    sig = inspect.signature(should_capture)
    assert sig.parameters["min_translation_m"].default == MIN_T
    assert sig.parameters["min_rotation_deg"].default == MIN_R


@pytest.mark.parametrize("dist,expected", [
    (0.0, False), (0.1, False), (0.29, False), (0.2999, False), (0.299999, False),
    (0.3, True), (0.300001, True), (0.3001, True), (0.31, True), (1.0, True),
])
@pytest.mark.parametrize("direction", [(1, 0, 0), (0, 1, 0), (-1, 0, 0), (1, 1, 0), (3, -4, 0)])
def test_translation_threshold(dist, expected, direction):
    d = np.asarray(direction, float)
    d /= np.linalg.norm(d)
    prev = se3(rot_z(33.0), (1.5, -2.0, 0.355))
    curr = se3(rot_z(33.0), prev[:3, 3] + dist * d)
    capture, dt, dr = should_capture(prev, curr)
    assert capture is expected
    assert dt == pytest.approx(dist, abs=1e-12)
    assert dr == pytest.approx(0.0, abs=1e-5)


@pytest.mark.parametrize("angle,expected", [
    (0.0, False), (5.0, False), (14.0, False), (14.9, False), (14.999, False),
    (15.0, True), (15.001, True), (15.1, True), (16.0, True), (90.0, True), (180.0, True),
])
@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_rotation_threshold_yaw(angle, expected, sign):
    prev = se3(rot_z(-70.0), (0.2, 0.1, 0.355))
    curr = se3(rot_z(-70.0 + sign * angle), (0.2, 0.1, 0.355))
    capture, dt, dr = should_capture(prev, curr)
    assert capture is expected
    assert dt == 0.0
    assert dr == pytest.approx(angle, abs=1e-5)


@pytest.mark.parametrize("make", [rot_x, rot_y, lambda a: rot_axis_angle((1, 1, 1), a)])
def test_rotation_threshold_other_axes(make):
    prev = se3(rot_z(10.0), (0, 0, 0))
    assert should_capture(prev, se3(prev[:3, :3] @ make(14.9)))[0] is False
    assert should_capture(prev, se3(prev[:3, :3] @ make(15.0)))[0] is True
    assert should_capture(prev, se3(prev[:3, :3] @ make(15.1)))[0] is True


def test_exact_threshold_is_inclusive_despite_roundoff():
    # 0.1 + 0.2 = 0.30000000000000004, 0.1 * 3, 0.9 - 0.6 = 0.30000000000000004 ...
    for a, b in ((0.0, 0.1 + 0.2), (0.6, 0.9), (1.2, 1.5), (-0.15, 0.15), (100.0, 100.3)):
        capture, dt, _ = should_capture(se3(None, (a, 0, 0)), se3(None, (b, 0, 0)))
        assert capture, (a, b, dt)
    # 15 deg 를 여러 방법으로 만든다
    for base in (0.0, 30.0, 75.0, 165.0, -172.5):
        capture, _, dr = should_capture(se3(rot_z(base)), se3(rot_z(base + 15.0)))
        assert capture, (base, dr)


def test_either_condition_is_enough():
    prev = se3(None, (0, 0, 0))
    below_both = se3(rot_z(14.0), (0.29, 0, 0))
    only_t = se3(rot_z(1.0), (0.3, 0, 0))
    only_r = se3(rot_z(15.0), (0.01, 0, 0))
    both = se3(rot_z(20.0), (0.5, 0, 0))
    assert should_capture(prev, below_both)[0] is False
    assert should_capture(prev, only_t)[0] is True
    assert should_capture(prev, only_r)[0] is True
    assert should_capture(prev, both)[0] is True


def test_translation_is_3d_euclidean_not_per_axis():
    prev = se3(None, (0, 0, 0))
    # 각 축 0.2 m 이지만 거리는 0.346 m
    assert should_capture(prev, se3(None, (0.2, 0.2, 0.2)))[0] is True
    # 각 축 0.17 m, 거리 0.294 m
    assert should_capture(prev, se3(None, (0.17, 0.17, 0.17)))[0] is False


def test_custom_thresholds():
    prev = se3(None, (0, 0, 0))
    curr = se3(rot_z(8.0), (0.12, 0, 0))
    assert should_capture(prev, curr)[0] is False
    assert should_capture(prev, curr, min_translation_m=0.1)[0] is True
    assert should_capture(prev, curr, min_rotation_deg=5.0)[0] is True
    assert should_capture(prev, curr, 0.2, 10.0)[0] is False
    # 임계값이 아주 커도 첫 프레임은 캡처
    assert should_capture(None, curr, 100.0, 1000.0)[0] is True


def _run_filter(poses):
    """keyframe_capture_node 와 같은 방식: 캡처했을 때만 기준 포즈를 갱신한다."""
    prev, picked = None, []
    for i, T in enumerate(poses):
        capture, _, _ = should_capture(prev, T)
        if capture:
            picked.append(i)
            prev = T
    return picked


def test_sequence_straight_line_every_30_cm():
    # 0.1 m 씩 전진 -> 0, 0.3, 0.6, ... 에서 캡처 (누적 오차가 있어도 3스텝마다)
    poses = [rig_poses(0.1 * i, -3.0, 0.0)[0] for i in range(31)]
    assert _run_filter(poses) == list(range(0, 31, 3))


def test_sequence_rotation_in_place_every_15_deg():
    poses = [rig_poses(0.0, 0.0, 5.0 * i)[0] for i in range(37)]   # 0 .. 180 deg
    assert _run_filter(poses) == list(range(0, 37, 3))


def test_sequence_slow_drift_accumulates_from_last_keyframe():
    # 한 스텝은 1 cm 라 프레임 간 변화는 임계값보다 한참 작지만, 직전 "키프레임" 기준으로
    # 누적되어 30 cm 마다 캡처된다 (직전 프레임 기준이면 영원히 캡처되지 않는다).
    poses = [rig_poses(0.01 * i, 0.0, 0.0)[0] for i in range(100)]
    picked = _run_filter(poses)
    assert picked[0] == 0 and len(picked) == 4
    assert all(29 <= b - a <= 31 for a, b in zip(picked, picked[1:]))


def test_stationary_robot_gives_one_keyframe():
    T = rig_poses(1.0, 1.0, 45.0)[0]
    noisy = [T.copy() for _ in range(50)]
    for i, P in enumerate(noisy):
        P[:3, 3] += 1e-3 * math.sin(i)        # mm 수준 SLAM 흔들림
    assert _run_filter(noisy) == [0]


def test_node_declares_the_contract_defaults():
    """keyframe_capture_node 의 파라미터 기본값이 [O-3] 과 같은지 (소스에서 확인)."""
    src = (PKG_ROOT / "dt_capture_bridge" / "keyframe_capture_node.py").read_text("utf-8")
    declared = dict(re.findall(r'^\s*p\("(\w+)",\s*([^)#]+?)\)', src, flags=re.M))
    assert float(declared["min_translation_m"]) == 0.3
    assert float(declared["min_rotation_deg"]) == 15.0
    assert int(declared["sync_queue_size"]) == 15
    assert float(declared["sync_slop"]) == 0.05
    assert declared["map_frame"].strip('"') == "map"
    assert declared["cam_rig_frame"].strip('"') == "cam_rig_link"
    assert declared["front_optical_frame"].strip('"') == "fisheye_front_optical_frame"
    assert declared["rear_optical_frame"].strip('"') == "fisheye_rear_optical_frame"
    assert declared["front_image_topic"].strip('"') == "/fisheye_front/image_raw"
    assert declared["rear_image_topic"].strip('"') == "/fisheye_rear/image_raw"
    # Section 2.2 의 토픽/서비스 이름
    for name in ('"/scan_coverage/markers"', '"/keyframe_capture/finalize"',
                 '"/exploration/complete"'):
        assert name in src
    assert "should_capture(" in src and "ApproximateTimeSynchronizer" in src


# --------------------------------------------------------------------------- #
# ScanCoverageVisualizer (Section 2.6 / [F-1])
# --------------------------------------------------------------------------- #
@pytest.fixture(scope="module")
def viz_mod():
    pytest.importorskip("visualization_msgs.msg")
    pytest.importorskip("geometry_msgs.msg")
    from dt_capture_bridge import marker_visualizer
    return marker_visualizer


@pytest.fixture(scope="module")
def Marker():
    return pytest.importorskip("visualization_msgs.msg").Marker


TRAJ = [(0.0, -3.0, 0.0), (0.4, -3.0, 0.0), (0.8, -2.8, 30.0), (0.9, -2.4, 90.0)]


def _filled(viz_mod, traj=TRAJ, **kwargs):
    viz = viz_mod.ScanCoverageVisualizer(**kwargs)
    for i, (x, y, yaw) in enumerate(traj):
        viz.add_keyframe(i, *rig_poses(x, y, yaw))
    return viz


def _xyz(points):
    return np.array([[p.x, p.y, p.z] for p in points])


def _by_ns(markers):
    out = {}
    for m in markers:
        out.setdefault(m.ns, []).append(m)
    return out


def test_api_signature_matches_section_2_6(viz_mod):
    cls = viz_mod.ScanCoverageVisualizer
    init = inspect.signature(cls.__init__).parameters
    assert list(init)[:3] == ["self", "frame_id", "frustum_depth"]
    assert init["frame_id"].default == "map"
    assert init["frustum_depth"].default == 0.25
    # 계약에 없는 인자는 전부 기본값이 있어야 한다 (Opus 쪽 호출이 깨지지 않게)
    assert all(p.default is not inspect.Parameter.empty for n, p in init.items() if n != "self")
    add = list(inspect.signature(cls.add_keyframe).parameters)
    assert add == ["self", "index", "T_map_cam_rig", "T_map_front_optical", "T_map_rear_optical"]
    assert list(inspect.signature(cls.build_marker_array).parameters) == ["self", "stamp"]
    assert list(inspect.signature(cls.clear).parameters) == ["self"]


def test_empty_visualizer_has_no_markers(viz_mod):
    viz = viz_mod.ScanCoverageVisualizer()
    assert len(viz.build_marker_array().markers) == 0


def test_all_markers_follow_the_contract(viz_mod, Marker):
    Time = pytest.importorskip("builtin_interfaces.msg").Time
    viz = _filled(viz_mod)
    stamp = Time(sec=42, nanosec=500)
    arr = viz.build_marker_array(stamp)
    assert type(arr).__name__ == "MarkerArray"
    assert len(arr.markers) >= 3
    seen = set()
    for m in arr.markers:
        assert m.header.frame_id == "map"
        assert m.header.stamp.sec == 42 and m.header.stamp.nanosec == 500
        assert m.ns in ("keyframes", "trajectory", "frustums")
        assert m.action == Marker.ADD
        assert (m.ns, m.id) not in seen, "ns + id 는 고유해야 한다"
        seen.add((m.ns, m.id))
        # RViz 가 그릴 수 있는 값인지
        q = m.pose.orientation
        assert math.isclose(math.sqrt(q.x**2 + q.y**2 + q.z**2 + q.w**2), 1.0)
        assert m.scale.x > 0.0
        assert m.color.a > 0.0 or all(c.a > 0.0 for c in m.colors)
        assert m.lifetime.sec == 0 and m.lifetime.nanosec == 0
        for p in m.points:
            assert all(math.isfinite(v) for v in (p.x, p.y, p.z))
    assert {ns for ns, _ in seen} == {"keyframes", "trajectory", "frustums"}


def test_keyframe_spheres_at_rig_positions_with_gradient(viz_mod, Marker):
    viz = _filled(viz_mod)
    groups = _by_ns(viz.build_marker_array().markers)
    spheres = groups["keyframes"]
    expected = np.array([rig_poses(*p)[0][:3, 3] for p in TRAJ])
    if len(spheres) == 1 and spheres[0].type == Marker.SPHERE_LIST:
        m = spheres[0]
        positions = _xyz(m.points)
        colors = [(c.r, c.g, c.b) for c in m.colors]
        assert len(m.colors) == len(m.points)
        assert m.scale.x > 0 and m.scale.y > 0 and m.scale.z > 0
    else:  # 키프레임마다 SPHERE 하나인 구현도 계약상 허용
        assert all(m.type == Marker.SPHERE for m in spheres)
        spheres.sort(key=lambda m: m.id)
        positions = np.array([[m.pose.position.x, m.pose.position.y, m.pose.position.z]
                              for m in spheres])
        colors = [(m.color.r, m.color.g, m.color.b) for m in spheres]
    assert np.allclose(positions, expected, atol=1e-9)
    # 인덱스 진행에 따른 그라데이션: 색이 전부 다르고 처음과 끝이 뚜렷이 다르다
    assert len(set(colors)) == len(TRAJ)
    assert np.linalg.norm(np.subtract(colors[0], colors[-1])) > 0.5
    assert all(0.0 <= v <= 1.0 for c in colors for v in c)


def test_trajectory_is_a_line_strip_in_index_order(viz_mod, Marker):
    # 순서를 섞어서 넣어도 index 순으로 이어져야 한다
    viz = viz_mod.ScanCoverageVisualizer()
    for i in (2, 0, 3, 1):
        viz.add_keyframe(i, *rig_poses(*TRAJ[i]))
    traj, = _by_ns(viz.build_marker_array().markers)["trajectory"]
    assert traj.type == Marker.LINE_STRIP
    expected = np.array([rig_poses(*p)[0][:3, 3] for p in TRAJ])
    assert np.allclose(_xyz(traj.points), expected, atol=1e-9)


def test_frustums_show_camera_position_and_optical_axis(viz_mod, Marker):
    depth = 0.25
    viz = _filled(viz_mod, frustum_depth=depth)
    frustums = _by_ns(viz.build_marker_array().markers)["frustums"]
    assert len(frustums) == 2
    assert all(m.type == Marker.LINE_LIST for m in frustums)
    front = next(m for m in frustums if m.id == viz_mod.FRUSTUM_ID_FRONT)
    rear = next(m for m in frustums if m.id == viz_mod.FRUSTUM_ID_REAR)
    # 전면 = 청록(cyan: g, b 높고 r 낮음), 후면 = 주황(orange: r 높고 b 낮음)
    assert front.color.r < 0.3 and front.color.g > 0.6 and front.color.b > 0.6
    assert rear.color.r > 0.8 and 0.3 < rear.color.g < 0.8 and rear.color.b < 0.3

    n = len(TRAJ)
    for marker, pose_idx in ((front, 1), (rear, 2)):
        pts = _xyz(marker.points)
        assert len(pts) % 2 == 0 and len(pts) % n == 0     # LINE_LIST: 점 2개 = 선분 1개
        per_kf = pts.reshape(n, -1, 3)
        for k, (x, y, yaw) in enumerate(TRAJ):
            T_opt = rig_poses(x, y, yaw)[pose_idx]
            centre, axis = T_opt[:3, 3], T_opt[:3, 2]
            seg = per_kf[k]
            # 꼭짓점(카메라 중심)이 선분 끝점에 들어 있다
            assert np.isclose(np.linalg.norm(seg - centre, axis=1), 0.0, atol=1e-9).sum() >= 4
            # 모든 점은 카메라 앞쪽 [0, depth] 에 있고, 가장 먼 점들은 정확히 depth 만큼 앞
            along = (seg - centre) @ axis
            assert along.min() >= -1e-9 and along.max() == pytest.approx(depth, abs=1e-9)
            # 밑면의 중심은 광축 위에 있다 (좌우 대칭)
            base = seg[np.isclose(along, depth)]
            lateral = (base - centre) - np.outer((base - centre) @ axis, axis)
            assert np.allclose((lateral @ T_opt[:3, 0]).sum() / len(base), 0.0, atol=1e-9)

    # 로봇이 +X 를 볼 때(yaw=0): 전면 프러스텀은 +X, 후면은 -X 로 뻗는다
    f0 = _xyz(front.points).reshape(n, -1, 3)[0]
    r0 = _xyz(rear.points).reshape(n, -1, 3)[0]
    assert f0[:, 0].max() == pytest.approx(TRAJ[0][0] + 0.03 + depth)
    assert r0[:, 0].min() == pytest.approx(TRAJ[0][0] - 0.03 - depth)


def test_frustum_up_marker_points_to_image_up(viz_mod):
    # 프러스텀의 "위쪽 표시"는 광학 -Y(영상의 위) = map +Z 쪽에 있어야 한다
    T_opt = rig_poses(0, 0, 0)[1]
    seg = viz_mod.frustum_segments(T_opt, 0.25)
    assert seg.shape == (20, 3)
    top = seg[np.argmax(seg[:, 2])]
    assert top[2] > T_opt[2, 3]
    rel = np.linalg.inv(T_opt) @ np.append(top, 1.0)
    assert rel[1] < 0 and abs(rel[0]) < 1e-9 and rel[2] == pytest.approx(0.25)


def test_readding_same_index_overwrites(viz_mod):
    viz = _filled(viz_mod)
    before = len(viz)
    viz.add_keyframe(1, *rig_poses(5.0, 5.0, 0.0))
    assert len(viz) == before == viz.num_keyframes
    traj, = _by_ns(viz.build_marker_array().markers)["trajectory"]
    assert np.allclose(_xyz(traj.points)[1][:2], [5.0, 5.0])


def test_single_keyframe_still_builds_all_namespaces(viz_mod):
    viz = viz_mod.ScanCoverageVisualizer()
    viz.add_keyframe(7, *rig_poses(1, 2, 3))
    groups = _by_ns(viz.build_marker_array().markers)
    assert set(groups) == {"keyframes", "trajectory", "frustums"}
    assert len(groups["frustums"]) == 2


def test_clear_removes_markers_from_rviz(viz_mod, Marker):
    viz = _filled(viz_mod)
    viz.clear()
    assert len(viz) == 0
    arr = viz.build_marker_array()
    # clear 직후에는 RViz 에 남은 마커를 지우는 DELETEALL 만 있어야 한다
    assert [m.action for m in arr.markers] == [Marker.DELETEALL]
    assert arr.markers[0].header.frame_id == "map"
    # 그 다음부터는 다시 빈 배열, 그리고 새 키프레임은 ADD 로만 구성
    assert len(viz.build_marker_array().markers) == 0
    viz.add_keyframe(0, *rig_poses(0, 0, 0))
    assert all(m.action == Marker.ADD for m in viz.build_marker_array().markers)


def test_custom_frame_id_and_limits(viz_mod):
    viz = _filled(viz_mod, traj=[(0.1 * i, 0.0, 0.0) for i in range(50)],
                  frame_id="odom", max_frustums=10)
    arr = viz.build_marker_array()
    assert {m.header.frame_id for m in arr.markers} == {"odom"}
    groups = _by_ns(arr.markers)
    # 프러스텀은 솎아 그리지만 궤적/구체는 전부 남는다
    assert len(groups["trajectory"][0].points) == 50
    for m in groups["frustums"]:
        assert len(m.points) == 10 * 20
    # 가장 최근 키프레임의 프러스텀은 항상 포함
    last_front = _xyz(groups["frustums"][0].points).reshape(10, 20, 3)[-1]
    assert np.allclose(last_front[0], rig_poses(4.9, 0.0, 0.0)[1][:3, 3])


def test_invalid_input_is_rejected(viz_mod):
    viz = viz_mod.ScanCoverageVisualizer()
    good = rig_poses(0, 0, 0)
    with pytest.raises(ValueError):
        viz.add_keyframe(0, np.eye(3), good[1], good[2])
    bad = good[1].copy()
    bad[0, 3] = np.nan
    with pytest.raises(ValueError):
        viz.add_keyframe(0, good[0], bad, good[2])
    assert len(viz) == 0
    for kwargs in ({"frustum_depth": 0.0}, {"frustum_half_fov_deg": 90.0}, {"max_frustums": 0}):
        with pytest.raises(ValueError):
            viz_mod.ScanCoverageVisualizer(**kwargs)
    # 중첩 리스트(keyframes.jsonl 에서 읽은 그대로)도 받는다
    viz.add_keyframe(0, *[T.tolist() for T in good])
    assert len(viz) == 1
