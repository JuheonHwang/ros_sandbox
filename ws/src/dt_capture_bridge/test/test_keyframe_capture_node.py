"""keyframe_capture_node: 영상 변환과, 노드를 프로세스 안에서 직접 구동한 세션 기록 검증.

노드 테스트는 executor 를 돌리지 않는다. TF 는 노드의 tf2 버퍼에 직접 넣고 동기화 콜백
(`_on_pair`)을 직접 부른다. 즉 다른 노드도, 토픽 통신도 필요 없다.

다만 `rclpy.init()` 은 DDS participant 를 만들기 때문에, 같은 머신에서 시뮬레이션이 돌고
있으면 그 그래프의 /tf, 영상, /exploration/complete 가 이 노드에 섞여 들어올 수 있다(반대로
이 노드의 /keyframe_capture/finalize 서비스가 그쪽에 보일 수도 있다). 그래서 전용
ROS_DOMAIN_ID 로 격리하고 영상 토픽 이름도 바꾼다.
"""

import json
import os
from types import SimpleNamespace

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
rclpy = pytest.importorskip("rclpy")
pytest.importorskip("message_filters")
pytest.importorskip("tf2_ros")
pytest.importorskip("sensor_msgs.msg")

from dt_capture_bridge import keyframe_capture_node as kcn  # noqa: E402
from dt_capture_bridge.pose_utils import matrix_to_quaternion_wxyz  # noqa: E402
from dtcb_helpers import (R_RIG_FRONT_OPTICAL, R_RIG_REAR_OPTICAL, T_RIG_FRONT_XYZ,  # noqa: E402
                          T_RIG_REAR_XYZ, rig_poses, se3, small_intrinsics_dict, textured_image)

TEST_DOMAIN_ID = 97
SIZE = 64

SECTION_2_5_KEYS = {
    "index", "stamp_sec", "front_image", "rear_image", "T_map_cam_rig", "T_map_front_optical",
    "T_map_rear_optical", "delta_translation_m", "delta_rotation_deg",
}


# --------------------------------------------------------------------------- #
# image_msg_to_cv2 (노드 없이)
# --------------------------------------------------------------------------- #
def _img(encoding, width, height, data, step=None, is_bigendian=0):
    return SimpleNamespace(encoding=encoding, width=width, height=height, data=data,
                           step=step if step is not None else len(data) // height,
                           is_bigendian=is_bigendian)


def test_rgb8_becomes_bgr():
    rgb = np.arange(2 * 3 * 3, dtype=np.uint8).reshape(2, 3, 3)
    out = kcn.image_msg_to_cv2(_img("rgb8", 3, 2, rgb.tobytes()))
    assert out.shape == (2, 3, 3) and out.dtype == np.uint8
    assert np.array_equal(out, rgb[..., ::-1])            # cv2.imwrite 는 BGR 을 기대한다
    bgr = kcn.image_msg_to_cv2(_img("bgr8", 3, 2, rgb.tobytes()))
    assert np.array_equal(bgr, rgb)


def test_row_padding_is_stripped():
    rgb = np.arange(2 * 3 * 3, dtype=np.uint8).reshape(2, 3, 3)
    padded = np.zeros((2, 12), np.uint8)                  # step 12 > 3 * 3
    padded[:, :9] = rgb.reshape(2, 9)
    out = kcn.image_msg_to_cv2(_img("rgb8", 3, 2, padded.tobytes(), step=12))
    assert np.array_equal(out, rgb[..., ::-1])
    # bytes 가 아닌 list / array 도 받는다
    out = kcn.image_msg_to_cv2(_img("rgb8", 3, 2, list(padded.tobytes()), step=12))
    assert np.array_equal(out, rgb[..., ::-1])


def test_mono_and_16bit():
    mono = np.arange(6, dtype=np.uint8).reshape(2, 3)
    assert np.array_equal(kcn.image_msg_to_cv2(_img("mono8", 3, 2, mono.tobytes())), mono)
    m16 = np.array([[1, 256, 65535], [2, 3, 4]], dtype=np.uint16)
    little = kcn.image_msg_to_cv2(_img("mono16", 3, 2, m16.astype("<u2").tobytes()))
    big = kcn.image_msg_to_cv2(_img("mono16", 3, 2, m16.astype(">u2").tobytes(), is_bigendian=1))
    assert little.dtype == np.uint16 and np.array_equal(little, m16)
    assert np.array_equal(big, m16)
    rgba = np.arange(2 * 2 * 4, dtype=np.uint8).reshape(2, 2, 4)
    out = kcn.image_msg_to_cv2(_img("rgba8", 2, 2, rgba.tobytes()))
    assert out.shape == (2, 2, 3) and np.array_equal(out, rgba[..., 2::-1])


def test_inconsistent_image_raises():
    with pytest.raises(ValueError):
        kcn.image_msg_to_cv2(_img("rgb8", 4, 4, bytes(10), step=12))
    with pytest.raises(ValueError):
        kcn.image_msg_to_cv2(_img("rgb8", 4, 2, bytes(16), step=8))   # step < width * 3


# --------------------------------------------------------------------------- #
# 노드를 직접 구동
# --------------------------------------------------------------------------- #
@pytest.fixture(scope="module")
def ros_context():
    try:
        rclpy.init(domain_id=TEST_DOMAIN_ID)
    except Exception as e:  # noqa: BLE001
        pytest.skip(f"rclpy.init 실패 (DDS 를 쓸 수 없는 환경): {e!r}")
    yield
    rclpy.try_shutdown()


@pytest.fixture
def intrinsics_yaml(tmp_path):
    yaml = pytest.importorskip("yaml")
    p = tmp_path / "fisheye_intrinsics.yaml"
    p.write_text(yaml.safe_dump({"fisheye_camera": small_intrinsics_dict(SIZE)}), encoding="utf-8")
    return p


def _make_node(session_dir, intrinsics_yaml, **extra):
    from rclpy.parameter import Parameter
    params = {
        "session_dir": str(session_dir),
        "intrinsics_path": str(intrinsics_yaml),
        "front_image_topic": "/dtcb_test/front/image_raw",
        "rear_image_topic": "/dtcb_test/rear/image_raw",
    }
    params.update(extra)
    try:
        return kcn.KeyframeCaptureNode(
            parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])
    except Exception as e:  # noqa: BLE001
        if "rmw" in repr(e).lower() or "dds" in repr(e).lower():
            pytest.skip(f"노드를 만들 수 없는 환경: {e!r}")
        raise


def _stamp(t):
    from builtin_interfaces.msg import Time
    sec = int(t)
    return Time(sec=sec, nanosec=int(round((t - sec) * 1e9)))


def _tf_msg(parent, child, T, t):
    from geometry_msgs.msg import TransformStamped
    msg = TransformStamped()
    msg.header.frame_id = parent
    msg.header.stamp = _stamp(t)
    msg.child_frame_id = child
    msg.transform.translation.x = float(T[0, 3])
    msg.transform.translation.y = float(T[1, 3])
    msg.transform.translation.z = float(T[2, 3])
    w, x, y, z = matrix_to_quaternion_wxyz(T[:3, :3])
    msg.transform.rotation.w, msg.transform.rotation.x = float(w), float(x)
    msg.transform.rotation.y, msg.transform.rotation.z = float(y), float(z)
    return msg


def _image_msg(seed, t, frame_id):
    from sensor_msgs.msg import Image
    bgr = textured_image(SIZE, seed)
    msg = Image()
    msg.header.stamp = _stamp(t)
    msg.header.frame_id = frame_id
    msg.height, msg.width = SIZE, SIZE
    msg.encoding = "rgb8"
    msg.is_bigendian = 0
    msg.step = SIZE * 3
    msg.data = bgr[..., ::-1].tobytes()
    return msg, bgr


def _set_static_rig(node):
    # Section 2.3: cam_rig_link -> *_optical_frame
    node.tf_buffer.set_transform_static(
        _tf_msg("cam_rig_link", "fisheye_front_optical_frame",
                se3(R_RIG_FRONT_OPTICAL, T_RIG_FRONT_XYZ), 0.0), "test")
    node.tf_buffer.set_transform_static(
        _tf_msg("cam_rig_link", "fisheye_rear_optical_frame",
                se3(R_RIG_REAR_OPTICAL, T_RIG_REAR_XYZ), 0.0), "test")


def _feed(node, t, x, y, yaw, seed, with_tf=True):
    """시각 t 에 로봇이 (x, y, yaw) 에 있을 때의 TF 와 영상 쌍을 노드에 넣는다."""
    if with_tf:
        node.tf_buffer.set_transform(
            _tf_msg("map", "cam_rig_link", rig_poses(x, y, yaw)[0], t), "test")
    # 실제 브릿지 영상의 frame_id 는 광학 프레임이 아니다 (알려진 제약): 노드는 헤더의
    # frame_id 가 아니라 파라미터의 프레임 이름으로 TF 를 조회해야 한다.
    front, front_bgr = _image_msg(seed, t, "dt_robot/base_footprint/fisheye_front")
    rear, rear_bgr = _image_msg(seed + 1000, t, "dt_robot/base_footprint/fisheye_rear")
    node._on_pair(front, rear)
    return front_bgr, rear_bgr


# (t, x, y, yaw, 캡처 기대)
STEPS = [
    (10.0, 0.00, -3.0, 0.0, True),     # 첫 프레임
    (10.5, 0.10, -3.0, 0.0, False),    # 0.10 m
    (11.0, 0.29, -3.0, 5.0, False),    # 0.29 m, 5 deg
    (11.5, 0.30, -3.0, 5.0, True),     # 0.30 m  -> 캡처 (경계 포함)
    (12.0, 0.35, -3.0, 19.9, False),   # 직전 키프레임에서 0.05 m, 14.9 deg
    (12.5, 0.35, -3.0, 20.0, True),    # 15.0 deg -> 캡처 (경계 포함)
    (13.0, 0.36, -3.0, 21.0, False),
    (13.5, 0.90, -2.8, 60.0, True),    # 둘 다 초과
]


def test_node_records_a_section_2_5_session(ros_context, tmp_path, intrinsics_yaml):
    session = tmp_path / "session"
    node = _make_node(session, intrinsics_yaml)
    try:
        assert node.min_translation_m == 0.3 and node.min_rotation_deg == 15.0
        # 시작하자마자 세션 디렉토리와 "recording" 상태의 메타가 생긴다
        assert (session / "images").is_dir()
        assert json.loads((session / "session_meta.json").read_text("utf-8"))["status"] == \
            "recording"
        _set_static_rig(node)
        sources = {}
        for i, (t, x, y, yaw, expect) in enumerate(STEPS):
            before = node.stats["keyframes_queued"]
            imgs = _feed(node, t, x, y, yaw, seed=i)
            captured = node.stats["keyframes_queued"] - before
            assert bool(captured) is expect, f"step {i}: {STEPS[i]}"
            if expect:
                sources[len(sources)] = (STEPS[i], imgs)

        ok, message = node.finalize("test")
        assert ok and "4 keyframes" in message
        # finalize 는 멱등이고, 그 뒤에 온 영상은 무시된다
        ok2, message2 = node.finalize("again")
        assert ok2 and "already finalized" in message2
        _feed(node, 20.0, 5.0, 5.0, 0.0, seed=99)
        assert node.stats["keyframes_queued"] == 4
    finally:
        node.destroy_node()

    # ---- keyframes.jsonl ----
    lines = (session / "keyframes.jsonl").read_text("utf-8").splitlines()
    assert len(lines) == 4
    prev_T = None
    for idx, line in enumerate(lines):
        kf = json.loads(line)
        (t, x, y, yaw, _), (front_bgr, rear_bgr) = sources[idx]
        assert set(kf) == SECTION_2_5_KEYS
        assert kf["index"] == idx
        assert kf["stamp_sec"] == pytest.approx(t, abs=1e-6)
        assert kf["front_image"] == f"images/{idx:06d}_front.png"
        assert kf["rear_image"] == f"images/{idx:06d}_rear.png"
        T_rig, T_front, T_rear = rig_poses(x, y, yaw)
        for key, expected in (("T_map_cam_rig", T_rig), ("T_map_front_optical", T_front),
                              ("T_map_rear_optical", T_rear)):
            M = np.array(kf[key])
            assert M.shape == (4, 4)
            assert np.allclose(M, expected, atol=1e-6), key
            assert np.allclose(M[3], [0, 0, 0, 1])
        # 후면 광학 프레임은 정말 뒤를 본다
        assert np.allclose(np.array(kf["T_map_rear_optical"])[:3, 2],
                           -np.array(kf["T_map_front_optical"])[:3, 2], atol=1e-6)
        if prev_T is None:
            assert kf["delta_translation_m"] == 0.0 and kf["delta_rotation_deg"] == 0.0
        else:
            assert kf["delta_translation_m"] == pytest.approx(
                np.linalg.norm(T_rig[:3, 3] - prev_T[:3, 3]), abs=1e-6)
            assert kf["delta_translation_m"] >= 0.3 - 1e-6 or \
                kf["delta_rotation_deg"] >= 15.0 - 1e-4
        prev_T = T_rig
        # ---- PNG: 무손실, 색 순서 보존 (rgb8 메시지 -> 파일을 BGR 로 읽으면 원본 BGR) ----
        for rel, src in ((kf["front_image"], front_bgr), (kf["rear_image"], rear_bgr)):
            saved = cv2.imread(str(session / rel), cv2.IMREAD_UNCHANGED)
            assert saved is not None and np.array_equal(saved, src), rel
    assert sorted(p.name for p in (session / "images").iterdir()) == sorted(
        f"{i:06d}_{c}.png" for i in range(4) for c in ("front", "rear"))   # 임시 파일이 남지 않음

    # ---- session_meta.json ----
    meta = json.loads((session / "session_meta.json").read_text("utf-8"))
    assert meta["status"] == "finalized" and meta["finalize_reason"] == "test"
    assert meta["num_keyframes"] == 4
    assert meta["intrinsics_path"] == str(intrinsics_yaml)
    assert meta["intrinsics"]["width"] == SIZE and meta["intrinsics"]["model"] == "equidistant"
    assert meta["parameters"]["min_translation_m"] == 0.3
    assert meta["parameters"]["min_rotation_deg"] == 15.0
    assert meta["frames"] == {"map_frame": "map", "cam_rig_frame": "cam_rig_link",
                              "front_optical_frame": "fisheye_front_optical_frame",
                              "rear_optical_frame": "fisheye_rear_optical_frame"}
    assert meta["first_stamp_sec"] == pytest.approx(10.0)
    assert meta["last_stamp_sec"] == pytest.approx(13.5)
    assert meta["stats"]["keyframes_written"] == 4 and meta["stats"]["write_errors"] == 0
    assert meta["stats"]["pairs_received"] == len(STEPS)
    assert meta["stats"]["pairs_motion_rejected"] == len(STEPS) - 4


def test_node_session_exports_and_verifies(ros_context, tmp_path, intrinsics_yaml):
    """노드가 쓴 세션 -> dataset_exporter -> reconstruct_runner 검증 (Phase 4 의 오프라인 절반)."""
    from dt_capture_bridge import dataset_exporter, reconstruct_runner
    session = tmp_path / "session"
    node = _make_node(session, intrinsics_yaml)
    try:
        _set_static_rig(node)
        for i, (t, x, y, yaw, _) in enumerate(STEPS):
            _feed(node, t, x, y, yaw, seed=i)
        node.finalize("test")
    finally:
        node.destroy_node()
    for mode in ("fisheye", "pinhole", "erp"):
        out = tmp_path / f"export_{mode}"
        res = dataset_exporter.export_dataset(str(session), None, str(out), mode=mode,
                                              pinhole_size=32, erp_width=64, erp_height=32)
        assert res["num_keyframes"] == 4
        report = reconstruct_runner.verify_dataset(out)
        assert report.ok, report.format_text()
        if mode == "fisheye":
            assert report.status_of("front_rear_rig") == reconstruct_runner.PASS


def test_node_drops_pairs_without_tf_and_keeps_running(ros_context, tmp_path, intrinsics_yaml):
    session = tmp_path / "session"
    node = _make_node(session, intrinsics_yaml)
    try:
        _set_static_rig(node)
        # map -> cam_rig_link 가 아직 없다 (SLAM 시작 전): 크래시 없이 버려야 한다
        _feed(node, 5.0, 0.0, 0.0, 0.0, seed=1, with_tf=False)
        assert node.stats["keyframes_queued"] == 0
        assert node.stats["pairs_dropped_tf"] == 1
        # TF 가 생기면 그때부터 정상 캡처
        _feed(node, 6.0, 0.0, 0.0, 0.0, seed=2)
        _feed(node, 7.0, 1.0, 0.0, 0.0, seed=3)
        assert node.stats["keyframes_queued"] == 2
        ok, _ = node.finalize("test")
        assert ok
    finally:
        node.destroy_node()
    lines = (session / "keyframes.jsonl").read_text("utf-8").splitlines()
    assert [json.loads(ln)["index"] for ln in lines] == [0, 1]
    meta = json.loads((session / "session_meta.json").read_text("utf-8"))
    assert meta["stats"]["pairs_dropped_tf"] == 1 and meta["num_keyframes"] == 2


def test_node_resumes_numbering_in_an_existing_session(ros_context, tmp_path, intrinsics_yaml):
    session = tmp_path / "session"
    for run, first_x in enumerate((0.0, 10.0)):
        node = _make_node(session, intrinsics_yaml)
        try:
            _set_static_rig(node)
            _feed(node, 10.0 + run, first_x, 0.0, 0.0, seed=run)
            _feed(node, 11.0 + run, first_x + 0.5, 0.0, 0.0, seed=run + 10)
            node.finalize("test")
        finally:
            node.destroy_node()
    lines = (session / "keyframes.jsonl").read_text("utf-8").splitlines()
    assert [json.loads(ln)["index"] for ln in lines] == [0, 1, 2, 3]   # 덮어쓰지 않고 이어 쓴다
    assert len(list((session / "images").iterdir())) == 8
    assert json.loads((session / "session_meta.json").read_text("utf-8"))["num_keyframes"] == 4


def test_node_custom_thresholds_and_empty_session_dir(ros_context, tmp_path, intrinsics_yaml,
                                                      monkeypatch):
    # session_dir 가 빈 문자열이면 ~/dt_sessions/<시각> (HOME 을 tmp 로 돌려서 확인)
    monkeypatch.setenv("HOME", str(tmp_path / "home"))
    node = _make_node("", intrinsics_yaml, min_translation_m=1.0, min_rotation_deg=90.0,
                      publish_markers=False)
    try:
        assert os.path.dirname(node.session_dir) == str(tmp_path / "home" / "dt_sessions")
        _set_static_rig(node)
        _feed(node, 1.0, 0.0, 0.0, 0.0, seed=0)
        _feed(node, 2.0, 0.9, 0.0, 80.0, seed=1)      # 기본 임계값이면 캡처, 여기서는 아님
        _feed(node, 3.0, 1.0, 0.0, 80.0, seed=2)      # 1.0 m
        assert node.stats["keyframes_queued"] == 2
        node.finalize("test")
    finally:
        node.destroy_node()


def test_concurrent_finalize_runs_once(ros_context, tmp_path, intrinsics_yaml, monkeypatch):
    """REVIEW_REPORT A-4: 드레인 중에 들어온 두 번째 finalize 는 기다렸다가 같은 결과를 받는다."""
    import threading
    import time

    import cv2

    real_imwrite = cv2.imwrite

    def slow_imwrite(*a, **k):                      # 큐 드레인이 ~1 s 걸리게 한다
        time.sleep(0.15)
        return real_imwrite(*a, **k)

    monkeypatch.setattr(cv2, "imwrite", slow_imwrite)
    session = tmp_path / "session"
    node = _make_node(session, intrinsics_yaml)
    meta_writes = []
    real_write_meta = node._write_meta

    def counting_write_meta(*a, **k):
        if k.get("status") == "finalized":
            meta_writes.append(k.get("reason"))
        return real_write_meta(*a, **k)

    node._write_meta = counting_write_meta
    results, errors = {}, []

    def call(name):
        try:
            results[name] = node.finalize(name)
        except Exception as e:  # noqa: BLE001
            errors.append(repr(e))

    try:
        _set_static_rig(node)
        for i in range(3):
            _feed(node, 10.0 + i, 1.0 * i, 0.0, 0.0, seed=i)
        threads = [threading.Thread(target=call, args=(n,)) for n in ("a", "b", "c")]
        threads[0].start()
        time.sleep(0.2)                             # a 가 queue.join() 에서 기다리는 중
        assert node._finalizing and not node._finalized
        threads[1].start()
        threads[2].start()
        for t in threads:
            t.join(timeout=30.0)
        assert not any(t.is_alive() for t in threads), "finalize 가 교착 상태"
        assert not errors, errors
        assert all(ok for ok, _ in results.values()), results
        assert meta_writes == ["a"], f"메타가 {len(meta_writes)}번 기록됨"
        base = results["a"][1]
        assert results["b"][1] == results["c"][1] == f"already finalized: {base}"
        assert node._queue.empty(), "종료된 워커 큐에 센티넬이 남음"
        assert not node._worker.is_alive()
    finally:
        node.destroy_node()
    lines = (session / "keyframes.jsonl").read_text("utf-8").splitlines()
    meta = json.loads((session / "session_meta.json").read_text("utf-8"))
    assert len(lines) == 3 and meta["num_keyframes"] == 3
    assert meta["status"] == "finalized" and meta["finalize_reason"] == "a"


# --------------------------------------------------------------------------- #
# 종료 시그널 (Section 4 Stage 1 체크리스트 4: SIGINT·큐 플러시)
# --------------------------------------------------------------------------- #
_SIGINT_SCRIPT = r"""
import os, signal, sys, time
sys.path.insert(0, sys.argv[1])
import cv2, numpy as np, rclpy
from rclpy.parameter import Parameter
from dt_capture_bridge import keyframe_capture_node as kcn
sys.path.insert(0, sys.argv[2])
import test_keyframe_capture_node as helpers

session, intrinsics = sys.argv[3], sys.argv[4]
real_imwrite = cv2.imwrite
def slow_imwrite(*a, **k):          # 디스크가 느린 상황: PNG 한 장에 0.3 s
    time.sleep(0.3)
    return real_imwrite(*a, **k)
cv2.imwrite = slow_imwrite

def fake_spin(node, *a, **k):
    helpers._set_static_rig(node)
    for i in range(3):               # 키프레임 3개 = PNG 6장 ~ 1.8 s 분량이 큐에 쌓인다
        helpers._feed(node, 10.0 + i, 1.0 * i, 0.0, 0.0, seed=i)
    print("QUEUED", node.stats["keyframes_queued"], flush=True)
    os.kill(os.getpid(), signal.SIGINT)      # 첫 번째 SIGINT (터미널 Ctrl-C)
    time.sleep(5.0)                          # 여기서 KeyboardInterrupt 로 빠져나간다
rclpy.spin = fake_spin

real_init = rclpy.init
rclpy.init = lambda args=None, **k: real_init(args=args, domain_id=helpers.TEST_DOMAIN_ID)
real_node = kcn.KeyframeCaptureNode
kcn.KeyframeCaptureNode = lambda: real_node(parameter_overrides=[
    Parameter("session_dir", value=session), Parameter("intrinsics_path", value=intrinsics),
    Parameter("front_image_topic", value="/dtcb_test/front/image_raw"),
    Parameter("rear_image_topic", value="/dtcb_test/rear/image_raw")])
kcn.main()
"""


def test_second_sigint_during_finalize_does_not_lose_keyframes(tmp_path, intrinsics_yaml):
    """`ros2 launch ... ` + Ctrl-C 를 흉내 낸다: SIGINT 직후(0.5 s 뒤) SIGINT 가 한 번 더 온다."""
    import signal
    import subprocess
    import sys
    import time
    from pathlib import Path

    session = tmp_path / "session"
    test_dir = Path(__file__).resolve().parent
    env = dict(os.environ, ROS_LOG_DIR=str(tmp_path / "ros_log"), PYTHONDONTWRITEBYTECODE="1")
    proc = subprocess.Popen(
        [sys.executable, "-c", _SIGINT_SCRIPT, str(test_dir.parent), str(test_dir),
         str(session), str(intrinsics_yaml)],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env,
        start_new_session=True)
    try:
        line = ""
        deadline = time.monotonic() + 60.0
        while "QUEUED" not in line and time.monotonic() < deadline:
            line = proc.stdout.readline()
            if not line and proc.poll() is not None:
                break
        if "QUEUED 3" not in line:
            proc.kill()
            pytest.skip(f"자식 프로세스에서 노드를 띄우지 못함: {line!r} {proc.stdout.read()[-500:]}")
        time.sleep(0.5)                       # finalize 가 queue.join() 에서 기다리는 중
        proc.send_signal(signal.SIGINT)       # 두 번째 SIGINT (launch 가 전달한 것)
        out, _ = proc.communicate(timeout=60.0)
    finally:
        if proc.poll() is None:
            proc.kill()
    lines = (session / "keyframes.jsonl").read_text("utf-8").splitlines()
    meta = json.loads((session / "session_meta.json").read_text("utf-8"))
    assert len(lines) == 3, f"큐에 있던 키프레임이 유실됨 ({len(lines)}/3)\n{out[-800:]}"
    assert meta["status"] == "finalized" and meta["num_keyframes"] == 3
    assert "Traceback" not in out, out[-800:]
