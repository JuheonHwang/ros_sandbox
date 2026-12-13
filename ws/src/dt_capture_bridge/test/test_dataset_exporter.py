"""E2E: 합성 세션 -> dataset_exporter (fisheye / pinhole / erp) -> reconstruct_runner 검증.

세 부분으로 되어 있다.
1. 내보낸 파일을 이 테스트가 직접 파싱해서 계획서([O-4])의 포맷·좌표 규약과 대조한다
   (exporter 와 verifier 가 같은 오해를 공유해도 잡히도록 verifier 를 거치지 않는다).
2. `reconstruct_runner.verify_dataset` 이 세 모드의 정상 export 를 모두 통과시키는지.
3. export 를 일부러 망가뜨렸을 때 verifier 가 해당 검사를 FAIL 로 잡는지 (음성 케이스).
"""

import json
import math
import shutil
from pathlib import Path

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")

from dt_capture_bridge import dataset_exporter as de  # noqa: E402
from dt_capture_bridge import reconstruct_runner as rr  # noqa: E402
from dtcb_helpers import (DEFAULT_TRAJECTORY, SPEC_INTRINSICS, rig_poses, rot_z,  # noqa: E402
                          se3, small_intrinsics_dict, write_session)

SIZE = 128
N_KF = len(DEFAULT_TRAJECTORY)
GL_FLIP = np.diag([1.0, -1.0, -1.0, 1.0])


# --------------------------------------------------------------------------- #
# 독립 파서 (COLMAP 문서의 텍스트 포맷 정의를 그대로 따른다)
# --------------------------------------------------------------------------- #
def read_colmap_cameras(path):
    cams = {}
    for line in Path(path).read_text("utf-8").splitlines():
        if not line.strip() or line.startswith("#"):
            continue
        tok = line.split()
        cams[int(tok[0])] = {"model": tok[1], "width": int(tok[2]), "height": int(tok[3]),
                             "params": [float(v) for v in tok[4:]]}
    return cams


def read_colmap_images(path):
    """2줄 포맷: 영상 줄 다음 줄은 무조건 POINTS2D 줄(비어 있을 수 있음)."""
    lines = [ln for ln in Path(path).read_text("utf-8").split("\n")]
    data = [ln for ln in lines if not ln.startswith("#")]
    if data and data[-1] == "":
        data = data[:-1]            # 파일 끝 개행
    assert len(data) % 2 == 0, "images.txt 는 영상 1장당 정확히 2줄이어야 한다"
    images = []
    for head, points in zip(data[0::2], data[1::2]):
        tok = head.split()
        assert len(tok) == 10, head
        assert points.strip() == "", "POINTS2D 줄은 비어 있어야 한다 (특징점 없음)"
        images.append({"image_id": int(tok[0]), "q": np.array([float(v) for v in tok[1:5]]),
                       "t": np.array([float(v) for v in tok[5:8]]),
                       "camera_id": int(tok[8]), "name": tok[9]})
    return images


def quat_wxyz_to_R(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def colmap_c2w(im):
    R = quat_wxyz_to_R(im["q"])
    T = np.eye(4)
    T[:3, :3] = R.T
    T[:3, 3] = -R.T @ im["t"]
    return T


# --------------------------------------------------------------------------- #
# fixture: 세션 1개 + 모드별 export (모듈 범위로 한 번만 만든다)
# --------------------------------------------------------------------------- #
@pytest.fixture(scope="module")
def session(tmp_path_factory):
    d = tmp_path_factory.mktemp("dt_session") / "session"
    keyframes = write_session(d, size=SIZE)
    return d, keyframes


@pytest.fixture(scope="module")
def exports(session, tmp_path_factory):
    session_dir, _ = session
    root = tmp_path_factory.mktemp("dt_exports")
    out = {}
    out["fisheye"] = de.export_dataset(str(session_dir), None, str(root / "fisheye"),
                                       mode="fisheye")
    out["pinhole"] = de.export_dataset(str(session_dir), None, str(root / "pinhole"),
                                       mode="pinhole", pinhole_size=64)
    out["erp"] = de.export_dataset(str(session_dir), None, str(root / "erp"), mode="erp",
                                   erp_width=128, erp_height=64)
    return {k: (Path(v["output_dir"]), v) for k, v in out.items()}


@pytest.fixture
def broken(exports, tmp_path):
    """정상 export 의 복사본을 돌려준다: `broken('fisheye')` -> Path (마음대로 망가뜨려도 됨)."""
    count = iter(range(100))

    def _copy(mode):
        dst = tmp_path / f"broken_{mode}_{next(count)}"
        shutil.copytree(exports[mode][0], dst, symlinks=True)
        return dst
    return _copy


def _report(path, **kwargs):
    rep = rr.verify_dataset(path, **kwargs)
    return rep, {c.name: c.status for c in rep.checks}


# --------------------------------------------------------------------------- #
# 1. 포맷·좌표 규약 (독립 검증)
# --------------------------------------------------------------------------- #
def test_fisheye_layout(exports):
    out, res = exports["fisheye"]
    assert res["mode"] == "fisheye"
    assert res["formats"] == ["colmap", "nerfstudio"]
    assert res["num_keyframes"] == N_KF and res["num_images"] == 2 * N_KF
    assert res["num_skipped_images"] == 0
    names = sorted(p.name for p in (out / "images").iterdir())
    assert names == sorted(f"{i:06d}_{c}.png" for i in range(N_KF) for c in ("front", "rear"))
    for f in ("colmap/sparse/0/cameras.txt", "colmap/sparse/0/images.txt",
              "colmap/sparse/0/points3D.txt", "transforms.json", "export_meta.json"):
        assert (out / f).is_file(), f
    # colmap/images 는 원본 영상을 가리킨다 (심볼릭 링크 또는 복사)
    assert sorted(p.name for p in (out / "colmap" / "images").iterdir()) == names
    # 세션은 건드리지 않는다
    assert json.loads((out / "export_meta.json").read_text("utf-8"))["mode"] == "fisheye"


def test_fisheye_cameras_txt_is_opencv_fisheye(exports):
    out, _ = exports["fisheye"]
    cams = read_colmap_cameras(out / "colmap/sparse/0/cameras.txt")
    intr = small_intrinsics_dict(SIZE)
    assert len(cams) in (1, 2)       # 전/후면 공유 또는 개별 camera_id
    for cam in cams.values():
        assert cam["model"] == "OPENCV_FISHEYE"
        assert (cam["width"], cam["height"]) == (SIZE, SIZE)
        # w h fx fy cx cy k1 k2 k3 k4
        assert cam["params"] == pytest.approx(
            [intr["fx"], intr["fy"], intr["cx"], intr["cy"], 0, 0, 0, 0], abs=1e-9)


def test_fisheye_images_txt_poses_match_session(exports, session):
    out, _ = exports["fisheye"]
    _, keyframes = session
    cams = read_colmap_cameras(out / "colmap/sparse/0/cameras.txt")
    images = read_colmap_images(out / "colmap/sparse/0/images.txt")
    assert len(images) == 2 * N_KF
    assert sorted(im["image_id"] for im in images) == list(range(1, 2 * N_KF + 1))
    by_name = {im["name"]: im for im in images}
    for kf in keyframes:
        for cam, key in (("front", "T_map_front_optical"), ("rear", "T_map_rear_optical")):
            im = by_name[f"{kf['index']:06d}_{cam}.png"]
            assert im["camera_id"] in cams
            assert (out / "colmap" / "images" / im["name"]).is_file()
            q, t = im["q"], im["t"]
            assert abs(np.linalg.norm(q) - 1.0) < 1e-9
            assert q[0] >= 0.0
            T_expected = kf[key]
            C, forward = T_expected[:3, 3], T_expected[:3, 2]
            R = quat_wxyz_to_R(q)                      # world -> camera
            assert np.allclose(R @ C + t, 0.0, atol=1e-9)      # tvec = -R C
            assert np.allclose(R[2], forward, atol=1e-9)       # 카메라 z 행 = map 에서의 광축
            assert np.allclose(colmap_c2w(im), T_expected, atol=1e-9)
            # map 에서 위쪽(+Z)에 있는 점은 영상 위쪽(y_cam < 0)
            assert (R @ (C + [0, 0, 1.0]) + t)[1] == pytest.approx(-1.0)


def test_points3d_txt_is_header_only(exports):
    out, _ = exports["fisheye"]
    lines = (out / "colmap/sparse/0/points3D.txt").read_text("utf-8").splitlines()
    assert lines and all(ln.startswith("#") for ln in lines)
    assert "POINT3D_ID" in lines[1]


def test_fisheye_transforms_json(exports, session):
    out, _ = exports["fisheye"]
    _, keyframes = session
    tj = json.loads((out / "transforms.json").read_text("utf-8"))
    intr = small_intrinsics_dict(SIZE)
    assert tj["camera_model"] == "OPENCV_FISHEYE"
    assert (tj["w"], tj["h"]) == (SIZE, SIZE)
    assert tj["fl_x"] == pytest.approx(intr["fx"]) and tj["fl_y"] == pytest.approx(intr["fy"])
    assert tj["cx"] == pytest.approx(intr["cx"]) and tj["cy"] == pytest.approx(intr["cy"])
    assert [tj[k] for k in ("k1", "k2", "k3", "k4")] == [0.0, 0.0, 0.0, 0.0]
    assert len(tj["frames"]) == 2 * N_KF
    by_path = {f["file_path"]: f for f in tj["frames"]}
    for kf in keyframes:
        for cam, key in (("front", "T_map_front_optical"), ("rear", "T_map_rear_optical")):
            fr = by_path[f"images/{kf['index']:06d}_{cam}.png"]
            assert (out / fr["file_path"]).is_file()
            M = np.array(fr["transform_matrix"])
            assert M.shape == (4, 4)
            T_opt = kf[key]
            # OpenGL c2w = 광학 c2w @ diag(1, -1, -1, 1)
            assert np.allclose(M, T_opt @ GL_FLIP, atol=1e-12)
            assert np.allclose(-M[:3, 2], T_opt[:3, 2])        # -Z 가 시선
            assert np.allclose(M[:3, 1], [0, 0, 1], atol=1e-9)  # +Y 가 위 = map +Z
            assert np.linalg.det(M[:3, :3]) == pytest.approx(1.0)
            if "mask_path" in fr:
                assert (out / fr["mask_path"]).is_file()


def test_fisheye_mask_is_the_image_circle(exports):
    out, _ = exports["fisheye"]
    mask = cv2.imread(str(out / "masks" / "fisheye_mask.png"), cv2.IMREAD_UNCHANGED)
    assert mask.shape == (SIZE, SIZE) and set(np.unique(mask)) == {0, 255}
    assert mask[SIZE // 2, SIZE // 2] == 255 and mask[0, 0] == 0 and mask[-1, -1] == 0
    # 200 deg 원은 정사각형에 내접: 면적비 ~ pi/4
    assert (mask == 255).mean() == pytest.approx(math.pi / 4, abs=0.02)


def test_colmap_and_transforms_agree(exports):
    out, _ = exports["fisheye"]
    images = {im["name"]: im for im in read_colmap_images(out / "colmap/sparse/0/images.txt")}
    tj = json.loads((out / "transforms.json").read_text("utf-8"))
    for fr in tj["frames"]:
        T_colmap = colmap_c2w(images[Path(fr["file_path"]).name])
        assert np.allclose(np.array(fr["transform_matrix"]) @ GL_FLIP, T_colmap, atol=1e-9)


def test_pinhole_export(exports, session):
    out, res = exports["pinhole"]
    _, keyframes = session
    n_views = len(res["pinhole_views"])
    assert n_views == 5
    assert res["num_images"] == N_KF * 2 * n_views
    cams = read_colmap_cameras(out / "colmap/sparse/0/cameras.txt")
    assert len(cams) == 1
    cam = next(iter(cams.values()))
    assert cam["model"] == "PINHOLE"
    assert (cam["width"], cam["height"]) == (64, 64)
    assert cam["params"] == pytest.approx([32.0, 32.0, 32.0, 32.0])   # 90 deg: f = w/2
    tj = json.loads((out / "transforms.json").read_text("utf-8"))
    assert tj["camera_model"] == "PINHOLE"
    assert (tj["w"], tj["h"]) == (64, 64)
    assert [tj[k] for k in ("fl_x", "fl_y", "cx", "cy")] == pytest.approx([32.0] * 4)
    assert not any(k in tj for k in ("k1", "k2", "k3", "k4"))

    images = {im["name"]: im for im in read_colmap_images(out / "colmap/sparse/0/images.txt")}
    assert len(images) == res["num_images"]
    meta_frames = {Path(f["file_path"]).name: f for f in res["frames"]}
    kf_by_index = {k["index"]: k for k in keyframes}
    for name, im in images.items():
        img = cv2.imread(str(out / "images" / name), cv2.IMREAD_UNCHANGED)
        assert img.shape[:2] == (64, 64)
        fr = meta_frames[name]
        kf = kf_by_index[fr["keyframe_index"]]
        T_fish = kf["T_map_front_optical" if fr["camera"] == "front" else "T_map_rear_optical"]
        T_view = colmap_c2w(im)
        # 가상 뷰는 어안과 같은 위치에서 방향만 다르다
        assert np.allclose(T_view[:3, 3], T_fish[:3, 3], atol=1e-9)
        cos_off = float(T_view[:3, 2] @ T_fish[:3, 2])
        off = math.degrees(math.acos(max(-1.0, min(1.0, cos_off))))
        expected_off = math.degrees(math.acos(
            math.cos(math.radians(fr["yaw_deg"])) * math.cos(math.radians(fr["pitch_deg"]))))
        assert off == pytest.approx(expected_off, abs=1e-6)
        # +yaw 는 어안 영상의 오른쪽(+X), +pitch 는 위(-Y)
        if fr["yaw_deg"] > 0:
            assert T_view[:3, 2] @ T_fish[:3, 0] > 0.5
        if fr["yaw_deg"] < 0:
            assert T_view[:3, 2] @ T_fish[:3, 0] < -0.5
        if fr["pitch_deg"] > 0:
            assert T_view[:3, 2] @ T_fish[:3, 1] < -0.5
    # view 0 은 정면: 포즈가 어안과 같다
    assert np.allclose(colmap_c2w(images["000000_front_v0.png"]),
                       keyframes[0]["T_map_front_optical"], atol=1e-9)


def test_erp_export(exports, session):
    out, res = exports["erp"]
    _, keyframes = session
    # COLMAP 에는 등장방형 모델이 없다 -> transforms.json 만
    assert res["formats"] == ["nerfstudio"]
    assert not (out / "colmap").exists()
    tj = json.loads((out / "transforms.json").read_text("utf-8"))
    assert tj["camera_model"] == "EQUIRECTANGULAR"
    assert (tj["w"], tj["h"]) == (128, 64)
    assert len(tj["frames"]) == N_KF
    for kf, fr in zip(keyframes, sorted(tj["frames"], key=lambda f: f["file_path"])):
        assert fr["file_path"] == f"images/{kf['index']:06d}_erp.png"
        img = cv2.imread(str(out / fr["file_path"]), cv2.IMREAD_UNCHANGED)
        assert img.shape[:2] == (64, 128)
        assert img.reshape(-1, img.shape[-1]).max(axis=1).min() > 0     # 전 방향이 채워짐
        M = np.array(fr["transform_matrix"])
        T_rig = kf["T_map_cam_rig"]
        assert np.allclose(M[:3, 3], T_rig[:3, 3], atol=1e-12)     # 파노라마 중심 = cam_rig
        assert np.allclose(-M[:3, 2], T_rig[:3, 0], atol=1e-12)    # 영상 가운데 = 로봇 전방
        assert np.allclose(M[:3, 1], T_rig[:3, 2], atol=1e-12)     # 위 = rig +Z
        assert np.allclose(M[:3, 0], -T_rig[:3, 1], atol=1e-12)    # 영상 오른쪽 = 로봇 오른쪽
        assert np.linalg.det(M[:3, :3]) == pytest.approx(1.0)


def test_export_with_real_spec_intrinsics(tmp_path, spec_intrinsics_yaml):
    """저장소의 실제 fisheye_intrinsics.yaml(1024x1024)로 한 번 돌려 본다."""
    pytest.importorskip("yaml")
    session_dir = tmp_path / "session"
    write_session(session_dir, trajectory=DEFAULT_TRAJECTORY[:2], intrinsics=SPEC_INTRINSICS)
    res = de.export_dataset(str(session_dir), str(spec_intrinsics_yaml), str(tmp_path / "out"))
    cams = read_colmap_cameras(tmp_path / "out/colmap/sparse/0/cameras.txt")
    for cam in cams.values():
        assert (cam["model"], cam["width"], cam["height"]) == ("OPENCV_FISHEYE", 1024, 1024)
        assert cam["params"] == [293.354396, 293.354396, 512.0, 512.0, 0.0, 0.0, 0.0, 0.0]
    assert res["intrinsics"]["path"] == str(spec_intrinsics_yaml)
    rep, status = _report(tmp_path / "out", expected_size=(1024, 1024))
    assert rep.ok, rep.format_text()
    assert status["front_rear_rig"] == rr.PASS


# --------------------------------------------------------------------------- #
# exporter 의 입력 처리
# --------------------------------------------------------------------------- #
def test_load_session_skips_bad_lines(tmp_path, caplog):
    session_dir = tmp_path / "session"
    write_session(session_dir, size=32, trajectory=DEFAULT_TRAJECTORY[:3])
    kf_path = session_dir / "keyframes.jsonl"
    good = kf_path.read_text("utf-8").splitlines()
    non_rigid = json.loads(good[1])
    non_rigid["index"] = 50
    non_rigid["T_map_cam_rig"][0][0] = 2.0
    duplicate = json.loads(good[0])
    truncated = good[2][: len(good[2]) // 2]             # 쓰다 만 줄 (전원 차단 등)
    kf_path.write_text("\n".join(
        [good[2], good[0], "", "not json", json.dumps(non_rigid), json.dumps(duplicate),
         good[1], truncated]) + "\n", encoding="utf-8")
    meta, kfs = de.load_session(str(session_dir))
    assert [k["index"] for k in kfs] == [0, 1, 2]            # index 순 정렬, 불량 3줄 제외
    assert all(isinstance(k["T_map_cam_rig"], np.ndarray) for k in kfs)
    assert meta["status"] == "finalized"


def test_load_session_requires_keyframes_file(tmp_path):
    (tmp_path / "empty").mkdir()
    with pytest.raises(FileNotFoundError):
        de.load_session(str(tmp_path / "empty"))


def test_export_refuses_empty_or_unsafe_targets(tmp_path):
    session_dir = tmp_path / "session"
    write_session(session_dir, size=32, trajectory=DEFAULT_TRAJECTORY[:2])
    with pytest.raises(ValueError):
        de.export_dataset(str(session_dir), None, str(session_dir))      # 세션 위에 덮어쓰기
    with pytest.raises(ValueError):
        de.export_dataset(str(session_dir), None, str(tmp_path / "o"), mode="cubemap")
    with pytest.raises(ValueError):
        de.export_dataset(str(session_dir), None, str(tmp_path / "o"), formats="ply")
    # 남의 파일이 들어 있는 images/ 는 --overwrite 없이는 건드리지 않는다
    foreign = tmp_path / "foreign"
    (foreign / "images").mkdir(parents=True)
    (foreign / "images" / "keep.png").write_bytes(b"x")
    with pytest.raises(FileExistsError):
        de.export_dataset(str(session_dir), None, str(foreign))
    assert (foreign / "images" / "keep.png").is_file()
    # 키프레임이 없는 세션
    (session_dir / "keyframes.jsonl").write_text("", encoding="utf-8")
    with pytest.raises(ValueError):
        de.export_dataset(str(session_dir), None, str(tmp_path / "o2"))


def test_missing_source_image_is_skipped_and_counted(tmp_path):
    session_dir = tmp_path / "session"
    write_session(session_dir, size=32, trajectory=DEFAULT_TRAJECTORY[:3])
    (session_dir / "images" / "000001_rear.png").unlink()
    res = de.export_dataset(str(session_dir), None, str(tmp_path / "out"))
    assert res["num_images"] == 5 and res["num_skipped_images"] == 1
    names = {im["name"] for im in read_colmap_images(tmp_path / "out/colmap/sparse/0/images.txt")}
    assert "000001_rear.png" not in names and "000001_front.png" in names
    # 짝이 없는 키프레임이 있어도 export 자체는 유효한 데이터셋이다
    rep, _ = _report(tmp_path / "out")
    assert not any(c.status == rr.FAIL and c.name != "front_rear_rig" for c in rep.checks), \
        rep.format_text()


def test_image_size_must_match_intrinsics(tmp_path):
    session_dir = tmp_path / "session"
    write_session(session_dir, size=32, trajectory=DEFAULT_TRAJECTORY[:2],
                  intrinsics=small_intrinsics_dict(64))        # 영상은 64, 아래에서 32 로 바꿈
    for p in (session_dir / "images").iterdir():
        cv2.imwrite(str(p), np.full((32, 32, 3), 90, np.uint8))
    with pytest.raises(ValueError):
        de.export_dataset(str(session_dir), None, str(tmp_path / "out"))


def test_intrinsics_resolution_order(tmp_path, spec_intrinsics_yaml):
    pytest.importorskip("yaml")
    recorded = small_intrinsics_dict(64)
    # 1) 명시한 경로가 최우선
    intr, path, _ = de.resolve_intrinsics(str(spec_intrinsics_yaml), {"intrinsics": recorded})
    assert intr.width == 1024 and path == str(spec_intrinsics_yaml)
    # 2) session_meta 의 경로 (파일이 있을 때)
    intr, _, src = de.resolve_intrinsics(None, {"intrinsics_path": str(spec_intrinsics_yaml),
                                                "intrinsics": recorded})
    assert intr.width == 1024 and "intrinsics_path" in src
    # 3) 그 파일이 없으면 session_meta 에 기록된 값
    intr, _, src = de.resolve_intrinsics(None, {"intrinsics_path": str(tmp_path / "gone.yaml"),
                                                "intrinsics": recorded})
    assert intr.width == 64
    # 4) 아무것도 없으면 Section 2.4 기본값
    intr, path, _ = de.resolve_intrinsics(None, {})
    assert intr.to_dict() == {**SPEC_INTRINSICS, "valid_fov_deg": None} and path is None


def test_formats_argument(tmp_path):
    session_dir = tmp_path / "session"
    write_session(session_dir, size=32, trajectory=DEFAULT_TRAJECTORY[:2])
    res = de.export_dataset(str(session_dir), None, str(tmp_path / "ns"), formats="nerfstudio")
    assert res["formats"] == ["nerfstudio"]
    assert (tmp_path / "ns/transforms.json").is_file() and not (tmp_path / "ns/colmap").exists()
    res = de.export_dataset(str(session_dir), None, str(tmp_path / "cm"), formats=["colmap"])
    assert res["formats"] == ["colmap"]
    assert not (tmp_path / "cm/transforms.json").exists()
    assert (tmp_path / "cm/colmap/sparse/0/images.txt").is_file()
    for d in ("ns", "cm"):
        rep, _ = _report(tmp_path / d)
        assert rep.ok, rep.format_text()


def test_reexport_replaces_previous_export(tmp_path):
    session_dir = tmp_path / "session"
    write_session(session_dir, size=32, trajectory=DEFAULT_TRAJECTORY[:2])
    out = tmp_path / "out"
    de.export_dataset(str(session_dir), None, str(out), mode="pinhole", pinhole_size=16)
    assert len(list((out / "images").iterdir())) == 20
    # 같은 디렉토리에 다른 모드로 다시 내보내면 이전 영상이 섞여 남지 않는다
    de.export_dataset(str(session_dir), None, str(out), mode="fisheye")
    assert len(list((out / "images").iterdir())) == 4
    rep, _ = _report(out)
    assert rep.ok and rep.mode == "fisheye", rep.format_text()


def test_cli_main(tmp_path, capsys):
    session_dir = tmp_path / "session"
    write_session(session_dir, size=32, trajectory=DEFAULT_TRAJECTORY[:2])
    rc = de.main(["--session-dir", str(session_dir), "--output-dir", str(tmp_path / "out"),
                  "--formats", "colmap,nerfstudio", "--mode", "fisheye"])
    assert rc == 0
    summary = json.loads(capsys.readouterr().out)
    assert summary["num_keyframes"] == 2 and summary["num_images"] == 4
    assert Path(summary["output_dir"]) == tmp_path / "out"
    # --output-dir 를 생략하면 <session-dir>/export_<mode>
    assert de.main(["--session-dir", str(session_dir), "--mode", "erp",
                    "--erp-width", "64", "--erp-height", "32"]) == 0
    assert (session_dir / "export_erp" / "transforms.json").is_file()
    # 실패는 트레이스백이 아니라 종료 코드 1
    assert de.main(["--session-dir", str(tmp_path / "nope")]) == 1
    # 계획서 [O-4] 의 옵션이 모두 있다
    opts = {a.option_strings[0] for a in de.build_arg_parser()._actions if a.option_strings}
    assert {"--session-dir", "--intrinsics", "--output-dir", "--formats", "--mode",
            "--mcap-bag"} <= opts


def test_mcap_requery_fails_loudly_without_a_bag(tmp_path):
    session_dir = tmp_path / "session"
    write_session(session_dir, size=32, trajectory=DEFAULT_TRAJECTORY[:2])
    # rosbag2_py 가 없으면 RuntimeError, 있으면 bag 이 없어서 FileNotFoundError:
    # 어느 쪽이든 조용히 세션 포즈로 넘어가면 안 된다.
    with pytest.raises((RuntimeError, FileNotFoundError)):
        de.export_dataset(str(session_dir), None, str(tmp_path / "out"),
                          mcap_bag=str(tmp_path / "no_such_bag"))


# --------------------------------------------------------------------------- #
# 2. reconstruct_runner 검증 통과
# --------------------------------------------------------------------------- #
def test_verify_passes_fisheye(exports):
    out, _ = exports["fisheye"]
    rep, status = _report(out, expected_size=(SIZE, SIZE))
    assert rep.ok, rep.format_text()
    assert rep.mode == "fisheye" and rep.formats == ["colmap", "nerfstudio"]
    assert rep.num_images == 2 * N_KF
    for name in ("layout", "colmap_parse", "transforms_parse", "images", "rotation_validity",
                 "colmap_transforms_consistency", "front_rear_rig"):
        assert status[name] == rr.PASS, rep.format_text()
    # [F-3]: 전·후면 상대 각도 ~180 deg, 베이스라인 ~0.06 m 를 실제로 쟀는지
    details = json.dumps(rep.get("front_rear_rig").to_dict(), ensure_ascii=False)
    assert "0.06" in details and "180" in details


def test_verify_passes_pinhole(exports):
    out, _ = exports["pinhole"]
    rep, status = _report(out, expected_size=(64, 64))
    assert rep.ok, rep.format_text()
    assert rep.mode == "pinhole"
    for name in ("layout", "colmap_parse", "transforms_parse", "images", "rotation_validity",
                 "colmap_transforms_consistency"):
        assert status[name] == rr.PASS, rep.format_text()
    assert status["front_rear_rig"] != rr.FAIL


def test_verify_passes_erp(exports):
    out, _ = exports["erp"]
    rep, status = _report(out, expected_size=(128, 64))
    assert rep.ok, rep.format_text()
    assert rep.mode == "erp" and rep.formats == ["nerfstudio"]
    for name in ("layout", "transforms_parse", "images", "rotation_validity"):
        assert status[name] == rr.PASS, rep.format_text()
    # COLMAP 이 없는 모드에서는 관련 검사가 실패가 아니라 SKIP
    assert status["colmap_parse"] == rr.SKIP
    assert status["colmap_transforms_consistency"] == rr.SKIP


def test_verify_cli_tolerates_ros_args(exports, monkeypatch, capsys):
    """`ros2 run dt_capture_bridge reconstruct_runner ... --ros-args ...` (REVIEW_REPORT A-1)."""
    out, _ = exports["fisheye"]
    monkeypatch.setattr("sys.argv", ["reconstruct_runner", "--dataset-dir", str(out),
                                     "--verify-only", "--ros-args", "-r", "__node:=recon",
                                     "-p", "use_sim_time:=true"])
    assert rr.main() == 0, capsys.readouterr().out
    assert rr._strip_ros_args(["--ros-args", "-r", "a:=b", "--", "--verify-only"]) == \
        ["--verify-only"]


def test_strip_ros_args_without_rclpy(monkeypatch):
    import builtins
    real_import = builtins.__import__

    def no_rclpy(name, *a, **k):
        if name.startswith("rclpy"):
            raise ImportError(name)
        return real_import(name, *a, **k)

    monkeypatch.setattr(builtins, "__import__", no_rclpy)
    assert rr._strip_ros_args(["--dataset-dir", "d", "--ros-args", "-p", "x:=1"]) == \
        ["--dataset-dir", "d"]
    assert rr._strip_ros_args(["a", "--ros-args", "-p", "x:=1", "--", "b"]) == ["a", "b"]


def test_verify_cli_verify_only(exports, tmp_path, capsys):
    out, _ = exports["fisheye"]
    report_path = tmp_path / "report.json"
    ply = tmp_path / "frustums.ply"
    rc = rr.main(["--dataset-dir", str(out), "--verify-only", "--report", str(report_path),
                  "--frustum-ply", str(ply)])
    text = capsys.readouterr().out
    assert rc == 0, text
    assert "PASS" in text and "front_rear_rig" in text
    saved = json.loads(report_path.read_text("utf-8"))
    assert saved["ok"] is True and saved["mode"] == "fisheye"
    assert ply.is_file() and ply.read_text("utf-8", errors="replace").startswith("ply")


def test_backend_without_tools_prints_guidance_and_does_not_crash(exports, tmp_path, capsys):
    out, _ = exports["pinhole"]
    for backend in rr.BACKENDS:
        rc = rr.main(["--dataset-dir", str(out), "--backend", backend, "--dry-run",
                      "--output-dir", str(tmp_path / f"recon_{backend}")])
        text = capsys.readouterr()
        assert isinstance(rc, int)
        assert "Traceback" not in text.out + text.err


# --------------------------------------------------------------------------- #
# 3. 음성 케이스: 망가진 export 는 잡혀야 한다
# --------------------------------------------------------------------------- #
def _rewrite_images_txt(path, fn):
    """images.txt 의 영상 줄마다 fn(tokens) -> tokens 를 적용한다."""
    out = []
    lines = Path(path).read_text("utf-8").split("\n")
    is_image_line = True
    for ln in lines:
        if ln.startswith("#"):
            out.append(ln)
            continue
        if is_image_line and ln.strip():
            out.append(" ".join(fn(ln.split())))
            is_image_line = False
        else:
            out.append(ln)
            is_image_line = True
    Path(path).write_text("\n".join(out), encoding="utf-8")


def _edit_transforms(root, fn):
    p = root / "transforms.json"
    tj = json.loads(p.read_text("utf-8"))
    fn(tj)
    p.write_text(json.dumps(tj), encoding="utf-8")


def test_verify_missing_directory(tmp_path):
    rep, status = _report(tmp_path / "does_not_exist")
    assert not rep.ok and status["layout"] == rr.FAIL
    (tmp_path / "empty").mkdir()
    rep, _ = _report(tmp_path / "empty")
    assert not rep.ok
    assert rr.main(["--dataset-dir", str(tmp_path / "empty"), "--verify-only"]) == 1


def test_verify_catches_missing_image(broken):
    root = broken("fisheye")
    (root / "images" / "000002_front.png").unlink()
    rep, status = _report(root)
    assert not rep.ok and status["images"] == rr.FAIL
    assert "000002_front.png" in rep.get("images").message


def test_verify_catches_black_and_flat_images(broken):
    root = broken("fisheye")
    cv2.imwrite(str(root / "images" / "000001_rear.png"), np.zeros((SIZE, SIZE, 3), np.uint8))
    rep, status = _report(root)
    assert not rep.ok and status["images"] == rr.FAIL
    assert "000001_rear.png" in rep.get("images").message
    root2 = broken("erp")
    cv2.imwrite(str(root2 / "images" / "000000_erp.png"), np.full((64, 128, 3), 77, np.uint8))
    rep, status = _report(root2)
    assert not rep.ok and status["images"] == rr.FAIL


def test_verify_catches_truncated_and_wrong_size_images(broken):
    root = broken("fisheye")
    p = root / "images" / "000000_front.png"
    p.write_bytes(p.read_bytes()[:40])                   # 헤더만 남은 PNG
    rep, status = _report(root)
    assert not rep.ok and status["images"] == rr.FAIL
    root2 = broken("fisheye")
    p2 = root2 / "images" / "000003_rear.png"
    img = cv2.imread(str(p2))
    cv2.imwrite(str(p2), cv2.resize(img, (SIZE // 2, SIZE // 2)))
    rep, status = _report(root2)
    assert not rep.ok and status["images"] == rr.FAIL
    assert "000003_rear.png" in rep.get("images").message


def test_verify_catches_non_unit_quaternion(broken):
    root = broken("fisheye")

    def scale_q(tok):
        if tok[0] == "3":
            tok[1:5] = [repr(float(v) * 1.2) for v in tok[1:5]]
        return tok
    _rewrite_images_txt(root / "colmap/sparse/0/images.txt", scale_q)
    rep, status = _report(root)
    assert not rep.ok and status["rotation_validity"] == rr.FAIL


def test_verify_catches_reflected_rotation(broken):
    root = broken("fisheye")

    def flip(tj):
        M = np.array(tj["frames"][0]["transform_matrix"])
        M[:3, 0] *= -1.0                                  # det = -1 (왼손 좌표계)
        tj["frames"][0]["transform_matrix"] = M.tolist()
    _edit_transforms(root, flip)
    rep, status = _report(root)
    assert not rep.ok and status["rotation_validity"] == rr.FAIL
    assert "det" in rep.get("rotation_validity").message


def test_verify_catches_sheared_rotation(broken):
    root = broken("erp")

    def shear(tj):
        tj["frames"][2]["transform_matrix"][0][1] += 0.01
    _edit_transforms(root, shear)
    rep, status = _report(root)
    assert not rep.ok and status["rotation_validity"] == rr.FAIL


def test_verify_catches_forgotten_opengl_flip(broken):
    """transforms.json 에 광학(OpenCV) c2w 를 그대로 쓴 경우: 행렬 자체는 유효한 회전이지만
    COLMAP 포즈와 180 deg 어긋난다."""
    root = broken("fisheye")

    def unflip(tj):
        for fr in tj["frames"]:
            fr["transform_matrix"] = (np.array(fr["transform_matrix"]) @ GL_FLIP).tolist()
    _edit_transforms(root, unflip)
    rep, status = _report(root)
    assert not rep.ok
    assert status["rotation_validity"] == rr.PASS
    assert status["colmap_transforms_consistency"] == rr.FAIL


def test_verify_catches_c2w_written_as_w2c(broken):
    """images.txt 에 w2c 대신 c2w 를 쓴 경우 (가장 흔한 실수)."""
    root = broken("fisheye")

    def invert(tok):
        q = np.array([float(v) for v in tok[1:5]])
        t = np.array([float(v) for v in tok[5:8]])
        R = quat_wxyz_to_R(q)
        q_inv = q * [1, -1, -1, -1]
        t_inv = -R.T @ t
        tok[1:5] = [repr(float(v)) for v in q_inv]
        tok[5:8] = [repr(float(v)) for v in t_inv]
        return tok
    _rewrite_images_txt(root / "colmap/sparse/0/images.txt", invert)
    rep, status = _report(root)
    assert not rep.ok and status["colmap_transforms_consistency"] == rr.FAIL


def test_verify_catches_pose_shift_between_formats(broken):
    root = broken("pinhole")

    def shift(tj):
        tj["frames"][5]["transform_matrix"][0][3] += 0.05
    _edit_transforms(root, shift)
    rep, status = _report(root)
    assert not rep.ok and status["colmap_transforms_consistency"] == rr.FAIL


def test_verify_catches_intrinsics_mismatch_between_formats(broken):
    root = broken("fisheye")
    _edit_transforms(root, lambda tj: tj.__setitem__("fl_x", tj["fl_x"] * 1.05))
    rep, status = _report(root)
    assert not rep.ok and status["colmap_transforms_consistency"] == rr.FAIL


def test_verify_catches_swapped_front_rear_poses(broken):
    """후면 영상에 전면 포즈를 쓴 경우: 두 포맷이 똑같이 틀리므로 리그 검사만 잡을 수 있다."""
    root = broken("fisheye")
    images_txt = root / "colmap/sparse/0/images.txt"
    front = {}

    def collect(tok):
        if tok[9].endswith("_front.png"):
            front[tok[9].split("_")[0]] = tok[1:8]
        return tok
    _rewrite_images_txt(images_txt, collect)

    def copy_front(tok):
        if tok[9].endswith("_rear.png"):
            tok[1:8] = front[tok[9].split("_")[0]]
        return tok
    _rewrite_images_txt(images_txt, copy_front)

    def copy_front_ns(tj):
        by_path = {f["file_path"]: f for f in tj["frames"]}
        for path, fr in by_path.items():
            if path.endswith("_rear.png"):
                fr["transform_matrix"] = by_path[path.replace("_rear", "_front")]["transform_matrix"]
    _edit_transforms(root, copy_front_ns)
    rep, status = _report(root)
    assert not rep.ok
    assert status["colmap_transforms_consistency"] == rr.PASS
    assert status["front_rear_rig"] == rr.FAIL


def test_verify_catches_wrong_baseline(tmp_path):
    """리그 간격이 0.06 m 가 아닌 세션 (예: URDF 의 카메라 오프셋이 바뀜)."""
    session_dir = tmp_path / "session"
    kfs = write_session(session_dir, size=32, trajectory=DEFAULT_TRAJECTORY[:3])
    lines = []
    for kf in kfs:
        T_rear = kf["T_map_rear_optical"].copy()
        T_rear[:3, 3] += kf["T_map_cam_rig"][:3, :3] @ [-0.05, 0.0, 0.0]   # 뒤로 5 cm 더
        kf = {k: (v.tolist() if hasattr(v, "tolist") else v) for k, v in kf.items()}
        kf["T_map_rear_optical"] = T_rear.tolist()
        lines.append(json.dumps(kf))
    (session_dir / "keyframes.jsonl").write_text("\n".join(lines) + "\n", encoding="utf-8")
    de.export_dataset(str(session_dir), None, str(tmp_path / "out"))
    rep, status = _report(tmp_path / "out")
    assert not rep.ok and status["front_rear_rig"] == rr.FAIL
    # 허용치를 넓히면 통과 (검사가 실제로 베이스라인을 재고 있다는 뜻)
    rep, status = _report(tmp_path / "out", expected_baseline_m=0.11)
    assert status["front_rear_rig"] == rr.PASS, rep.format_text()


def test_verify_catches_rear_camera_not_facing_backwards(tmp_path):
    """후면 광학 프레임이 90 deg 돌아간 세션 (예: URDF rear yaw 오류)."""
    session_dir = tmp_path / "session"
    kfs = write_session(session_dir, size=32, trajectory=DEFAULT_TRAJECTORY[:3])
    lines = []
    for kf in kfs:
        T_rear = kf["T_map_rear_optical"] @ se3(rot_z(0.0))   # 사본
        T_rear[:3, :3] = kf["T_map_cam_rig"][:3, :3] @ rot_z(90.0) @ \
            (kf["T_map_cam_rig"][:3, :3].T @ T_rear[:3, :3])
        kf = {k: (v.tolist() if hasattr(v, "tolist") else v) for k, v in kf.items()}
        kf["T_map_rear_optical"] = T_rear.tolist()
        lines.append(json.dumps(kf))
    (session_dir / "keyframes.jsonl").write_text("\n".join(lines) + "\n", encoding="utf-8")
    de.export_dataset(str(session_dir), None, str(tmp_path / "out"))
    rep, status = _report(tmp_path / "out")
    assert not rep.ok and status["front_rear_rig"] == rr.FAIL


def test_verify_catches_missing_points2d_line(broken):
    """빈 POINTS2D 줄을 빼먹은 images.txt: COLMAP 은 영상을 하나 걸러 하나씩 읽는다."""
    root = broken("fisheye")
    p = root / "colmap/sparse/0/images.txt"
    lines = [ln for ln in p.read_text("utf-8").split("\n") if ln.strip()]
    p.write_text("\n".join(lines) + "\n", encoding="utf-8")
    rep, status = _report(root)
    assert not rep.ok and status["colmap_parse"] == rr.FAIL


def test_verify_catches_wrong_camera_model_and_params(broken):
    root = broken("fisheye")
    p = root / "colmap/sparse/0/cameras.txt"
    p.write_text(p.read_text("utf-8").replace("OPENCV_FISHEYE", "PINHOLE"), encoding="utf-8")
    rep, _ = _report(root)
    assert not rep.ok                      # PINHOLE 은 파라미터 4개인데 8개가 적혀 있다
    root2 = broken("fisheye")
    p2 = root2 / "colmap/sparse/0/cameras.txt"
    kept = []
    for ln in p2.read_text("utf-8").splitlines():
        kept.append(ln if ln.startswith("#") else " ".join(ln.split()[:-2]))   # k3 k4 누락
    p2.write_text("\n".join(kept) + "\n", encoding="utf-8")
    rep, status = _report(root2)
    assert not rep.ok and status["colmap_parse"] == rr.FAIL


def test_verify_catches_unknown_camera_id_and_garbage(broken):
    root = broken("fisheye")

    def bad_cam(tok):
        tok[8] = "99"
        return tok
    _rewrite_images_txt(root / "colmap/sparse/0/images.txt", bad_cam)
    rep, _ = _report(root)
    assert not rep.ok
    root2 = broken("fisheye")
    (root2 / "transforms.json").write_text("{ this is not json", encoding="utf-8")
    rep, status = _report(root2)
    assert not rep.ok and status["transforms_parse"] == rr.FAIL
    root3 = broken("fisheye")
    _edit_transforms(root3, lambda tj: tj["frames"][0].__setitem__(
        "transform_matrix", [[1, 0, 0], [0, 1, 0], [0, 0, 1]]))
    rep, _ = _report(root3)
    assert not rep.ok


def test_verify_catches_nan_pose(broken):
    root = broken("erp")

    def nan(tj):
        tj["frames"][1]["transform_matrix"][1][3] = float("nan")
    _edit_transforms(root, nan)
    rep, _ = _report(root)
    assert not rep.ok


def test_verify_never_raises_on_garbage(tmp_path):
    root = tmp_path / "garbage"
    (root / "images").mkdir(parents=True)
    (root / "colmap" / "sparse" / "0").mkdir(parents=True)
    (root / "colmap/sparse/0/cameras.txt").write_bytes(b"\xff\xfe\x00garbage")
    (root / "colmap/sparse/0/images.txt").write_text("1 2 3\n", encoding="utf-8")
    (root / "transforms.json").write_text("[]", encoding="utf-8")
    (root / "export_meta.json").write_text("null", encoding="utf-8")
    rep = rr.verify_dataset(root)
    assert not rep.ok
    assert rep.format_text()
