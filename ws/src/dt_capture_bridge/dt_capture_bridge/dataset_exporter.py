"""Stage 2 dataset exporter: keyframe session -> COLMAP text model + Nerfstudio transforms.json.

Usage::

    ros2 run dt_capture_bridge dataset_exporter --session-dir ~/dt_sessions/<ts> \\
        --output-dir ~/dt_exports/<ts> [--formats colmap,nerfstudio] \\
        [--mode fisheye|pinhole|erp] [--intrinsics fisheye_intrinsics.yaml] [--mcap-bag DIR]

Output layout (under ``--output-dir``)::

    images/                      exported images
        fisheye : NNNNNN_front.png / NNNNNN_rear.png (copies, same names as the session)
        pinhole : NNNNNN_<front|rear>_v<K>.png   (K = virtual view index, see export_meta)
        erp     : NNNNNN_erp.png                 (2:1 equirectangular, rig-centred)
    masks/                       Nerfstudio validity masks (255 = valid), only when needed:
        fisheye_mask.png         (image circle of the 200 deg lens)
        pinhole_v<K>.png         (only for custom views that exceed the lens cutoff)
    colmap/sparse/0/cameras.txt, images.txt, points3D.txt     (not in erp mode)
    colmap/images -> ../images   (relative symlink; copied if symlinks are unavailable)
    transforms.json              Nerfstudio (file_path relative to the output root)
    export_meta.json             machine-readable summary incl. per-image keyframe/camera

Conventions:
    * Session poses ``T_map_*_optical`` are ROS-optical c2w (Section 2.5).
    * COLMAP ``images.txt``: world-to-camera ``QW QX QY QZ TX TY TZ`` (qw >= 0), camera
      axes = OpenCV = ROS optical; NAME is the bare file name (``colmap/images/NAME``).
    * ``transforms.json``: per-frame ``transform_matrix`` = OpenGL c2w
      (``T_map_optical @ diag(1, -1, -1, 1)``); world = ``map`` (+Z up).
    * Pixel convention for every exported intrinsic: pixel centres at ``i + 0.5``
      (``cx = w / 2`` is the image centre), as in COLMAP and Nerfstudio.
    * COLMAP has no equirectangular model, so ``--mode erp`` only writes
      transforms.json (``camera_model: EQUIRECTANGULAR``, ``fl_x = fl_y = h``,
      ``cx = w / 2``, ``cy = h / 2``); its c2w is ``T_map_cam_rig @ RIG_FROM_ERP_GL``.

``--mcap-bag``: re-reads ``/tf`` + ``/tf_static`` from the recorded bag and
re-queries every keyframe pose at its ``stamp_sec`` (rear optical uses the same
stamp).  This gives poses interpolated from the full TF stream, but note that
``/tf`` only contains the map->odom estimate that was current at recording
time: loop closures found *later* in the run are not retro-applied.  Requires
``rosbag2_py`` (source ROS 2 Jazzy); without it the exporter fails with a clear
error instead of silently using the session poses.
"""

from __future__ import annotations

import argparse
import datetime as _dt
import json
import logging
import math
import os
import shutil
import sys
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np

from .fisheye_geometry import (
    DEFAULT_PINHOLE_PITCH_DEG,
    DEFAULT_PINHOLE_YAW_DEG,
    RIG_FROM_ERP_GL,
    FisheyeIntrinsics,
    fisheye_to_pinhole_views,
    project_equidistant,
    pinhole_view_valid_mask,
    stitch_dual_fisheye_to_erp,
)
from .pose_utils import (
    OPENCV_TO_OPENGL,
    as_matrix4,
    invert_se3,
    ros_optical_c2w_to_colmap_w2c,
    ros_optical_c2w_to_opengl_c2w,
    transform_stamped_to_matrix,
    validate_se3,
)

__all__ = [
    "export_dataset",
    "load_session",
    "resolve_intrinsics",
    "requery_poses_from_mcap",
    "fisheye_valid_mask",
    "main",
]

LOG = logging.getLogger("dataset_exporter")

MODES = ("fisheye", "pinhole", "erp")
FORMATS = ("colmap", "nerfstudio")
POSE_KEYS = ("T_map_cam_rig", "T_map_front_optical", "T_map_rear_optical")

#: rig -> forward-looking optical frame of an ERP panorama (x=-Y_rig, y=-Z_rig, z=+X_rig).
RIG_FROM_ERP_OPTICAL = RIG_FROM_ERP_GL @ OPENCV_TO_OPENGL[:3, :3]


# --------------------------------------------------------------------------- #
# Session loading
# --------------------------------------------------------------------------- #
def load_session(session_dir: str) -> Tuple[dict, List[dict]]:
    """Read ``session_meta.json`` (optional) and ``keyframes.jsonl``.

    Malformed / truncated lines and keyframes with non-rigid poses are skipped
    with a warning; keyframes are returned sorted by index with poses as
    float64 (4, 4) arrays.
    """
    session_dir = os.path.abspath(os.path.expanduser(session_dir))
    meta: dict = {}
    meta_path = os.path.join(session_dir, "session_meta.json")
    if os.path.isfile(meta_path):
        with open(meta_path, "r", encoding="utf-8") as f:
            meta = json.load(f)
        if meta.get("status") not in (None, "finalized"):
            LOG.warning("session_meta.json status is %r (session not finalized); exporting "
                        "the keyframes written so far", meta.get("status"))
    else:
        LOG.warning("%s not found; continuing with keyframes.jsonl only", meta_path)
    kf_path = os.path.join(session_dir, "keyframes.jsonl")
    if not os.path.isfile(kf_path):
        raise FileNotFoundError(f"{kf_path} not found (is --session-dir a capture session?)")
    keyframes: List[dict] = []
    seen = set()
    with open(kf_path, "r", encoding="utf-8") as f:
        for lineno, line in enumerate(f, 1):
            line = line.strip()
            if not line:
                continue
            try:
                kf = json.loads(line)
                kf["index"] = int(kf["index"])
                kf["stamp_sec"] = float(kf["stamp_sec"])
                for k in POSE_KEYS:
                    kf[k] = as_matrix4(kf[k])
            except Exception as e:
                LOG.warning("keyframes.jsonl:%d skipped (%s)", lineno, e)
                continue
            if not all(validate_se3(kf[k], 1e-4) for k in POSE_KEYS):
                LOG.warning("keyframe %d skipped: non-rigid pose", kf["index"])
                continue
            if kf["index"] in seen:
                LOG.warning("duplicate keyframe index %d (line %d) skipped", kf["index"], lineno)
                continue
            seen.add(kf["index"])
            kf.setdefault("front_image", f"images/{kf['index']:06d}_front.png")
            kf.setdefault("rear_image", f"images/{kf['index']:06d}_rear.png")
            keyframes.append(kf)
    keyframes.sort(key=lambda k: k["index"])
    return meta, keyframes


def resolve_intrinsics(intrinsics_path: Optional[str], meta: dict
                       ) -> Tuple[FisheyeIntrinsics, Optional[str], str]:
    """Explicit path > session_meta ``intrinsics_path`` > session_meta ``intrinsics``
    values > Section 2.4 defaults (with a warning).  Returns (intr, path, source)."""
    if intrinsics_path:
        p = os.path.abspath(os.path.expanduser(intrinsics_path))
        return FisheyeIntrinsics.from_yaml(p), p, p
    mp = meta.get("intrinsics_path")
    if mp and os.path.isfile(mp):
        return FisheyeIntrinsics.from_yaml(mp), mp, f"session_meta:intrinsics_path ({mp})"
    if isinstance(meta.get("intrinsics"), dict):
        if mp:
            LOG.warning("intrinsics file %s recorded in session_meta.json is not available; "
                        "using the values recorded in session_meta.json", mp)
        return FisheyeIntrinsics.from_dict(meta["intrinsics"]), mp, "session_meta:intrinsics"
    LOG.warning("no --intrinsics and none recorded in session_meta.json; "
                "using the Section 2.4 default values")
    return FisheyeIntrinsics.default(), None, "builtin-default(Section 2.4)"


# --------------------------------------------------------------------------- #
# MCAP pose re-query
# --------------------------------------------------------------------------- #
def requery_poses_from_mcap(bag_path: str, keyframes: List[dict], frames: dict) -> dict:
    """Replace keyframe poses with lookups from the bag's ``/tf`` + ``/tf_static``.

    ``frames`` holds ``map_frame``, ``cam_rig_frame``, ``front_optical_frame``,
    ``rear_optical_frame``.  Keyframes whose lookup fails keep their session pose.
    Returns stats.  Raises RuntimeError if rosbag2_py / rclpy / tf2_ros are missing.
    """
    try:
        import rosbag2_py
        import tf2_ros
        from rclpy.duration import Duration
        from rclpy.serialization import deserialize_message
        from rclpy.time import Time
        from tf2_msgs.msg import TFMessage
    except ImportError as e:
        raise RuntimeError(
            f"--mcap-bag needs rosbag2_py, rclpy, tf2_ros and tf2_msgs ({e}); source a ROS 2 "
            "Jazzy environment (with rosbag2_storage_mcap) or omit --mcap-bag to use the "
            "session poses") from e

    bag_path = os.path.abspath(os.path.expanduser(bag_path))
    if not os.path.exists(bag_path):
        raise FileNotFoundError(f"bag not found: {bag_path}")
    reader = rosbag2_py.SequentialReader()
    last_err = None
    for storage_id in ("", "mcap"):
        try:
            reader.open(rosbag2_py.StorageOptions(uri=bag_path, storage_id=storage_id),
                        rosbag2_py.ConverterOptions("", ""))
            last_err = None
            break
        except Exception as e:  # noqa: PERF203
            last_err = e
    if last_err is not None:
        raise RuntimeError(f"cannot open bag {bag_path}: {last_err}")
    topics = {t.name for t in reader.get_all_topics_and_types()}
    wanted = [t for t in ("/tf", "/tf_static") if t in topics]
    if "/tf" not in topics:
        raise RuntimeError(f"bag {bag_path} has no /tf topic (topics: {sorted(topics)})")
    try:
        duration_s = reader.get_metadata().duration.nanoseconds * 1e-9
    except Exception:
        duration_s = 3600.0
    reader.set_filter(rosbag2_py.StorageFilter(topics=wanted))
    buf = tf2_ros.Buffer(cache_time=Duration(seconds=max(60.0, duration_s + 60.0)))
    n_msgs = 0
    while reader.has_next():
        topic, data, _t = reader.read_next()
        msg = deserialize_message(data, TFMessage)
        for tr in msg.transforms:
            if topic == "/tf_static":
                buf.set_transform_static(tr, "bag")
            else:
                buf.set_transform(tr, "bag")
        n_msgs += 1
    del reader

    mf = frames.get("map_frame", "map")
    names = {
        "T_map_cam_rig": frames.get("cam_rig_frame", "cam_rig_link"),
        "T_map_front_optical": frames.get("front_optical_frame", "fisheye_front_optical_frame"),
        "T_map_rear_optical": frames.get("rear_optical_frame", "fisheye_rear_optical_frame"),
    }
    updated, failed = 0, 0
    max_dt = max_dr = 0.0
    for kf in keyframes:
        t = Time(nanoseconds=int(round(kf["stamp_sec"] * 1e9)))
        try:
            new = {k: transform_stamped_to_matrix(buf.lookup_transform(mf, child, t))
                   for k, child in names.items()}
        except Exception as e:
            failed += 1
            LOG.warning("keyframe %d: bag TF lookup failed (%s); keeping session pose",
                        kf["index"], e)
            continue
        d = new["T_map_cam_rig"][:3, 3] - kf["T_map_cam_rig"][:3, 3]
        R_rel = kf["T_map_cam_rig"][:3, :3].T @ new["T_map_cam_rig"][:3, :3]
        max_dt = max(max_dt, float(np.linalg.norm(d)))
        max_dr = max(max_dr, math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R_rel) - 1) / 2)))))
        kf.update(new)
        updated += 1
    LOG.info("mcap re-query: %d tf messages, %d keyframes updated, %d kept "
             "(max change %.4f m / %.3f deg)", n_msgs, updated, failed, max_dt, max_dr)
    return {"bag": bag_path, "tf_messages": n_msgs, "updated": updated, "failed": failed,
            "max_translation_change_m": max_dt, "max_rotation_change_deg": max_dr}


# --------------------------------------------------------------------------- #
# Helpers
# --------------------------------------------------------------------------- #
def fisheye_valid_mask(intr: FisheyeIntrinsics) -> np.ndarray:
    """uint8 mask (255 inside the lens cutoff circle, 0 elsewhere)."""
    from .fisheye_geometry import unproject_equidistant

    c_u = np.arange(intr.width, dtype=np.float64) + 0.5
    c_v = np.arange(intr.height, dtype=np.float64) + 0.5
    uu, vv = np.meshgrid(c_u, c_v)
    rays = unproject_equidistant(np.stack([uu.ravel(), vv.ravel()], 1), intr)
    _, valid = project_equidistant(rays, intr)
    return (valid.reshape(intr.height, intr.width) * 255).astype(np.uint8)


def _imread(path: str) -> np.ndarray:
    import cv2

    img = cv2.imread(path, cv2.IMREAD_UNCHANGED)
    if img is None:
        raise IOError(f"cannot read image {path}")
    return img


def _imwrite(path: str, img: np.ndarray) -> None:
    import cv2

    if not cv2.imwrite(path, img):
        raise IOError(f"cannot write image {path}")


def _prepare_output(output_dir: str, session_dir: str, overwrite: bool) -> None:
    out = os.path.abspath(output_dir)
    if os.path.realpath(out) == os.path.realpath(session_dir):
        raise ValueError("--output-dir must differ from --session-dir")
    os.makedirs(out, exist_ok=True)
    img_dir = os.path.join(out, "images")
    previous_export = os.path.isfile(os.path.join(out, "export_meta.json"))
    if os.path.isdir(img_dir) and os.listdir(img_dir) and not (previous_export or overwrite):
        raise FileExistsError(
            f"{img_dir} is not empty and is not a previous export; choose an empty "
            "--output-dir or pass --overwrite")
    if previous_export or overwrite:
        for sub in ("images", "colmap", "masks"):
            p = os.path.join(out, sub)
            if os.path.islink(p) or os.path.isfile(p):
                os.remove(p)
            elif os.path.isdir(p):
                shutil.rmtree(p)
        for f in ("transforms.json", "export_meta.json"):
            p = os.path.join(out, f)
            if os.path.isfile(p):
                os.remove(p)
    os.makedirs(img_dir, exist_ok=True)


def _fmt(x: float) -> str:
    return repr(float(x))


def _write_colmap(out_dir: str, cameras: List[dict], images: List[dict]) -> Dict[str, str]:
    sparse = os.path.join(out_dir, "colmap", "sparse", "0")
    os.makedirs(sparse, exist_ok=True)
    cam_path = os.path.join(sparse, "cameras.txt")
    with open(cam_path, "w", encoding="utf-8") as f:
        f.write("# Camera list with one line of data per camera:\n")
        f.write("#   CAMERA_ID, MODEL, WIDTH, HEIGHT, PARAMS[]\n")
        f.write(f"# Number of cameras: {len(cameras)}\n")
        for c in cameras:
            params = " ".join(_fmt(p) for p in c["params"])
            f.write(f"{c['camera_id']} {c['model']} {c['width']} {c['height']} {params}\n")
    img_path = os.path.join(sparse, "images.txt")
    with open(img_path, "w", encoding="utf-8") as f:
        f.write("# Image list with two lines of data per image:\n")
        f.write("#   IMAGE_ID, QW, QX, QY, QZ, TX, TY, TZ, CAMERA_ID, NAME\n")
        f.write("#   POINTS2D[] as (X, Y, POINT3D_ID)\n")
        f.write(f"# Number of images: {len(images)}, mean observations per image: 0\n")
        for im in images:
            q, t = ros_optical_c2w_to_colmap_w2c(im["T_map_optical"])
            f.write(f"{im['image_id']} {' '.join(_fmt(v) for v in q)} "
                    f"{' '.join(_fmt(v) for v in t)} {im['camera_id']} {im['name']}\n")
            f.write("\n")  # empty POINTS2D line
    pts_path = os.path.join(sparse, "points3D.txt")
    with open(pts_path, "w", encoding="utf-8") as f:
        f.write("# 3D point list with one line of data per point:\n")
        f.write("#   POINT3D_ID, X, Y, Z, R, G, B, ERROR, TRACK[] as (IMAGE_ID, POINT2D_IDX)\n")
        f.write("# Number of points: 0, mean track length: 0\n")
    link = os.path.join(out_dir, "colmap", "images")
    if os.path.lexists(link):
        if os.path.isdir(link) and not os.path.islink(link):
            shutil.rmtree(link)
        else:
            os.remove(link)
    try:
        os.symlink(os.path.join("..", "images"), link, target_is_directory=True)
        images_mode = "symlink"
    except (OSError, NotImplementedError) as e:
        LOG.warning("symlink colmap/images -> ../images failed (%s); copying images", e)
        shutil.copytree(os.path.join(out_dir, "images"), link)
        images_mode = "copy"
    return {"cameras": cam_path, "images": img_path, "points3D": pts_path,
            "images_dir": link, "images_dir_mode": images_mode}


def _write_json(path: str, data: dict) -> None:
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2)
        f.write("\n")
    os.replace(tmp, path)


def _normalize_formats(formats) -> Tuple[str, ...]:
    if isinstance(formats, str):
        formats = [s for s in formats.replace(" ", "").split(",") if s]
    out = []
    for fmt in formats:
        fmt = fmt.lower()
        if fmt in ("ns", "nerf", "transforms", "3dgs"):
            fmt = "nerfstudio"
        if fmt not in FORMATS:
            raise ValueError(f"unknown format {fmt!r}; choose from {FORMATS}")
        if fmt not in out:
            out.append(fmt)
    if not out:
        raise ValueError("no output format selected")
    return tuple(out)


def _rig_extrinsics(keyframes: List[dict]) -> Tuple[np.ndarray, np.ndarray, float]:
    """Rig->optical extrinsics from the session (median keyframe) + max spread (m)."""
    Tf = [invert_se3(k["T_map_cam_rig"]) @ k["T_map_front_optical"] for k in keyframes]
    Tr = [invert_se3(k["T_map_cam_rig"]) @ k["T_map_rear_optical"] for k in keyframes]
    i = len(keyframes) // 2
    spread = max(float(np.max(np.linalg.norm(np.array([T[:3, 3] for T in Ts]) - Ts[i][:3, 3],
                                             axis=1))) for Ts in (Tf, Tr))
    return Tf[i], Tr[i], spread


def _block(R: np.ndarray) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = R
    return T


# --------------------------------------------------------------------------- #
# Core
# --------------------------------------------------------------------------- #
def export_dataset(
    session_dir: str,
    intrinsics_path: Optional[str],
    output_dir: str,
    formats: Sequence[str] = ("colmap", "nerfstudio"),
    mode: str = "fisheye",
    mcap_bag: Optional[str] = None,
    *,
    pinhole_size: int = 512,
    pinhole_fov_deg: float = 90.0,
    pinhole_yaw_deg: Sequence[float] = DEFAULT_PINHOLE_YAW_DEG,
    pinhole_pitch_deg: Sequence[float] = DEFAULT_PINHOLE_PITCH_DEG,
    erp_width: int = 2048,
    erp_height: int = 1024,
    erp_blend: str = "cosine",
    erp_assume_depth_m: Optional[float] = 2.0,
    overwrite: bool = False,
) -> dict:
    """Export a capture session; returns the ``export_meta.json`` content (+ ``output_dir``).

    ``intrinsics_path=None`` uses the intrinsics recorded in session_meta.json.
    ``formats`` may be a sequence or a comma-separated string.  In ``erp`` mode
    the ``colmap`` format is skipped (no ERP camera model in COLMAP).
    """
    mode = mode.lower()
    if mode not in MODES:
        raise ValueError(f"mode must be one of {MODES}, got {mode!r}")
    formats = _normalize_formats(formats)
    session_dir = os.path.abspath(os.path.expanduser(session_dir))
    output_dir = os.path.abspath(os.path.expanduser(output_dir))

    meta, keyframes = load_session(session_dir)
    if not keyframes:
        raise ValueError(f"no usable keyframes in {session_dir}")
    intr, intr_path, intr_source = resolve_intrinsics(intrinsics_path, meta)
    LOG.info("session %s: %d keyframes; intrinsics from %s", session_dir, len(keyframes),
             intr_source)

    pose_source = "keyframes.jsonl"
    mcap_stats = None
    if mcap_bag:
        mcap_stats = requery_poses_from_mcap(mcap_bag, keyframes, meta.get("frames", {}))
        pose_source = f"mcap:{mcap_stats['bag']}"

    eff_formats = list(formats)
    if mode == "erp" and "colmap" in eff_formats:
        LOG.warning("COLMAP has no equirectangular camera model: skipping the colmap format "
                    "in --mode erp (transforms.json only)")
        eff_formats.remove("colmap")

    _prepare_output(output_dir, session_dir, overwrite)
    img_out = os.path.join(output_dir, "images")
    mask_dir = os.path.join(output_dir, "masks")

    frames: List[dict] = []        # export_meta frames
    colmap_cams: List[dict] = []
    colmap_imgs: List[dict] = []
    ns: dict = {}
    ns_frames: List[dict] = []
    skipped = 0
    image_id = 0

    def add(kf, cam, name, T_opt, camera_id, extra=None, mask_path=None, T_gl=None):
        nonlocal image_id
        image_id += 1
        T_gl = ros_optical_c2w_to_opengl_c2w(T_opt) if T_gl is None else T_gl
        fr = {"file_path": f"images/{name}", "keyframe_index": kf["index"], "camera": cam,
              "image_id": image_id, "colmap_camera_id": camera_id,
              "stamp_sec": kf["stamp_sec"], "T_map_camera_optical": T_opt.tolist(),
              "transform_matrix": T_gl.tolist()}
        if extra:
            fr.update(extra)
        frames.append(fr)
        colmap_imgs.append({"image_id": image_id, "camera_id": camera_id, "name": name,
                            "T_map_optical": T_opt})
        nsf = {"file_path": f"images/{name}", "transform_matrix": T_gl.tolist(),
               "colmap_im_id": image_id}
        if mask_path:
            nsf["mask_path"] = mask_path
        ns_frames.append(nsf)

    def src(kf, key):
        p = os.path.join(session_dir, kf[key])
        return p if os.path.isfile(p) else None

    if mode == "fisheye":
        import cv2

        probe = next((src(k, "front_image") for k in keyframes if src(k, "front_image")), None)
        if probe is not None:
            h, w = _imread(probe).shape[:2]
            if (w, h) != (intr.width, intr.height):
                raise ValueError(f"session images are {w}x{h} but intrinsics say "
                                 f"{intr.width}x{intr.height}")
        os.makedirs(mask_dir, exist_ok=True)
        cv2.imwrite(os.path.join(mask_dir, "fisheye_mask.png"), fisheye_valid_mask(intr))
        params = [intr.fx, intr.fy, intr.cx, intr.cy, *intr.distortion_coeffs]
        colmap_cams = [
            {"camera_id": 1, "model": "OPENCV_FISHEYE", "width": intr.width,
             "height": intr.height, "params": params, "camera": "front"},
            {"camera_id": 2, "model": "OPENCV_FISHEYE", "width": intr.width,
             "height": intr.height, "params": params, "camera": "rear"},
        ]
        ns = {"camera_model": "OPENCV_FISHEYE", "fl_x": intr.fx, "fl_y": intr.fy,
              "cx": intr.cx, "cy": intr.cy, "w": intr.width, "h": intr.height,
              "k1": intr.distortion_coeffs[0], "k2": intr.distortion_coeffs[1],
              "k3": intr.distortion_coeffs[2], "k4": intr.distortion_coeffs[3]}
        for kf in keyframes:
            for cam, key, pose_key, cid in (("front", "front_image", "T_map_front_optical", 1),
                                            ("rear", "rear_image", "T_map_rear_optical", 2)):
                s = src(kf, key)
                if s is None:
                    skipped += 1
                    LOG.warning("keyframe %d: %s missing, skipped", kf["index"], kf[key])
                    continue
                name = os.path.basename(kf[key])
                shutil.copy2(s, os.path.join(img_out, name))
                add(kf, cam, name, kf[pose_key], cid, mask_path="masks/fisheye_mask.png")

    elif mode == "pinhole":
        views = list(zip(*np.broadcast_arrays(np.atleast_1d(np.asarray(pinhole_yaw_deg, float)),
                                              np.atleast_1d(np.asarray(pinhole_pitch_deg, float)))))
        K = None
        view_masks: Dict[int, Optional[str]] = {}
        for vi, (yaw, pitch) in enumerate(views):
            valid, K = pinhole_view_valid_mask(intr, int(pinhole_size), float(pinhole_fov_deg),
                                               float(yaw), float(pitch))
            if not np.all(valid):
                os.makedirs(mask_dir, exist_ok=True)
                rel = f"masks/pinhole_v{vi}.png"
                _imwrite(os.path.join(output_dir, rel), (valid * 255).astype(np.uint8))
                view_masks[vi] = rel
                LOG.warning("pinhole view %d (yaw %.1f, pitch %.1f) has %.1f%% pixels beyond the "
                            "lens cutoff; mask written to %s", vi, yaw, pitch,
                            100.0 * (1 - valid.mean()), rel)
            else:
                view_masks[vi] = None
        colmap_cams = [{"camera_id": 1, "model": "PINHOLE", "width": int(pinhole_size),
                        "height": int(pinhole_size),
                        "params": [K[0, 0], K[1, 1], K[0, 2], K[1, 2]], "camera": "virtual"}]
        ns = {"camera_model": "PINHOLE", "fl_x": K[0, 0], "fl_y": K[1, 1], "cx": K[0, 2],
              "cy": K[1, 2], "w": int(pinhole_size), "h": int(pinhole_size)}
        yaws = [v[0] for v in views]
        pitches = [v[1] for v in views]
        for kf in keyframes:
            for cam, key, pose_key in (("front", "front_image", "T_map_front_optical"),
                                       ("rear", "rear_image", "T_map_rear_optical")):
                s = src(kf, key)
                if s is None:
                    skipped += 1
                    LOG.warning("keyframe %d: %s missing, skipped", kf["index"], kf[key])
                    continue
                outs = fisheye_to_pinhole_views(_imread(s), intr, out_size=int(pinhole_size),
                                                fov_deg=float(pinhole_fov_deg),
                                                yaw_deg=yaws, pitch_deg=pitches)
                for vi, (img, _K, R) in enumerate(outs):
                    name = f"{kf['index']:06d}_{cam}_v{vi}.png"
                    _imwrite(os.path.join(img_out, name), img)
                    T_view = kf[pose_key] @ _block(R)
                    add(kf, cam, name, T_view, 1,
                        extra={"view_index": vi, "yaw_deg": yaws[vi], "pitch_deg": pitches[vi],
                               "R_fisheye_from_view": R.tolist()},
                        mask_path=view_masks[vi])

    else:  # erp
        T_rf, T_rr, spread = _rig_extrinsics(keyframes)
        if spread > 1e-3:
            LOG.warning("rig extrinsics vary by up to %.4f m across keyframes; using the median "
                        "keyframe's", spread)
        ns = {"camera_model": "EQUIRECTANGULAR", "fl_x": float(erp_height),
              "fl_y": float(erp_height), "cx": erp_width / 2.0, "cy": erp_height / 2.0,
              "w": int(erp_width), "h": int(erp_height)}
        for kf in keyframes:
            sf, sr = src(kf, "front_image"), src(kf, "rear_image")
            if sf is None or sr is None:
                skipped += 1
                LOG.warning("keyframe %d: front/rear image missing, skipped", kf["index"])
                continue
            erp = stitch_dual_fisheye_to_erp(
                _imread(sf), _imread(sr), intr, out_width=int(erp_width),
                out_height=int(erp_height), T_rig_front_optical=T_rf,
                T_rig_rear_optical=T_rr, blend=erp_blend, assume_depth_m=erp_assume_depth_m)
            name = f"{kf['index']:06d}_erp.png"
            _imwrite(os.path.join(img_out, name), erp)
            T_rig = kf["T_map_cam_rig"]
            add(kf, "rig", name, T_rig @ _block(RIG_FROM_ERP_OPTICAL), None,
                T_gl=T_rig @ _block(RIG_FROM_ERP_GL))

    if not frames:
        raise ValueError("no images exported (all source images missing?)")

    outputs: dict = {}
    if "colmap" in eff_formats:
        outputs["colmap"] = _write_colmap(output_dir, colmap_cams, colmap_imgs)
    if "nerfstudio" in eff_formats:
        tj = dict(ns)
        tj["frames"] = ns_frames
        tj["dt_scanner"] = {"world_frame": meta.get("frames", {}).get("map_frame", "map"),
                            "convention": "transform_matrix = OpenGL c2w in map (+Z up)",
                            "mode": mode}
        p = os.path.join(output_dir, "transforms.json")
        _write_json(p, tj)
        outputs["nerfstudio"] = {"transforms": p}

    export_meta = {
        "mode": mode,
        "formats": eff_formats,
        "requested_formats": list(formats),
        "num_keyframes": len({f["keyframe_index"] for f in frames}),
        "num_images": len(frames),
        "num_skipped_images": skipped,
        "session_dir": session_dir,
        "created_at": _dt.datetime.now().astimezone().isoformat(),
        "pose_source": pose_source,
        "mcap": mcap_stats,
        "intrinsics": {**intr.to_dict(), "path": intr_path, "source": intr_source},
        "output_camera": {**ns, "colmap_cameras": [
            {k: v for k, v in c.items()} for c in colmap_cams]},
        "conventions": {
            "T_map_camera_optical": "ROS optical (x right, y down, z forward) camera-to-map",
            "transform_matrix": "OpenGL (x right, y up, z back) camera-to-map",
            "colmap": "world-to-camera, qvec = (qw, qx, qy, qz), qw >= 0",
            "pixel_centers": "i + 0.5 (cx = w/2 is the image centre)",
        },
        "frames": frames,
    }
    if mode == "pinhole":
        export_meta["pinhole_views"] = [
            {"view_index": i, "yaw_deg": y, "pitch_deg": p}
            for i, (y, p) in enumerate(zip(yaws, pitches))]
    if mode == "erp":
        export_meta["erp"] = {"width": int(erp_width), "height": int(erp_height),
                              "blend": erp_blend, "assume_depth_m": erp_assume_depth_m,
                              "T_rig_front_optical": T_rf.tolist(),
                              "T_rig_rear_optical": T_rr.tolist(),
                              "R_rig_from_erp_gl": RIG_FROM_ERP_GL.tolist()}
    _write_json(os.path.join(output_dir, "export_meta.json"), export_meta)
    LOG.info("exported %d images from %d keyframes (%s, %s) to %s", len(frames),
             export_meta["num_keyframes"], mode, ",".join(eff_formats) or "-", output_dir)
    result = dict(export_meta)
    result["output_dir"] = output_dir
    result["outputs"] = outputs
    return result


# --------------------------------------------------------------------------- #
# CLI
# --------------------------------------------------------------------------- #
def _float_list(s: str) -> List[float]:
    return [float(v) for v in s.split(",") if v.strip()]


def build_arg_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        prog="dataset_exporter",
        description="Export a keyframe capture session to COLMAP / Nerfstudio datasets.")
    ap.add_argument("--session-dir", required=True, help="capture session directory")
    ap.add_argument("--intrinsics", default=None,
                    help="fisheye_intrinsics.yaml (default: path/values in session_meta.json)")
    ap.add_argument("--output-dir", default=None,
                    help="output directory (default: <session-dir>/export_<mode>)")
    ap.add_argument("--formats", default="colmap,nerfstudio",
                    help="comma list of: colmap, nerfstudio (default: both)")
    ap.add_argument("--mode", default="fisheye", choices=MODES)
    ap.add_argument("--mcap-bag", default=None,
                    help="rosbag2 (MCAP) directory to re-query keyframe poses from /tf")
    ap.add_argument("--pinhole-size", type=int, default=512)
    ap.add_argument("--pinhole-fov", type=float, default=90.0)
    ap.add_argument("--pinhole-yaw", type=_float_list,
                    default=list(DEFAULT_PINHOLE_YAW_DEG), help="comma list (deg)")
    ap.add_argument("--pinhole-pitch", type=_float_list,
                    default=list(DEFAULT_PINHOLE_PITCH_DEG), help="comma list (deg)")
    ap.add_argument("--erp-width", type=int, default=2048)
    ap.add_argument("--erp-height", type=int, default=1024)
    ap.add_argument("--erp-blend", default="cosine", choices=("cosine", "linear", "none"))
    ap.add_argument("--erp-depth", type=float, default=2.0,
                    help="assumed scene depth (m) for parallax-corrected stitching; 0 = infinity")
    ap.add_argument("--overwrite", action="store_true",
                    help="clear images/ colmap/ masks/ in a non-empty output dir")
    ap.add_argument("-v", "--verbose", action="store_true")
    return ap


def main(argv: Optional[Iterable[str]] = None) -> int:
    if argv is None:
        argv = sys.argv[1:]
        try:  # tolerate `ros2 run ... --ros-args ...`
            from rclpy.utilities import remove_ros_args

            argv = remove_ros_args(["prog", *argv])[1:]
        except Exception:
            pass
    args = build_arg_parser().parse_args(list(argv))
    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO,
                        format="[dataset_exporter] %(levelname)s: %(message)s")
    out = args.output_dir or os.path.join(os.path.expanduser(args.session_dir),
                                          f"export_{args.mode}")
    try:
        res = export_dataset(
            args.session_dir, args.intrinsics, out, formats=args.formats, mode=args.mode,
            mcap_bag=args.mcap_bag, pinhole_size=args.pinhole_size,
            pinhole_fov_deg=args.pinhole_fov, pinhole_yaw_deg=args.pinhole_yaw,
            pinhole_pitch_deg=args.pinhole_pitch, erp_width=args.erp_width,
            erp_height=args.erp_height, erp_blend=args.erp_blend,
            erp_assume_depth_m=(args.erp_depth if args.erp_depth > 0 else None),
            overwrite=args.overwrite)
    except (RuntimeError, ValueError, FileNotFoundError, FileExistsError, IOError) as e:
        LOG.error("%s", e)
        return 1
    print(json.dumps({"output_dir": res["output_dir"], "mode": res["mode"],
                      "formats": res["formats"], "num_keyframes": res["num_keyframes"],
                      "num_images": res["num_images"]}, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
