"""Stage 2 데이터셋 검증 + 3D 복원 실행 러너.

    # 검증만 (CPU, numpy + OpenCV 만 있으면 된다)
    ros2 run dt_capture_bridge reconstruct_runner --dataset-dir /ws/sessions/run01/export --verify-only

    # 검증 후 외부 복원 파이프라인 실행 (툴/GPU 가 없으면 실행할 명령과 안내만 출력)
    ros2 run dt_capture_bridge reconstruct_runner --dataset-dir <dir> --backend nerfstudio

`--dataset-dir` 는 `dataset_exporter --output-dir` 로 만든 디렉토리다. 기대하는 레이아웃:

    <dataset_dir>/
    ├── images/                       내보낸 영상 (fisheye 모드: NNNNNN_front.png / NNNNNN_rear.png)
    ├── colmap/                       (formats 에 colmap 이 있을 때)
    │   ├── images -> ../images       심볼릭 링크 또는 복사본
    │   └── sparse/0/{cameras.txt, images.txt, points3D.txt}
    ├── transforms.json               (formats 에 nerfstudio 가 있을 때) OpenGL 규약 c2w
    └── export_meta.json              mode / formats / frames[{file_path, keyframe_index, camera}]

검사 항목 (IMPLEMENTATION_PLAN.md [F-3]):

    layout                   디렉토리·포맷 존재, export_meta.json 과의 일치
    colmap_parse             cameras.txt / images.txt(2줄 포맷) / points3D.txt 파싱
    transforms_parse         transforms.json 파싱
    images                   파일 존재, 디코딩, 해상도, 전부 흑색/단색/NaN 아님
    rotation_validity        ||R^T R − I|| < tol, det(R) ≈ +1
    colmap_transforms_consistency   COLMAP(w2c)과 transforms.json(c2w)이 같은 포즈/내부 파라미터인지
    front_rear_rig           (fisheye 모드) 전·후면 상대 회전 ~180°, 베이스라인 ~0.06 m
    frustum_ply              (요청 시) 카메라 프러스텀 와이어프레임 .ply 저장

어떤 포맷이 있는지에 맞춰 검사가 달라진다. 예를 들어 erp 모드에는 colmap 디렉토리가
없으므로 COLMAP 관련 검사는 SKIP 이 되고 실패로 치지 않는다.

좌표 규약 (Section 2.3 / 2.5):
- 광학 프레임: +Z 전방, +X 우, +Y 하 (OpenCV / COLMAP).
- COLMAP images.txt: world→camera (qw qx qy qz tx ty tz). 카메라 중심 C = −R^T t.
- transforms.json: camera→world, OpenGL 규약(+X 우, +Y 상, −Z 전방)
  = (광학 c2w) @ diag(1, −1, −1, 1).
이 파일 내부에서는 모든 포즈를 "광학 프레임 c2w 4×4" 로 통일해서 다룬다.

E2E 테스트에서는 `verify_dataset()` 을 직접 import 해서 쓴다.
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import math
import os
import re
import shlex
import shutil
import subprocess
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

__all__ = [
    "PASS",
    "FAIL",
    "WARN",
    "SKIP",
    "CheckResult",
    "VerificationReport",
    "verify_dataset",
    "parse_colmap_cameras",
    "parse_colmap_images",
    "qvec_to_rotmat",
    "write_frustum_ply",
    "plan_backend",
    "BACKENDS",
    "main",
]

PASS = "PASS"
FAIL = "FAIL"
WARN = "WARN"
SKIP = "SKIP"

BACKENDS = ("fisheye-gs", "nerfstudio", "3dgs", "open3d-preview")

# COLMAP 카메라 모델별 파라미터 개수 (colmap/src/colmap/sensor/models.h)
_COLMAP_NUM_PARAMS = {
    "SIMPLE_PINHOLE": 3,   # f cx cy
    "PINHOLE": 4,          # fx fy cx cy
    "SIMPLE_RADIAL": 4,
    "RADIAL": 5,
    "OPENCV": 8,           # fx fy cx cy k1 k2 p1 p2
    "OPENCV_FISHEYE": 8,   # fx fy cx cy k1 k2 k3 k4
    "FULL_OPENCV": 12,
    "SIMPLE_RADIAL_FISHEYE": 4,
    "RADIAL_FISHEYE": 5,
    "THIN_PRISM_FISHEYE": 12,
    "FOV": 5,
}

# nerfstudio transforms.json 의 camera_model 로 받아들이는 값
_NS_CAMERA_MODELS = {
    "OPENCV", "OPENCV_FISHEYE", "PINHOLE", "SIMPLE_PINHOLE", "EQUIRECTANGULAR",
    "SIMPLE_RADIAL", "RADIAL",
}

# mode → 기대하는 카메라 모델 (COLMAP, transforms.json)
_MODE_COLMAP_MODELS = {
    "fisheye": {"OPENCV_FISHEYE"},
    "pinhole": {"PINHOLE", "SIMPLE_PINHOLE"},
}
_MODE_NS_MODELS = {
    "fisheye": {"OPENCV_FISHEYE"},
    "pinhole": {"PINHOLE", "OPENCV", "SIMPLE_PINHOLE"},
    "erp": {"EQUIRECTANGULAR"},
}

_FRONT_REAR_RE = re.compile(r"^(\d+)_(front|rear)\.[A-Za-z0-9]+$")
_IMAGE_EXTS = (".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff", ".exr")
_GL_FLIP = np.diag([1.0, -1.0, -1.0, 1.0])


# =============================================================================
# 리포트 자료구조
# =============================================================================
@dataclass
class CheckResult:
    """검사 1개의 결과."""

    name: str
    status: str                      # PASS | FAIL | WARN | SKIP
    message: str = ""
    details: Dict[str, Any] = field(default_factory=dict)

    @property
    def passed(self) -> bool:
        """FAIL 이 아니면 True (WARN / SKIP 은 실패로 치지 않는다)."""
        return self.status != FAIL

    def to_dict(self) -> Dict[str, Any]:
        return {
            "name": self.name,
            "status": self.status,
            "message": self.message,
            "details": _jsonable(self.details),
        }


@dataclass
class VerificationReport:
    """`verify_dataset()` 결과. `ok` 가 전체 판정."""

    dataset_dir: str
    mode: Optional[str] = None
    formats: List[str] = field(default_factory=list)
    num_images: int = 0
    checks: List[CheckResult] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        """FAIL 인 검사가 하나도 없고, 실제로 통과한 검사가 하나 이상 있으면 True."""
        return (not any(c.status == FAIL for c in self.checks)
                and any(c.status == PASS for c in self.checks))

    @property
    def failed(self) -> List[CheckResult]:
        return [c for c in self.checks if c.status == FAIL]

    def get(self, name: str) -> Optional[CheckResult]:
        for c in self.checks:
            if c.name == name:
                return c
        return None

    def status_of(self, name: str) -> Optional[str]:
        c = self.get(name)
        return c.status if c else None

    def to_dict(self) -> Dict[str, Any]:
        return {
            "dataset_dir": self.dataset_dir,
            "mode": self.mode,
            "formats": list(self.formats),
            "num_images": self.num_images,
            "ok": self.ok,
            "checks": [c.to_dict() for c in self.checks],
        }

    def format_text(self) -> str:
        lines = [
            "== reconstruct_runner 데이터셋 검증 ==",
            f"dataset : {self.dataset_dir}",
            f"mode    : {self.mode or '(알 수 없음)'}    "
            f"formats: {', '.join(self.formats) or '(없음)'}    images: {self.num_images}",
        ]
        width = max([len(c.name) for c in self.checks] + [8])
        for c in self.checks:
            first, *rest = (c.message or "").split("\n")
            lines.append(f"[{c.status:<4}] {c.name:<{width}}  {first}")
            lines.extend(f"{'':<{width + 9}}{r}" for r in rest)
        n_fail = sum(c.status == FAIL for c in self.checks)
        n_warn = sum(c.status == WARN for c in self.checks)
        lines.append(f"결과: {'PASS' if self.ok else 'FAIL'}  (FAIL {n_fail}, WARN {n_warn})")
        return "\n".join(lines)


def _jsonable(obj: Any) -> Any:
    if isinstance(obj, dict):
        return {str(k): _jsonable(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple, set)):
        return [_jsonable(v) for v in obj]
    if isinstance(obj, np.ndarray):
        return obj.tolist()
    if isinstance(obj, (np.floating, np.integer)):
        return obj.item()
    if isinstance(obj, float) and not math.isfinite(obj):
        return str(obj)
    if isinstance(obj, Path):
        return str(obj)
    return obj


def _summarize(problems: Sequence[str], limit: int = 6) -> str:
    """문제 목록을 여러 줄 메시지로 (앞의 몇 개만)."""
    shown = list(problems[:limit])
    if len(problems) > limit:
        shown.append(f"... 외 {len(problems) - limit}건")
    return "\n".join(shown)


# =============================================================================
# 수학 헬퍼
# =============================================================================
def qvec_to_rotmat(qvec: Sequence[float]) -> np.ndarray:
    """COLMAP 쿼터니언 (qw, qx, qy, qz) → 3×3 회전 행렬.

    일부러 정규화하지 않는다. 단위 쿼터니언이 아니면 결과가 직교 행렬이 아니게 되어
    `rotation_validity` 검사에서 걸린다.
    """
    w, x, y, z = (float(v) for v in qvec)
    return np.array(
        [
            [1 - 2 * y * y - 2 * z * z, 2 * x * y - 2 * w * z, 2 * x * z + 2 * w * y],
            [2 * x * y + 2 * w * z, 1 - 2 * x * x - 2 * z * z, 2 * y * z - 2 * w * x],
            [2 * x * z - 2 * w * y, 2 * y * z + 2 * w * x, 1 - 2 * x * x - 2 * y * y],
        ],
        dtype=np.float64,
    )


def _rotation_angle_deg(R: np.ndarray) -> float:
    """회전 행렬의 측지 회전각 [deg].

    arccos((trace − 1) / 2) 는 0° 근처에서 반올림 오차에 매우 민감하다(1e-9 의 오차가
    0.003° 로 불어난다). sin·cos 성분을 함께 쓰는 atan2 형태로 계산해 0° 와 180°
    양쪽에서 모두 안정적으로 만든다.
    """
    c = (float(np.trace(R)) - 1.0) / 2.0
    s = 0.5 * math.sqrt(
        (R[2, 1] - R[1, 2]) ** 2 + (R[0, 2] - R[2, 0]) ** 2 + (R[1, 0] - R[0, 1]) ** 2
    )
    return math.degrees(math.atan2(s, c))


def _angle_between_deg(a: np.ndarray, b: np.ndarray) -> float:
    na, nb = float(np.linalg.norm(a)), float(np.linalg.norm(b))
    if na == 0.0 or nb == 0.0:
        return float("nan")
    return math.degrees(math.atan2(float(np.linalg.norm(np.cross(a, b))), float(np.dot(a, b))))


def _colmap_w2c_to_optical_c2w(qvec: Sequence[float], tvec: Sequence[float]) -> np.ndarray:
    R = qvec_to_rotmat(qvec)          # world → camera
    t = np.asarray(tvec, dtype=np.float64)
    T = np.eye(4)
    T[:3, :3] = R.T
    T[:3, 3] = -R.T @ t               # 카메라 중심 C = −R^T t
    return T


# =============================================================================
# 파서
# =============================================================================
def parse_colmap_cameras(path: Path) -> Tuple[Dict[int, Dict[str, Any]], List[str]]:
    """COLMAP cameras.txt 를 읽는다.

    형식: `CAMERA_ID MODEL WIDTH HEIGHT PARAMS[]`
    반환: ({camera_id: {"model", "width", "height", "params"}}, 문제 목록)
    """
    cameras: Dict[int, Dict[str, Any]] = {}
    problems: List[str] = []
    for lineno, raw in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        tok = line.split()
        try:
            cam_id = int(tok[0])
            model = tok[1]
            width, height = int(tok[2]), int(tok[3])
            params = [float(v) for v in tok[4:]]
        except (IndexError, ValueError):
            problems.append(f"cameras.txt:{lineno}: 형식 오류 — {line[:80]!r}")
            continue
        if model not in _COLMAP_NUM_PARAMS:
            problems.append(f"cameras.txt:{lineno}: 알 수 없는 카메라 모델 {model!r}")
        elif len(params) != _COLMAP_NUM_PARAMS[model]:
            problems.append(
                f"cameras.txt:{lineno}: {model} 파라미터는 {_COLMAP_NUM_PARAMS[model]}개여야 "
                f"하는데 {len(params)}개"
            )
        if width <= 0 or height <= 0:
            problems.append(f"cameras.txt:{lineno}: 해상도가 양수가 아님 ({width}x{height})")
        if not all(math.isfinite(p) for p in params):
            problems.append(f"cameras.txt:{lineno}: 파라미터에 NaN/Inf")
        if cam_id in cameras:
            problems.append(f"cameras.txt:{lineno}: CAMERA_ID {cam_id} 중복")
        cameras[cam_id] = {"model": model, "width": width, "height": height, "params": params}
    return cameras, problems


def _colmap_intrinsics(cam: Dict[str, Any]) -> Optional[Dict[str, float]]:
    """COLMAP 카메라 → {fx, fy, cx, cy, k1..k4}. 모르는 모델이면 None."""
    model, p = cam["model"], cam["params"]
    try:
        if model == "SIMPLE_PINHOLE":
            return {"fx": p[0], "fy": p[0], "cx": p[1], "cy": p[2]}
        if model == "PINHOLE":
            return {"fx": p[0], "fy": p[1], "cx": p[2], "cy": p[3]}
        if model == "OPENCV_FISHEYE":
            return {"fx": p[0], "fy": p[1], "cx": p[2], "cy": p[3],
                    "k1": p[4], "k2": p[5], "k3": p[6], "k4": p[7]}
        if model == "OPENCV":
            return {"fx": p[0], "fy": p[1], "cx": p[2], "cy": p[3]}
    except IndexError:
        return None
    return None


def parse_colmap_images(path: Path) -> Tuple[List[Dict[str, Any]], List[str]]:
    """COLMAP images.txt (2줄 포맷)를 COLMAP 리더와 같은 규칙으로 읽는다.

    형식 (영상 1장 = 2줄):
        IMAGE_ID QW QX QY QZ TX TY TZ CAMERA_ID NAME
        POINTS2D[] as (X, Y, POINT3D_ID)        ← 비어 있어도 줄은 있어야 한다

    COLMAP 은 영상 줄을 읽은 뒤 **바로 다음 줄을 무조건** 2D 포인트 줄로 읽는다.
    그래서 빈 2D 포인트 줄을 빼먹으면 영상이 하나 걸러 하나씩 사라진다. 여기서도 같은
    방식으로 읽고, 2D 포인트 줄이 (x, y, id) 3개 묶음이 아니면 포맷 위반으로 보고한다.
    """
    images: List[Dict[str, Any]] = []
    problems: List[str] = []
    lines = path.read_text(encoding="utf-8").splitlines()
    i = 0
    while i < len(lines):
        line = lines[i].strip()
        lineno = i + 1
        i += 1
        if not line or line.startswith("#"):
            continue
        tok = line.split()
        if len(tok) < 10:
            problems.append(f"images.txt:{lineno}: 필드가 10개 미만 — {line[:80]!r}")
            continue
        try:
            image_id = int(tok[0])
            qvec = [float(v) for v in tok[1:5]]
            tvec = [float(v) for v in tok[5:8]]
            camera_id = int(tok[8])
        except ValueError:
            problems.append(f"images.txt:{lineno}: 숫자 변환 실패 — {line[:80]!r}")
            continue
        name = " ".join(tok[9:])
        # 바로 다음 줄 = 2D 포인트 줄 (비어 있을 수 있음)
        if i >= len(lines):
            problems.append(
                f"images.txt:{lineno}: {name} 뒤에 2D 포인트 줄이 없음 (2줄 포맷 위반, "
                "빈 줄이라도 있어야 함)"
            )
            points_tok: List[str] = []
        else:
            points_line = lines[i].strip()
            points_tok = points_line.split()
            i += 1
            bad = len(points_tok) % 3 != 0
            if not bad and points_tok:
                try:
                    [float(v) for v in points_tok]
                except ValueError:
                    bad = True
            if bad or points_line.startswith("#"):
                problems.append(
                    f"images.txt:{lineno + 1}: {name} 의 2D 포인트 줄이 (X Y POINT3D_ID) "
                    "묶음이 아님 — 빈 2D 포인트 줄이 빠진 것으로 보임 (2줄 포맷 위반)"
                )
        images.append(
            {
                "image_id": image_id,
                "qvec": qvec,
                "tvec": tvec,
                "camera_id": camera_id,
                "name": name,
                "num_points2d": len(points_tok) // 3,
                "line": lineno,
            }
        )
    return images, problems


def _count_points3d(path: Path) -> int:
    n = 0
    for raw in path.read_text(encoding="utf-8", errors="replace").splitlines():
        s = raw.strip()
        if s and not s.startswith("#"):
            n += 1
    return n


def _resolve_frame_path(root: Path, file_path: str) -> Path:
    """transforms.json 의 file_path → 실제 파일 경로 (확장자 없는 Blender 식도 허용)."""
    p = Path(file_path)
    full = p if p.is_absolute() else root / p
    if full.exists() or full.suffix:
        return full
    for ext in _IMAGE_EXTS:
        cand = full.with_name(full.name + ext)
        if cand.exists():
            return cand
    return full


def _image_key(root: Path, path: Path) -> str:
    """COLMAP NAME 과 맞춰 볼 키: `images/` 기준 상대 경로 (평평한 구조면 파일명)."""
    try:
        return path.resolve().relative_to((root / "images").resolve()).as_posix()
    except (ValueError, OSError):
        return path.name


# =============================================================================
# 검증 컨텍스트
# =============================================================================
@dataclass
class _Ctx:
    root: Path
    opts: Dict[str, Any]
    mode: Optional[str] = None
    meta: Optional[Dict[str, Any]] = None
    has_colmap: bool = False
    has_transforms: bool = False
    cameras: Dict[int, Dict[str, Any]] = field(default_factory=dict)
    colmap_images: List[Dict[str, Any]] = field(default_factory=list)
    transforms: Optional[Dict[str, Any]] = None
    ns_frames: List[Dict[str, Any]] = field(default_factory=list)
    # 광학 c2w 포즈. key = images/ 기준 상대 경로
    colmap_poses: Dict[str, np.ndarray] = field(default_factory=dict)
    ns_poses: Dict[str, np.ndarray] = field(default_factory=dict)
    # 영상별 선언 해상도 (w, h) 와 파일 경로
    declared_size: Dict[str, Tuple[int, int]] = field(default_factory=dict)
    image_paths: Dict[str, Path] = field(default_factory=dict)


def _check_layout(ctx: _Ctx) -> CheckResult:
    root = ctx.root
    problems: List[str] = []
    warnings: List[str] = []
    details: Dict[str, Any] = {}

    meta_path = root / "export_meta.json"
    declared_formats: Optional[List[str]] = None
    if meta_path.is_file():
        try:
            meta = json.loads(meta_path.read_text(encoding="utf-8"))
            if not isinstance(meta, dict):
                raise ValueError("최상위가 object 가 아님")
            ctx.meta = meta
            mode = meta.get("mode")
            if mode not in ("fisheye", "pinhole", "erp"):
                problems.append(f"export_meta.json: mode 값이 이상함 ({mode!r})")
            elif ctx.mode is None:
                ctx.mode = mode
            fmts = meta.get("formats")
            if isinstance(fmts, list):
                declared_formats = [str(f).lower() for f in fmts]
        except (ValueError, OSError) as e:
            problems.append(f"export_meta.json 을 읽지 못함: {e}")
    else:
        warnings.append("export_meta.json 없음 — mode 와 전/후면 짝은 파일명·카메라 모델로 추정")

    sparse = root / "colmap" / "sparse" / "0"
    colmap_dir_exists = (root / "colmap").exists()
    ctx.has_colmap = sparse.is_dir()
    ctx.has_transforms = (root / "transforms.json").is_file()
    if colmap_dir_exists and not ctx.has_colmap:
        problems.append("colmap/ 은 있는데 colmap/sparse/0/ 이 없음")

    if declared_formats is not None:
        if "colmap" in declared_formats and not ctx.has_colmap:
            problems.append("export_meta.formats 에 colmap 이 있는데 colmap/sparse/0/ 이 없음")
        if "nerfstudio" in declared_formats and not ctx.has_transforms:
            problems.append("export_meta.formats 에 nerfstudio 가 있는데 transforms.json 이 없음")
    if not ctx.has_colmap and not ctx.has_transforms:
        problems.append("colmap/sparse/0/ 도 transforms.json 도 없음 — 검증할 포즈가 없음")

    images_dir = root / "images"
    if not images_dir.is_dir():
        problems.append("images/ 디렉토리가 없음")

    if ctx.has_colmap:
        colmap_images = root / "colmap" / "images"
        if not colmap_images.exists():
            # 깨진 심볼릭 링크도 여기로 온다
            what = "깨진 심볼릭 링크" if colmap_images.is_symlink() else "없음"
            problems.append(f"colmap/images 가 {what} (3DGS 계열은 <colmap>/images 를 읽음)")

    formats = []
    if ctx.has_colmap:
        formats.append("colmap")
    if ctx.has_transforms:
        formats.append("nerfstudio")
    details["formats"] = formats
    details["export_meta"] = meta_path.is_file()
    if problems:
        return CheckResult("layout", FAIL, _summarize(problems), details)
    msg = f"포맷: {', '.join(formats)}"
    if warnings:
        return CheckResult("layout", WARN, msg + "\n" + _summarize(warnings), details)
    return CheckResult("layout", PASS, msg, details)


def _check_colmap(ctx: _Ctx) -> CheckResult:
    if not ctx.has_colmap:
        return CheckResult("colmap_parse", SKIP, "colmap/sparse/0/ 없음 (이 모드/포맷에서는 정상)")
    sparse = ctx.root / "colmap" / "sparse" / "0"
    problems: List[str] = []
    notes: List[str] = []
    for fname in ("cameras.txt", "images.txt", "points3D.txt"):
        if not (sparse / fname).is_file():
            problems.append(f"colmap/sparse/0/{fname} 없음")
    if problems:
        return CheckResult("colmap_parse", FAIL, _summarize(problems))

    cameras, cam_problems = parse_colmap_cameras(sparse / "cameras.txt")
    images, img_problems = parse_colmap_images(sparse / "images.txt")
    problems += cam_problems + img_problems
    ctx.cameras = cameras
    ctx.colmap_images = images
    if not cameras:
        problems.append("cameras.txt 에 카메라가 없음")
    if not images:
        problems.append("images.txt 에 영상이 없음")

    for cam_id, cam in cameras.items():
        intr = _colmap_intrinsics(cam)
        if intr and (intr["fx"] <= 0 or intr["fy"] <= 0):
            problems.append(f"카메라 {cam_id}: 초점거리가 양수가 아님")
    if ctx.mode in _MODE_COLMAP_MODELS:
        expected = _MODE_COLMAP_MODELS[ctx.mode]
        for cam_id, cam in cameras.items():
            if cam["model"] not in expected:
                problems.append(
                    f"카메라 {cam_id}: mode={ctx.mode} 인데 모델이 {cam['model']} "
                    f"(기대: {'/'.join(sorted(expected))})"
                )

    seen_ids: Dict[int, str] = {}
    seen_names: Dict[str, int] = {}
    colmap_images_dir = ctx.root / "colmap" / "images"
    for im in images:
        name = im["name"]
        if im["image_id"] in seen_ids:
            problems.append(f"IMAGE_ID {im['image_id']} 중복 ({seen_ids[im['image_id']]}, {name})")
        seen_ids[im["image_id"]] = name
        if name in seen_names:
            problems.append(f"NAME {name} 중복")
        seen_names[name] = im["image_id"]
        if im["camera_id"] not in cameras:
            problems.append(f"{name}: CAMERA_ID {im['camera_id']} 가 cameras.txt 에 없음")
        vals = im["qvec"] + im["tvec"]
        if not all(math.isfinite(v) for v in vals):
            problems.append(f"{name}: 포즈에 NaN/Inf")
            continue
        ctx.colmap_poses[name] = _colmap_w2c_to_optical_c2w(im["qvec"], im["tvec"])
        cam = cameras.get(im["camera_id"])
        if cam:
            ctx.declared_size.setdefault(name, (cam["width"], cam["height"]))
        ctx.image_paths.setdefault(name, ctx.root / "images" / name)
        if colmap_images_dir.exists() and not (colmap_images_dir / name).is_file():
            problems.append(f"colmap/images/{name} 없음")

    n_points = _count_points3d(sparse / "points3D.txt")
    if n_points == 0:
        notes.append("points3D.txt 가 비어 있음 (SfM 포인트 없이 포즈만 제공 — 정상)")
    details = {
        "num_cameras": len(cameras),
        "num_images": len(images),
        "num_points3d": n_points,
        "camera_models": sorted({c["model"] for c in cameras.values()}),
    }
    if problems:
        return CheckResult("colmap_parse", FAIL, _summarize(problems), details)
    msg = (f"카메라 {len(cameras)}개 ({', '.join(details['camera_models'])}), "
           f"영상 {len(images)}장, 3D 포인트 {n_points}개")
    if notes:
        msg += "\n" + "\n".join(notes)
    return CheckResult("colmap_parse", PASS, msg, details)


def _check_transforms(ctx: _Ctx) -> CheckResult:
    if not ctx.has_transforms:
        return CheckResult("transforms_parse", SKIP, "transforms.json 없음")
    path = ctx.root / "transforms.json"
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (ValueError, OSError) as e:
        return CheckResult("transforms_parse", FAIL, f"transforms.json 파싱 실패: {e}")
    if not isinstance(data, dict):
        return CheckResult("transforms_parse", FAIL, "transforms.json 최상위가 object 가 아님")
    ctx.transforms = data
    problems: List[str] = []

    model = data.get("camera_model")
    if model is None:
        problems.append("camera_model 필드 없음")
    elif model not in _NS_CAMERA_MODELS:
        problems.append(f"알 수 없는 camera_model {model!r}")
    elif ctx.mode in _MODE_NS_MODELS and model not in _MODE_NS_MODELS[ctx.mode]:
        problems.append(
            f"mode={ctx.mode} 인데 camera_model 이 {model} "
            f"(기대: {'/'.join(sorted(_MODE_NS_MODELS[ctx.mode]))})"
        )

    frames = data.get("frames")
    if not isinstance(frames, list) or not frames:
        problems.append("frames 가 비어 있거나 배열이 아님")
        return CheckResult("transforms_parse", FAIL, _summarize(problems))

    # EQUIRECTANGULAR 는 초점거리가 의미 없으므로 해상도만 요구한다.
    need = ("w", "h") if model == "EQUIRECTANGULAR" else ("fl_x", "fl_y", "cx", "cy", "w", "h")
    seen: Dict[str, int] = {}
    for idx, fr in enumerate(frames):
        tag = f"frames[{idx}]"
        if not isinstance(fr, dict):
            problems.append(f"{tag}: object 가 아님")
            continue
        fp = fr.get("file_path")
        if not isinstance(fp, str) or not fp:
            problems.append(f"{tag}: file_path 없음")
            continue
        tag = f"frames[{idx}] {fp}"
        missing = [k for k in need if fr.get(k, data.get(k)) is None]
        if missing:
            problems.append(f"{tag}: intrinsic 필드 없음 ({', '.join(missing)})")
        else:
            vals = {k: fr.get(k, data.get(k)) for k in need}
            try:
                if any(not math.isfinite(float(v)) or float(v) <= 0 for v in vals.values()):
                    problems.append(f"{tag}: intrinsic 값이 양의 유한값이 아님 {vals}")
            except (TypeError, ValueError):
                problems.append(f"{tag}: intrinsic 값이 숫자가 아님 {vals}")
        try:
            M = np.array(fr.get("transform_matrix"), dtype=np.float64)
        except (TypeError, ValueError):
            M = np.zeros((0,))
        if M.shape != (4, 4):
            problems.append(f"{tag}: transform_matrix 가 4x4 가 아님 (shape {M.shape})")
            continue
        if not np.all(np.isfinite(M)):
            problems.append(f"{tag}: transform_matrix 에 NaN/Inf")
            continue
        if not np.allclose(M[3], [0.0, 0.0, 0.0, 1.0], atol=1e-9):
            problems.append(f"{tag}: transform_matrix 마지막 행이 [0 0 0 1] 이 아님")
        full = _resolve_frame_path(ctx.root, fp)
        key = _image_key(ctx.root, full)
        if key in seen:
            problems.append(f"{tag}: frames[{seen[key]}] 와 같은 영상을 가리킴")
        seen[key] = idx
        # OpenGL c2w → 광학 c2w (열 y, z 부호 반전)
        ctx.ns_poses[key] = M @ _GL_FLIP
        ctx.ns_frames.append({"key": key, "frame": fr, "path": full})
        ctx.image_paths[key] = full
        try:
            ctx.declared_size[key] = (int(fr.get("w", data.get("w"))), int(fr.get("h", data.get("h"))))
        except (TypeError, ValueError):
            pass

    details = {"camera_model": model, "num_frames": len(frames)}
    if problems:
        return CheckResult("transforms_parse", FAIL, _summarize(problems), details)
    return CheckResult("transforms_parse", PASS, f"camera_model={model}, frames {len(frames)}개", details)


def _check_images(ctx: _Ctx) -> CheckResult:
    try:
        import cv2  # type: ignore
    except ImportError:
        return CheckResult("images", FAIL, "OpenCV(cv2) 를 import 할 수 없어 영상을 검사하지 못함 "
                                           "(apt install python3-opencv)")
    if not ctx.image_paths:
        return CheckResult("images", FAIL, "포즈 파일이 가리키는 영상이 하나도 없음")

    min_std = float(ctx.opts["min_image_std"])
    expected_size = ctx.opts.get("expected_size")
    sample = int(ctx.opts.get("image_sample") or 0)
    keys = sorted(ctx.image_paths)
    problems: List[str] = []

    # 존재 여부는 전부 확인하고, 디코딩(비용이 큼)은 --image-sample 이 있으면 균등 표본만.
    missing = [k for k in keys if not ctx.image_paths[k].is_file()]
    for k in missing:
        problems.append(f"{k}: 파일 없음 ({ctx.image_paths[k]})")
    missing_set = set(missing)
    present = [k for k in keys if k not in missing_set]
    if sample and len(present) > sample:
        idx = sorted({round(i * (len(present) - 1) / (sample - 1)) for i in range(sample)}) \
            if sample > 1 else [0]
        to_decode = [present[i] for i in idx]
    else:
        to_decode = present

    sizes: Dict[str, int] = {}
    for k in to_decode:
        path = ctx.image_paths[k]
        if path.stat().st_size == 0:
            problems.append(f"{k}: 0 바이트 파일")
            continue
        img = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
        if img is None or img.size == 0:
            problems.append(f"{k}: 디코딩 실패 (손상된 파일?)")
            continue
        h, w = img.shape[:2]
        sizes[f"{w}x{h}"] = sizes.get(f"{w}x{h}", 0) + 1
        declared = ctx.declared_size.get(k)
        if declared and declared != (w, h):
            problems.append(f"{k}: 해상도 {w}x{h} ≠ 선언값 {declared[0]}x{declared[1]}")
        if expected_size and tuple(expected_size) != (w, h):
            problems.append(f"{k}: 해상도 {w}x{h} ≠ 기대값 {expected_size[0]}x{expected_size[1]}")
        arr = np.asarray(img)
        if arr.dtype.kind == "f" and not np.all(np.isfinite(arr)):
            problems.append(f"{k}: NaN/Inf 픽셀 포함")
            continue
        color = arr[..., :3] if arr.ndim == 3 else arr   # 알파 채널은 밝기 판단에서 제외
        if float(color.max()) <= 0.0:
            problems.append(f"{k}: 전부 흑색 (max=0)")
        elif float(color.std()) < min_std:
            problems.append(f"{k}: 사실상 단색 (std={float(color.std()):.3f} < {min_std})")

    # 참조되지 않은 파일 (실패는 아님)
    orphans: List[str] = []
    images_dir = ctx.root / "images"
    if images_dir.is_dir():
        referenced = {ctx.image_paths[k].resolve() for k in present}
        for p in sorted(images_dir.rglob("*")):
            if p.is_file() and p.suffix.lower() in _IMAGE_EXTS and p.resolve() not in referenced:
                orphans.append(p.relative_to(images_dir).as_posix())

    details = {
        "num_referenced": len(keys),
        "num_decoded": len(to_decode),
        "resolutions": sizes,
        "num_unreferenced": len(orphans),
    }
    if problems:
        return CheckResult("images", FAIL, f"{len(keys)}장 중 문제 {len(problems)}건\n"
                           + _summarize(problems), details)
    res = ", ".join(f"{k}×{v}장" for k, v in sorted(sizes.items()))
    msg = f"{len(keys)}장 존재, {len(to_decode)}장 디코딩 OK ({res})"
    if orphans:
        return CheckResult("images", WARN, msg + f"\nimages/ 에 포즈가 없는 파일 {len(orphans)}개: "
                           + ", ".join(orphans[:4]) + (" ..." if len(orphans) > 4 else ""), details)
    return CheckResult("images", PASS, msg, details)


def _check_rotations(ctx: _Ctx) -> CheckResult:
    tol = float(ctx.opts["ortho_tol"])
    det_tol = float(ctx.opts["det_tol"])
    sources = [("colmap", ctx.colmap_poses), ("transforms", ctx.ns_poses)]
    total = sum(len(p) for _, p in sources)
    if total == 0:
        return CheckResult("rotation_validity", FAIL, "검사할 포즈가 없음")
    problems: List[str] = []
    worst_ortho, worst_det = 0.0, 0.0
    for src, poses in sources:
        for key in sorted(poses):
            R = poses[key][:3, :3]
            ortho = float(np.linalg.norm(R.T @ R - np.eye(3)))
            det = float(np.linalg.det(R))
            worst_ortho = max(worst_ortho, ortho)
            worst_det = max(worst_det, abs(det - 1.0))
            if ortho >= tol:
                problems.append(f"[{src}] {key}: ||R^T R − I|| = {ortho:.3e} ≥ {tol:g} (직교 아님)")
            elif abs(det - 1.0) >= det_tol:
                hint = " (반사 — 왼손 좌표계)" if det < 0 else ""
                problems.append(f"[{src}] {key}: det(R) = {det:+.6f} ≠ +1{hint}")
    details = {"num_poses": total, "max_ortho_error": worst_ortho, "max_det_error": worst_det}
    if problems:
        return CheckResult("rotation_validity", FAIL, f"포즈 {total}개 중 {len(problems)}개 불량\n"
                           + _summarize(problems), details)
    return CheckResult(
        "rotation_validity", PASS,
        f"포즈 {total}개 — max ||R^T R − I|| = {worst_ortho:.2e}, max |det−1| = {worst_det:.2e}",
        details,
    )


def _ns_intrinsics(ctx: _Ctx, frame: Dict[str, Any]) -> Dict[str, float]:
    top = ctx.transforms or {}
    out: Dict[str, float] = {}
    for src, dst in (("fl_x", "fx"), ("fl_y", "fy"), ("cx", "cx"), ("cy", "cy"),
                     ("k1", "k1"), ("k2", "k2"), ("k3", "k3"), ("k4", "k4")):
        v = frame.get(src, top.get(src))
        if v is not None:
            out[dst] = float(v)
    return out


def _check_consistency(ctx: _Ctx) -> CheckResult:
    name = "colmap_transforms_consistency"
    if not (ctx.has_colmap and ctx.has_transforms):
        return CheckResult(name, SKIP, "COLMAP 과 transforms.json 이 둘 다 있을 때만 검사")
    if not ctx.colmap_poses or not ctx.ns_poses:
        return CheckResult(name, FAIL, "한쪽 포맷에서 포즈를 읽지 못해 비교할 수 없음")
    pos_tol = float(ctx.opts["pose_pos_tol_m"])
    rot_tol = float(ctx.opts["pose_rot_tol_deg"])
    intr_tol = float(ctx.opts["intrinsics_tol"])
    problems: List[str] = []

    only_colmap = sorted(set(ctx.colmap_poses) - set(ctx.ns_poses))
    only_ns = sorted(set(ctx.ns_poses) - set(ctx.colmap_poses))
    if only_colmap:
        problems.append(f"COLMAP 에만 있는 영상 {len(only_colmap)}장: {', '.join(only_colmap[:4])}")
    if only_ns:
        problems.append(f"transforms.json 에만 있는 영상 {len(only_ns)}장: {', '.join(only_ns[:4])}")

    max_pos, max_rot = 0.0, 0.0
    common = sorted(set(ctx.colmap_poses) & set(ctx.ns_poses))
    for key in common:
        A, B = ctx.colmap_poses[key], ctx.ns_poses[key]
        dpos = float(np.linalg.norm(A[:3, 3] - B[:3, 3]))
        drot = _rotation_angle_deg(A[:3, :3].T @ B[:3, :3])
        max_pos, max_rot = max(max_pos, dpos), max(max_rot, drot)
        if dpos > pos_tol or drot > rot_tol:
            problems.append(
                f"{key}: 포즈 불일치 — 위치 차 {dpos:.4f} m (허용 {pos_tol:g}), "
                f"회전 차 {drot:.3f}° (허용 {rot_tol:g})"
            )

    # 내부 파라미터 / 해상도 / 카메라 모델
    ns_model = (ctx.transforms or {}).get("camera_model")
    cam_by_name = {im["name"]: ctx.cameras.get(im["camera_id"]) for im in ctx.colmap_images}
    frame_by_key = {f["key"]: f["frame"] for f in ctx.ns_frames}
    compatible = {
        "OPENCV_FISHEYE": {"OPENCV_FISHEYE"},
        "PINHOLE": {"PINHOLE", "OPENCV"},
        "SIMPLE_PINHOLE": {"PINHOLE", "OPENCV", "SIMPLE_PINHOLE"},
        "OPENCV": {"OPENCV"},
    }
    reported_model = False
    for key in common:
        cam = cam_by_name.get(key)
        if not cam:
            continue
        if (not reported_model and cam["model"] in compatible
                and ns_model not in compatible[cam["model"]]):
            problems.append(f"카메라 모델 불일치: COLMAP {cam['model']} vs transforms.json {ns_model}")
            reported_model = True
        ci = _colmap_intrinsics(cam)
        ni = _ns_intrinsics(ctx, frame_by_key[key])
        if ci is None:
            continue
        diffs = []
        for k, cv in ci.items():
            nv = ni.get(k, 0.0 if k.startswith("k") else None)
            if nv is None:
                continue
            if abs(cv - nv) > intr_tol:
                diffs.append(f"{k}: {cv:g} vs {nv:g}")
        csize = (cam["width"], cam["height"])
        fr = frame_by_key[key]
        top = ctx.transforms or {}
        try:
            nsize = (int(fr.get("w", top.get("w"))), int(fr.get("h", top.get("h"))))
            if csize != nsize:
                diffs.append(f"해상도: {csize[0]}x{csize[1]} vs {nsize[0]}x{nsize[1]}")
        except (TypeError, ValueError):
            pass
        if diffs:
            problems.append(f"{key}: intrinsic 불일치 (COLMAP vs transforms) — " + "; ".join(diffs))

    details = {"num_compared": len(common), "max_position_diff_m": max_pos,
               "max_rotation_diff_deg": max_rot}
    if problems:
        return CheckResult(name, FAIL, _summarize(problems), details)
    return CheckResult(
        name, PASS,
        f"{len(common)}장 일치 — 최대 위치 차 {max_pos:.2e} m, 최대 회전 차 {max_rot:.2e}°", details,
    )


def _pair_front_rear(ctx: _Ctx, keys: Sequence[str]) -> Tuple[Dict[int, Dict[str, str]], List[str]]:
    """영상 키들을 {keyframe_index: {"front": key, "rear": key}} 로 묶는다.

    export_meta.json 의 frames[{file_path, keyframe_index, camera}] 를 우선 쓰고,
    없는 영상은 파일명 `NNNNNN_front.png` / `NNNNNN_rear.png` 규칙으로 추정한다.
    """
    by_meta: Dict[str, Tuple[int, str]] = {}
    if ctx.meta and isinstance(ctx.meta.get("frames"), list):
        for fr in ctx.meta["frames"]:
            if not isinstance(fr, dict):
                continue
            fp, kf, cam = fr.get("file_path"), fr.get("keyframe_index"), fr.get("camera")
            if isinstance(fp, str) and cam in ("front", "rear") and kf is not None:
                try:
                    key = _image_key(ctx.root, _resolve_frame_path(ctx.root, fp))
                    by_meta[key] = (int(kf), cam)
                except (TypeError, ValueError):
                    continue
    pairs: Dict[int, Dict[str, str]] = {}
    unknown: List[str] = []
    for key in keys:
        if key in by_meta:
            kf, cam = by_meta[key]
        else:
            m = _FRONT_REAR_RE.match(Path(key).name)
            if not m:
                unknown.append(key)
                continue
            kf, cam = int(m.group(1)), m.group(2)
        pairs.setdefault(kf, {})[cam] = key
    return pairs, unknown


def _check_front_rear(ctx: _Ctx) -> CheckResult:
    name = "front_rear_rig"
    if ctx.mode != "fisheye":
        return CheckResult(name, SKIP, f"fisheye 모드에서만 검사 (현재 mode={ctx.mode or '알 수 없음'})")
    exp_base = float(ctx.opts["expected_baseline_m"])
    base_tol = float(ctx.opts["baseline_tol_m"])
    exp_angle = float(ctx.opts["expected_relative_angle_deg"])
    ang_tol = float(ctx.opts["angle_tol_deg"])

    sources = [(s, p) for s, p in (("transforms", ctx.ns_poses), ("colmap", ctx.colmap_poses)) if p]
    if not sources:
        return CheckResult(name, FAIL, "검사할 포즈가 없음")
    problems: List[str] = []
    stats: Dict[str, Any] = {}
    for src, poses in sources:
        pairs, unknown = _pair_front_rear(ctx, sorted(poses))
        if unknown:
            problems.append(f"[{src}] 전/후면을 알 수 없는 영상 {len(unknown)}장: "
                            + ", ".join(unknown[:4]))
        angles: List[float] = []
        baselines: List[float] = []
        n_pairs = 0
        for kf in sorted(pairs):
            pr = pairs[kf]
            if "front" not in pr or "rear" not in pr:
                have = "front" if "front" in pr else "rear"
                problems.append(f"[{src}] 키프레임 {kf}: {have} 만 있고 짝이 없음")
                continue
            n_pairs += 1
            Tf, Tr = poses[pr["front"]], poses[pr["rear"]]
            Rf, Rr = Tf[:3, :3], Tr[:3, :3]
            rel_angle = _rotation_angle_deg(Rf.T @ Rr)
            axis_angle = _angle_between_deg(Rf[:, 2], Rr[:, 2])   # 광축(+Z) 사이 각
            up_angle = _angle_between_deg(-Rf[:, 1], -Rr[:, 1])   # 영상 위쪽(−Y) 사이 각
            d = Tf[:3, 3] - Tr[:3, 3]
            baseline = float(np.linalg.norm(d))
            angles.append(rel_angle)
            baselines.append(baseline)
            bad: List[str] = []
            if abs(rel_angle - exp_angle) > ang_tol:
                bad.append(f"상대 회전 {rel_angle:.2f}° (기대 {exp_angle:g}±{ang_tol:g})")
            if abs(axis_angle - exp_angle) > ang_tol:
                bad.append(f"광축 사이 각 {axis_angle:.2f}° (기대 {exp_angle:g}±{ang_tol:g})")
            # 후면 = 전면을 수직축(광학 Y)으로 180° 돌린 것 → 영상의 위쪽은 같아야 한다.
            if abs(exp_angle - 180.0) < 1e-9 and up_angle > ang_tol:
                bad.append(f"전·후면의 위쪽 방향이 {up_angle:.2f}° 어긋남 (한쪽이 뒤집힘?)")
            if abs(baseline - exp_base) > base_tol:
                bad.append(f"베이스라인 {baseline:.4f} m (기대 {exp_base:g}±{base_tol:g})")
            elif baseline > 1e-9 and abs(exp_angle - 180.0) < 1e-9:
                # 등을 맞댄 리그: 각 카메라는 상대 카메라 반대쪽(바깥)을 봐야 한다. 즉
                # 후면→전면 벡터가 전면 광축과 나란해야 한다. 180° 면 서로 마주 보는
                # 것이고(축 규약 오류), 그 사이 값이면 베이스라인이 광축에서 벗어난 것.
                # (전/후면 라벨이 통째로 바뀐 경우는 리그가 대칭이라 여기서 구분할 수 없다)
                fwd = _angle_between_deg(d, Rf[:, 2])
                if fwd > max(ang_tol, 1.0) + math.degrees(math.atan2(base_tol, exp_base)):
                    why = "두 카메라가 서로 마주 봄 — 축 규약 오류?" if fwd > 150.0 \
                        else "베이스라인이 광축 방향이 아님"
                    bad.append(f"후면→전면 방향이 전면 광축과 {fwd:.1f}° 어긋남 ({why})")
            if bad:
                problems.append(f"[{src}] 키프레임 {kf}: " + "; ".join(bad))
        if n_pairs == 0 and not problems:
            problems.append(f"[{src}] 전/후면 쌍이 하나도 없음")
        if angles:
            stats[src] = {
                "num_pairs": n_pairs,
                "relative_angle_deg": [min(angles), max(angles)],
                "baseline_m": [min(baselines), max(baselines)],
            }
    if problems:
        return CheckResult(name, FAIL, _summarize(problems), stats)
    s = stats[sources[0][0]]
    return CheckResult(
        name, PASS,
        f"{s['num_pairs']}쌍 — 상대 회전 {s['relative_angle_deg'][0]:.3f}~{s['relative_angle_deg'][1]:.3f}°, "
        f"베이스라인 {s['baseline_m'][0]:.4f}~{s['baseline_m'][1]:.4f} m", stats,
    )


# =============================================================================
# 프러스텀 PLY
# =============================================================================
def write_frustum_ply(
    path: Path,
    poses: Dict[str, np.ndarray],
    *,
    depth: float = 0.15,
    half_fov_deg: float = 35.0,
) -> int:
    """카메라 프러스텀 와이어프레임을 ASCII PLY(vertex + edge)로 저장한다.

    poses: {영상 이름: 광학 프레임 c2w 4×4}. 이름이 `*_front.*` 면 청록, `*_rear.*` 면
    주황, 그 외는 회색으로 칠한다. 카메라 1대 = 꼭짓점 5개(중심 + 밑면 4) + 선분 8개.

    Open3D 없이 직접 쓴다(형식이 단순하고, CPU-only 환경에서도 항상 만들 수 있게).
    `open3d.io.read_line_set()`, MeshLab, CloudCompare 에서 열 수 있다.
    반환: 기록한 카메라 수.
    """
    h = depth * math.tan(math.radians(half_fov_deg))
    local = np.array(
        [[0, 0, 0], [-h, -h, depth], [h, -h, depth], [h, h, depth], [-h, h, depth]],
        dtype=np.float64,
    )
    local_edges = [(0, 1), (0, 2), (0, 3), (0, 4), (1, 2), (2, 3), (3, 4), (4, 1)]
    vertices: List[str] = []
    edges: List[str] = []
    for n, key in enumerate(sorted(poses)):
        T = poses[key]
        stem = Path(key).stem
        if stem.endswith("_front"):
            color = (0, 217, 217)
        elif stem.endswith("_rear"):
            color = (255, 140, 0)
        else:
            color = (200, 200, 200)
        world = local @ T[:3, :3].T + T[:3, 3]
        for p in world:
            vertices.append(f"{p[0]:.6f} {p[1]:.6f} {p[2]:.6f} {color[0]} {color[1]} {color[2]}")
        for a, b in local_edges:
            edges.append(f"{n * 5 + a} {n * 5 + b} {color[0]} {color[1]} {color[2]}")
    header = [
        "ply",
        "format ascii 1.0",
        "comment camera frustums (optical frame: +Z forward, +X right, +Y down)",
        "comment generated by dt_capture_bridge reconstruct_runner",
        f"element vertex {len(vertices)}",
        "property float x",
        "property float y",
        "property float z",
        "property uchar red",
        "property uchar green",
        "property uchar blue",
        f"element edge {len(edges)}",
        "property int vertex1",
        "property int vertex2",
        "property uchar red",
        "property uchar green",
        "property uchar blue",
        "end_header",
    ]
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(header + vertices + edges) + "\n", encoding="ascii")
    return len(poses)


def _check_frustum_ply(ctx: _Ctx) -> CheckResult:
    target = ctx.opts.get("frustum_ply")
    if not target:
        return CheckResult("frustum_ply", SKIP, "--frustum-ply 미지정")
    poses = ctx.ns_poses or ctx.colmap_poses
    if not poses:
        return CheckResult("frustum_ply", WARN, "포즈가 없어 프러스텀 PLY 를 만들지 못함")
    try:
        n = write_frustum_ply(Path(target), poses, depth=float(ctx.opts["frustum_depth"]))
    except OSError as e:
        return CheckResult("frustum_ply", WARN, f"프러스텀 PLY 저장 실패: {e}")
    return CheckResult("frustum_ply", PASS, f"카메라 {n}대 → {target}", {"path": str(target)})


# =============================================================================
# 공개 API
# =============================================================================
def verify_dataset(
    dataset_dir,
    *,
    mode: Optional[str] = None,
    expected_baseline_m: float = 0.06,
    baseline_tol_m: float = 0.005,
    expected_relative_angle_deg: float = 180.0,
    angle_tol_deg: float = 1.0,
    ortho_tol: float = 1e-5,
    det_tol: float = 1e-5,
    pose_pos_tol_m: float = 1e-3,
    pose_rot_tol_deg: float = 0.05,
    intrinsics_tol: float = 1e-3,
    min_image_std: float = 1.0,
    expected_size: Optional[Tuple[int, int]] = None,
    image_sample: int = 0,
    frustum_ply=None,
    frustum_depth: float = 0.15,
) -> VerificationReport:
    """`dataset_exporter` 출력 디렉토리를 검증한다.

    Parameters
    ----------
    dataset_dir: exporter 의 --output-dir.
    mode: "fisheye" | "pinhole" | "erp". None 이면 export_meta.json → 카메라 모델 순으로 추정.
    expected_baseline_m, baseline_tol_m: 전·후면 광학 중심 간 거리 (Section 2.3: 0.03 + 0.03).
    expected_relative_angle_deg, angle_tol_deg: 전·후면 상대 회전각.
    ortho_tol, det_tol: ||R^T R − I||_F, |det(R) − 1| 허용치.
    pose_pos_tol_m, pose_rot_tol_deg: COLMAP ↔ transforms.json 포즈 일치 허용치
        (텍스트로 저장하며 생기는 반올림을 감안한 값).
    intrinsics_tol: COLMAP ↔ transforms.json 내부 파라미터 일치 허용치 [px].
    min_image_std: 픽셀 표준편차가 이보다 작으면 "단색" 으로 실패.
    expected_size: (w, h). 주면 모든 영상이 이 해상도여야 한다.
    image_sample: 0 이면 전부 디코딩, N 이면 균등하게 N 장만 (존재 여부는 항상 전부 확인).
    frustum_ply: 경로를 주면 카메라 프러스텀 와이어프레임 PLY 를 저장.

    Returns
    -------
    VerificationReport — `.ok` 가 전체 판정, `.checks` 가 검사별 PASS/FAIL/WARN/SKIP.
    데이터셋이 아무리 망가져 있어도 예외를 던지지 않고 FAIL 로 보고한다.
    """
    root = Path(dataset_dir).expanduser()
    report = VerificationReport(dataset_dir=str(root))
    if not root.is_dir():
        report.checks.append(CheckResult("layout", FAIL, f"데이터셋 디렉토리가 없음: {root}"))
        return report
    if mode is not None and mode not in ("fisheye", "pinhole", "erp"):
        report.checks.append(CheckResult("layout", FAIL, f"알 수 없는 mode: {mode!r}"))
        return report

    ctx = _Ctx(
        root=root,
        mode=mode,
        opts={
            "expected_baseline_m": expected_baseline_m,
            "baseline_tol_m": baseline_tol_m,
            "expected_relative_angle_deg": expected_relative_angle_deg,
            "angle_tol_deg": angle_tol_deg,
            "ortho_tol": ortho_tol,
            "det_tol": det_tol,
            "pose_pos_tol_m": pose_pos_tol_m,
            "pose_rot_tol_deg": pose_rot_tol_deg,
            "intrinsics_tol": intrinsics_tol,
            "min_image_std": min_image_std,
            "expected_size": expected_size,
            "image_sample": image_sample,
            "frustum_ply": frustum_ply,
            "frustum_depth": frustum_depth,
        },
    )

    def run(name: str, fn: Callable[[_Ctx], CheckResult]) -> None:
        # 망가진 입력 때문에 검사 코드가 예외를 내더라도 러너가 죽지 않게 FAIL 로 바꾼다.
        try:
            report.checks.append(fn(ctx))
        except Exception as e:  # noqa: BLE001
            report.checks.append(
                CheckResult(name, FAIL, f"검사 중 예외 발생: {type(e).__name__}: {e}")
            )

    run("layout", _check_layout)
    run("colmap_parse", _check_colmap)
    run("transforms_parse", _check_transforms)
    if ctx.mode is None:
        ctx.mode = _infer_mode(ctx)
    run("images", _check_images)
    run("rotation_validity", _check_rotations)
    run("colmap_transforms_consistency", _check_consistency)
    run("front_rear_rig", _check_front_rear)
    run("frustum_ply", _check_frustum_ply)

    report.mode = ctx.mode
    report.formats = [f for f, on in (("colmap", ctx.has_colmap), ("nerfstudio", ctx.has_transforms)) if on]
    report.num_images = len(ctx.image_paths)
    return report


def _infer_mode(ctx: _Ctx) -> Optional[str]:
    """export_meta.json 이 없을 때 카메라 모델로 mode 를 추정한다."""
    models = {c["model"] for c in ctx.cameras.values()}
    ns_model = (ctx.transforms or {}).get("camera_model")
    if "OPENCV_FISHEYE" in models or ns_model == "OPENCV_FISHEYE":
        return "fisheye"
    if ns_model == "EQUIRECTANGULAR":
        return "erp"
    if models & {"PINHOLE", "SIMPLE_PINHOLE"} or ns_model in ("PINHOLE", "OPENCV"):
        return "pinhole"
    return None


# =============================================================================
# 외부 복원 백엔드
# =============================================================================
# 아래 명령줄은 각 프로젝트의 공식 문서에서 확인한 옵션만 쓴다 (2026-12 확인).
#
# [nerfstudio]  https://docs.nerf.studio/nerfology/methods/splat.html
#   - "To run splatfacto, run `ns-train splatfacto --data <data>`"
#   - 어안/등장방형 지원 여부: "Currently, no" (splatfacto 는 원근 카메라 가정)
#     → fisheye / erp 데이터셋은 `ns-train nerfacto --data <data>` 로 안내한다.
#   - 내보내기: `ns-export gaussian-splat --load-config <config> --output-dir exports/splat`
#   - transforms.json 규약: https://docs.nerf.studio/quickstart/data_conventions.html
#
# [3dgs]  https://github.com/graphdeco-inria/gaussian-splatting (README)
#   - `python train.py -s <path to COLMAP or NeRF Synthetic dataset>` , `-m <model path>`
#   - 입력 레이아웃: <location>/images, <location>/sparse/0/{cameras,images,points3D}
#     (scene/dataset_readers.py 는 .bin 읽기에 실패하면 .txt 로 넘어간다)
#   - "the camera models must be either a SIMPLE_PINHOLE or PINHOLE camera"
#     → `dataset_exporter --mode pinhole` 로 만든 데이터셋만 넣을 수 있다.
#   - `python render.py -m <model path>`, `python metrics.py -m <model path>`
#
# [fisheye-gs]  https://github.com/zmliao/Fisheye-GS (README)
#   - `python train.py -s <dataset> -m <model> --bs 3 --ds 1
#        --camera_model <FISHEYE/PINHOLE> --train_random_background`
#   - 환경: `conda env create --file environment.yml` / `conda activate fisheye_gs`
#   - README 는 ScanNet++ 데이터 준비(prepare_scannetpp.py)만 설명한다. 우리 COLMAP
#     텍스트 레이아웃을 그대로 읽는지는 README 로 확인되지 않았다 → 안내문에 명시.
@dataclass
class BackendPlan:
    """백엔드 실행 계획: 실행할 명령, 실행 가능 여부, 사용자 안내."""

    backend: str
    commands: List[List[str]] = field(default_factory=list)
    cwd: Optional[str] = None
    runnable: bool = False
    blockers: List[str] = field(default_factory=list)   # 실행할 수 없는 이유
    notes: List[str] = field(default_factory=list)      # 참고 사항
    guide: List[str] = field(default_factory=list)      # 설치/준비 안내


def _detect_gpu() -> Tuple[bool, str]:
    """NVIDIA GPU 유무. (있음?, 설명)"""
    exe = shutil.which("nvidia-smi")
    if not exe:
        return False, "nvidia-smi 없음"
    try:
        res = subprocess.run(
            [exe, "--query-gpu=name,memory.total", "--format=csv,noheader"],
            stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, timeout=15,
        )
    except (OSError, subprocess.SubprocessError) as e:
        return False, f"nvidia-smi 실행 실패: {e}"
    out = (res.stdout or "").strip()
    if res.returncode != 0 or not out:
        return False, f"nvidia-smi 가 GPU 를 보고하지 않음 (rc={res.returncode})"
    return True, out.splitlines()[0]


def _module_available(name: str) -> bool:
    try:
        return importlib.util.find_spec(name) is not None
    except (ImportError, ValueError):
        return False


def _open3d_usable() -> Tuple[bool, str]:
    """open3d 를 실제로 import 할 수 있는지. (가능?, 버전 또는 실패 이유)

    find_spec 만으로는 부족하다. 패키지는 깔려 있는데 공유 라이브러리가 없어 import 가
    실패하는 경우가 있어서(예: macOS 휠의 libusb 의존) 직접 import 해 본다.
    """
    if not _module_available("open3d"):
        return False, "open3d 모듈이 설치되어 있지 않음"
    try:
        import open3d  # type: ignore

        return True, str(getattr(open3d, "__version__", "?"))
    except Exception as e:  # noqa: BLE001 - ImportError 외에 OSError 등도 난다
        first = str(e).strip().splitlines()[0] if str(e).strip() else type(e).__name__
        return False, f"open3d 가 설치되어 있지만 import 에 실패함: {first[:200]}"


def _reexport_hint(mode: str) -> str:
    return (
        "ros2 run dt_capture_bridge dataset_exporter --session-dir <session_dir> "
        "--intrinsics <fisheye_intrinsics.yaml> --output-dir <new_output_dir> "
        f"--formats colmap,nerfstudio --mode {mode}"
    )


def plan_backend(
    backend: str,
    dataset_dir,
    report: VerificationReport,
    *,
    output_dir=None,
    tool_dir=None,
    frustum_ply=None,
) -> BackendPlan:
    """백엔드별 실행 계획을 만든다 (아무것도 실행하지 않는다)."""
    root = Path(dataset_dir).expanduser().resolve()
    out = Path(output_dir).expanduser().resolve() if output_dir else root / f"recon_{backend}"
    plan = BackendPlan(backend=backend)
    mode = report.mode
    has_gpu, gpu_desc = _detect_gpu()
    # 3DGS 계열은 "그 저장소의 conda 환경을 활성화한 셸" 에서 돌려야 하므로 PATH 의 python 을 쓴다.
    python = "python" if shutil.which("python") else sys.executable

    if backend == "open3d-preview":
        ply = Path(frustum_ply).expanduser() if frustum_ply else root / "camera_frustums.ply"
        plan.notes.append(f"카메라 프러스텀 PLY: {ply}")
        usable, why = _open3d_usable()
        if usable:
            plan.runnable = True
            plan.notes.append(f"open3d {why} 사용 가능")
        else:
            plan.blockers.append(why)
            plan.guide += [
                "pip install open3d    # 설치 후 다시 실행하면 창으로 볼 수 있습니다",
                f"또는 PLY 를 MeshLab / CloudCompare 로 여세요: {ply}",
            ]
        plan.commands.append([
            sys.executable, "-c",
            "import open3d as o3d, sys; "
            "ls = o3d.io.read_line_set(sys.argv[1]); "
            "o3d.visualization.draw_geometries([ls, "
            "o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.5)])",
            str(ply),
        ])
        return plan

    if backend == "nerfstudio":
        if "nerfstudio" not in report.formats:
            plan.blockers.append("transforms.json 이 없음 (dataset_exporter --formats 에 nerfstudio 포함 필요)")
        if mode == "pinhole":
            method = "splatfacto"
        else:
            method = "nerfacto"
            plan.notes.append(
                f"mode={mode}: splatfacto 는 원근(pinhole) 카메라만 지원하므로 nerfacto 를 씁니다. "
                "Gaussian Splatting 을 원하면 pinhole 로 다시 내보내세요:\n    " + _reexport_hint("pinhole")
            )
        plan.commands.append(["ns-train", method, "--data", str(root)])
        plan.cwd = str(out)
        plan.notes.append(f"학습 결과는 작업 디렉토리 {out}/outputs/ 아래에 저장됩니다.")
        if method == "splatfacto":
            plan.notes.append(
                "학습 후 내보내기: ns-export gaussian-splat --load-config <outputs/.../config.yml> "
                "--output-dir exports/splat"
            )
        if not shutil.which("ns-train"):
            plan.blockers.append("ns-train 실행 파일이 PATH 에 없음 (nerfstudio 미설치)")
            plan.guide += [
                "nerfstudio 설치: https://docs.nerf.studio/quickstart/installation.html",
                "  (CUDA 대응 PyTorch 설치 후) pip install nerfstudio",
            ]
        if not has_gpu:
            plan.blockers.append(f"NVIDIA GPU 를 찾지 못함 ({gpu_desc}) — 학습에는 CUDA GPU 가 필요")
        plan.runnable = not plan.blockers
        return plan

    if backend in ("3dgs", "fisheye-gs"):
        env_name = "GAUSSIAN_SPLATTING_DIR" if backend == "3dgs" else "FISHEYE_GS_DIR"
        repo_url = ("https://github.com/graphdeco-inria/gaussian-splatting" if backend == "3dgs"
                    else "https://github.com/zmliao/Fisheye-GS")
        repo = tool_dir or os.environ.get(env_name)
        repo_path = Path(repo).expanduser().resolve() if repo else None
        source = root / "colmap"
        if "colmap" not in report.formats:
            plan.blockers.append("colmap/sparse/0/ 이 없음 (dataset_exporter --formats 에 colmap 포함 필요)")

        if backend == "3dgs":
            cmd = [python, "train.py", "-s", str(source), "-m", str(out)]
            if mode != "pinhole":
                plan.blockers.append(
                    f"mode={mode}: 원본 3DGS 는 SIMPLE_PINHOLE / PINHOLE 카메라만 지원합니다. "
                    "pinhole 로 다시 내보내세요:\n    " + _reexport_hint("pinhole")
                )
            colmap = report.get("colmap_parse")
            if colmap and colmap.details.get("num_points3d") == 0:
                plan.notes.append(
                    "points3D.txt 가 비어 있습니다. 원본 3DGS 는 SfM 포인트로 가우시안을 초기화하므로 "
                    "빈 포인트로는 학습이 시작되지 않을 수 있습니다. COLMAP 의 point_triangulator 로 "
                    "포인트를 만들거나, 무작위 초기화를 지원하는 nerfstudio(splatfacto) 백엔드를 쓰세요."
                )
            plan.notes.append("학습 후: python render.py -m <model_path> / python metrics.py -m <model_path>")
        else:
            cam_model = "PINHOLE" if mode == "pinhole" else "FISHEYE"
            cmd = [python, "train.py", "-s", str(source), "-m", str(out),
                   "--bs", "3", "--ds", "1", "--camera_model", cam_model,
                   "--train_random_background"]
            if mode == "erp":
                plan.blockers.append(
                    "mode=erp: Fisheye-GS 는 FISHEYE / PINHOLE 카메라 모델만 받습니다. "
                    "fisheye 로 다시 내보내세요:\n    " + _reexport_hint("fisheye")
                )
            plan.notes.append(
                "Fisheye-GS README 는 ScanNet++ 데이터 준비 절차만 설명합니다. 이 데이터셋의 COLMAP "
                "텍스트 레이아웃(colmap/images + colmap/sparse/0)을 그대로 읽는지는 확인되지 않았으니, "
                "로더 에러가 나면 저장소의 scene/dataset_readers.py 가 기대하는 경로에 맞춰 주세요."
            )
        plan.commands.append(cmd)

        if repo_path is None:
            plan.blockers.append(f"저장소 경로를 모름 — --tool-dir 또는 환경변수 {env_name} 로 지정")
            plan.cwd = f"<{repo_url.rsplit('/', 1)[-1]} 저장소>"
        elif not (repo_path / "train.py").is_file():
            plan.blockers.append(f"{repo_path} 에 train.py 가 없음")
            plan.cwd = str(repo_path)
        else:
            plan.cwd = str(repo_path)
        if not has_gpu:
            plan.blockers.append(f"NVIDIA GPU 를 찾지 못함 ({gpu_desc}) — 학습에는 CUDA GPU 가 필요")
        if any("저장소" in b or "train.py" in b for b in plan.blockers):
            plan.guide += [
                f"git clone --recursive {repo_url}",
                "저장소 README 의 환경 설정(conda env create --file environment.yml)을 마친 뒤, "
                "그 환경을 활성화한 셸에서 다시 실행하세요.",
            ]
        plan.runnable = not plan.blockers
        return plan

    plan.blockers.append(f"알 수 없는 백엔드: {backend}")
    return plan


def _print_plan(plan: BackendPlan) -> None:
    print(f"\n== 복원 백엔드: {plan.backend} ==")
    for n in plan.notes:
        print(f"참고: {n}")
    if plan.commands:
        print("실행 명령:")
        if plan.cwd:
            print(f"  cd {shlex.quote(plan.cwd)}")
        for cmd in plan.commands:
            print("  " + " ".join(shlex.quote(c) for c in cmd))
    if plan.blockers:
        print("지금 이 환경에서는 실행하지 않습니다:")
        for b in plan.blockers:
            print(f"  - {b}")
    if plan.guide:
        print("준비 방법:")
        for g in plan.guide:
            print(f"  {g}")


def _run_backend(plan: BackendPlan, *, dry_run: bool, show: bool) -> int:
    """계획을 출력하고, 실행 가능하면 실행한다. 반환값 = 프로세스 종료 코드."""
    _print_plan(plan)
    if plan.backend == "open3d-preview":
        if not plan.runnable:
            return 0
        if not show:
            print("open3d 가 설치되어 있습니다. 창으로 보려면 --show 를 붙이세요 (디스플레이 필요).")
            return 0
    if not plan.runnable:
        print("(위 명령은 툴과 GPU 가 준비된 환경에서 그대로 실행하면 됩니다.)")
        return 0
    if dry_run:
        print("(--dry-run: 실행하지 않음)")
        return 0
    cwd = plan.cwd
    try:
        if cwd:
            Path(cwd).mkdir(parents=True, exist_ok=True)
        for cmd in plan.commands:
            print("$ " + " ".join(shlex.quote(c) for c in cmd), flush=True)
            rc = subprocess.run(cmd, cwd=cwd, check=False).returncode
            if rc != 0:
                print(f"백엔드 명령이 종료 코드 {rc} 로 끝났습니다.", file=sys.stderr)
                return rc if rc > 0 else 1
    except KeyboardInterrupt:
        print("\n사용자 중단.", file=sys.stderr)
        return 130
    except OSError as e:
        print(f"백엔드 명령을 실행하지 못했습니다: {e}", file=sys.stderr)
        return 1
    return 0


# =============================================================================
# CLI
# =============================================================================
def _parse_size(text: str) -> Tuple[int, int]:
    m = re.fullmatch(r"\s*(\d+)\s*[xX,]\s*(\d+)\s*", text)
    if not m:
        raise argparse.ArgumentTypeError(f"WxH 형식이 아닙니다: {text!r} (예: 1024x1024)")
    return int(m.group(1)), int(m.group(2))


def _build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="reconstruct_runner",
        description="Stage 2 데이터셋(dataset_exporter 출력) 검증 및 3D 복원 백엔드 실행.",
    )
    p.add_argument("--dataset-dir", required=True, help="dataset_exporter 의 --output-dir")
    p.add_argument("--verify-only", action="store_true", help="검증만 하고 끝낸다")
    p.add_argument("--backend", choices=BACKENDS,
                   help="검증 통과 후 실행할 복원 파이프라인. 툴/GPU 가 없으면 명령과 안내만 출력")
    p.add_argument("--report", metavar="JSON", help="검증 리포트를 JSON 으로 저장할 경로")
    p.add_argument("--frustum-ply", metavar="PLY", help="카메라 프러스텀 와이어프레임 PLY 저장 경로")
    p.add_argument("--mode", choices=("fisheye", "pinhole", "erp"),
                   help="데이터셋 모드를 강제 (기본: export_meta.json → 카메라 모델로 추정)")

    g = p.add_argument_group("검증 허용치")
    g.add_argument("--baseline", type=float, default=0.06, metavar="M",
                   help="전·후면 카메라 베이스라인 기대값 [m] (기본 0.06)")
    g.add_argument("--baseline-tol", type=float, default=0.005, metavar="M",
                   help="베이스라인 허용 오차 [m] (기본 0.005)")
    g.add_argument("--relative-angle", type=float, default=180.0, metavar="DEG",
                   help="전·후면 상대 회전각 기대값 [deg] (기본 180)")
    g.add_argument("--angle-tol", type=float, default=1.0, metavar="DEG",
                   help="상대 회전각 허용 오차 [deg] (기본 1.0)")
    g.add_argument("--ortho-tol", type=float, default=1e-5,
                   help="||R^T R − I|| 허용치 (기본 1e-5)")
    g.add_argument("--det-tol", type=float, default=1e-5, help="|det(R) − 1| 허용치 (기본 1e-5)")
    g.add_argument("--pose-pos-tol", type=float, default=1e-3, metavar="M",
                   help="COLMAP↔transforms 위치 차 허용치 [m] (기본 1e-3)")
    g.add_argument("--pose-rot-tol", type=float, default=0.05, metavar="DEG",
                   help="COLMAP↔transforms 회전 차 허용치 [deg] (기본 0.05)")
    g.add_argument("--intrinsics-tol", type=float, default=1e-3, metavar="PX",
                   help="COLMAP↔transforms intrinsic 차 허용치 (기본 1e-3)")
    g.add_argument("--min-image-std", type=float, default=1.0,
                   help="픽셀 표준편차가 이보다 작으면 단색으로 판정 (기본 1.0)")
    g.add_argument("--expected-size", type=_parse_size, metavar="WxH",
                   help="모든 영상이 가져야 할 해상도 (기본: cameras.txt / transforms.json 선언값과 비교)")
    g.add_argument("--image-sample", type=int, default=0, metavar="N",
                   help="N 장만 균등 표본으로 디코딩 (기본 0 = 전부)")

    b = p.add_argument_group("백엔드")
    b.add_argument("--output-dir", help="복원 결과 디렉토리 (기본: <dataset-dir>/recon_<backend>)")
    b.add_argument("--tool-dir",
                   help="3dgs / fisheye-gs 저장소 경로 (또는 환경변수 GAUSSIAN_SPLATTING_DIR / FISHEYE_GS_DIR)")
    b.add_argument("--dry-run", action="store_true", help="백엔드 명령을 출력만 하고 실행하지 않음")
    b.add_argument("--show", action="store_true", help="open3d-preview: 뷰어 창을 띄움 (디스플레이 필요)")
    return p


def _strip_ros_args(argv: Sequence[str]) -> list:
    """`ros2 run ... --ros-args ...` / launch 의 Node 액션이 덧붙이는 ROS 인자를 제거한다."""
    try:
        from rclpy.utilities import remove_ros_args

        return list(remove_ros_args(["prog", *argv])[1:])
    except Exception:  # rclpy 없는 환경: `--ros-args` 부터 (`--` 가 있으면 그 앞까지) 버린다
        out, skipping = [], False
        for a in argv:
            if a == "--ros-args":
                skipping = True
            elif skipping and a == "--":
                skipping = False
            elif not skipping:
                out.append(a)
        return out


def main(argv: Optional[Sequence[str]] = None) -> int:
    """종료 코드: 0 = 모든 검사 통과, 1 = 검증 실패, 2 = 사용법 오류, 그 외 = 백엔드 종료 코드."""
    if argv is None:
        argv = _strip_ros_args(sys.argv[1:])
    args = _build_parser().parse_args(list(argv))
    if not args.verify_only and not args.backend:
        print("(--backend 미지정: 검증만 수행합니다)")

    dataset_dir = Path(args.dataset_dir).expanduser()
    frustum_ply = args.frustum_ply
    if args.backend == "open3d-preview" and not args.verify_only and not frustum_ply:
        frustum_ply = str(dataset_dir / "camera_frustums.ply")

    report = verify_dataset(
        dataset_dir,
        mode=args.mode,
        expected_baseline_m=args.baseline,
        baseline_tol_m=args.baseline_tol,
        expected_relative_angle_deg=args.relative_angle,
        angle_tol_deg=args.angle_tol,
        ortho_tol=args.ortho_tol,
        det_tol=args.det_tol,
        pose_pos_tol_m=args.pose_pos_tol,
        pose_rot_tol_deg=args.pose_rot_tol,
        intrinsics_tol=args.intrinsics_tol,
        min_image_std=args.min_image_std,
        expected_size=args.expected_size,
        image_sample=args.image_sample,
        frustum_ply=frustum_ply,
    )
    print(report.format_text())

    if args.report:
        try:
            rp = Path(args.report).expanduser()
            rp.parent.mkdir(parents=True, exist_ok=True)
            rp.write_text(json.dumps(report.to_dict(), ensure_ascii=False, indent=2) + "\n",
                          encoding="utf-8")
            print(f"리포트 저장: {rp}")
        except OSError as e:
            print(f"리포트를 저장하지 못했습니다: {e}", file=sys.stderr)

    if not report.ok:
        if args.backend and not args.verify_only:
            print("검증에 실패해서 복원 백엔드는 실행하지 않습니다.", file=sys.stderr)
        return 1
    if args.verify_only or not args.backend:
        return 0

    try:
        plan = plan_backend(
            args.backend, dataset_dir, report,
            output_dir=args.output_dir, tool_dir=args.tool_dir, frustum_ply=frustum_ply,
        )
        return _run_backend(plan, dry_run=args.dry_run, show=args.show)
    except Exception as e:  # noqa: BLE001 - 백엔드 준비 단계에서는 트레이스백 대신 안내로 끝낸다
        print(f"백엔드 '{args.backend}' 준비 중 오류: {type(e).__name__}: {e}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
