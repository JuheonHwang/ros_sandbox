"""스캔 커버리지 RViz 시각화 (`/scan_coverage/markers`).

IMPLEMENTATION_PLAN.md Section 2.6 계약의 `ScanCoverageVisualizer` 구현.
`keyframe_capture_node`(Opus)가 키프레임을 저장할 때마다 `add_keyframe()`을 부르고,
`build_marker_array(stamp)` 결과를 `/scan_coverage/markers`로 발행한다.

이 모듈은 rclpy 노드를 만들지 않는다. numpy 와 메시지 타입
(visualization_msgs / geometry_msgs / std_msgs / builtin_interfaces)만 쓰므로
ROS 그래프 없이 단위 테스트할 수 있다.

마커 구성 (키프레임이 1개 이상일 때 항상 아래 4개, id 고정):

    ns="keyframes"  id=0  SPHERE_LIST  캡처 지점(cam_rig_link). 점별 색 = 진행 그라데이션
    ns="trajectory" id=0  LINE_STRIP   키프레임을 index 순으로 이은 궤적
    ns="frustums"   id=0  LINE_LIST    전면 카메라 프러스텀 (청록)
    ns="frustums"   id=1  LINE_LIST    후면 카메라 프러스텀 (주황)

설계 메모
- 키프레임마다 마커를 따로 만들면 수백 장일 때 RViz 가 수천 개의 Ogre 오브젝트를
  관리해야 한다. 그래서 종류별 "집계 마커" 하나에 점을 쌓는다. (ns, id)가 고정이라
  매번 전체를 다시 보내도 RViz 는 같은 마커를 덮어쓸 뿐 잔상이 남지 않는다.
- 매 발행이 전체 상태를 담으므로, 중간에 켠 RViz 도 다음 발행 한 번으로 따라온다.
- 프러스텀은 "카메라 위치 + 광축 방향 + 위쪽" 을 알려 주는 기호다. 실제 화각(200°)은
  피라미드로 그릴 수 없어서 `frustum_half_fov_deg` 로 정한 상징적인 화각을 쓴다.
- 광학 프레임 규약(Section 2.3): +Z 전방, +X 우, +Y 하.
"""

from __future__ import annotations

import colorsys
import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

__all__ = [
    "ScanCoverageVisualizer",
    "NS_KEYFRAMES",
    "NS_TRAJECTORY",
    "NS_FRUSTUMS",
    "FRUSTUM_ID_FRONT",
    "FRUSTUM_ID_REAR",
    "COLOR_FRONT",
    "COLOR_REAR",
    "frustum_segments",
]

NS_KEYFRAMES = "keyframes"
NS_TRAJECTORY = "trajectory"
NS_FRUSTUMS = "frustums"

FRUSTUM_ID_FRONT = 0
FRUSTUM_ID_REAR = 1

# (r, g, b, a) — 전면 청록(cyan), 후면 주황(orange)
COLOR_FRONT: Tuple[float, float, float, float] = (0.0, 0.85, 0.85, 1.0)
COLOR_REAR: Tuple[float, float, float, float] = (1.0, 0.55, 0.0, 1.0)
COLOR_TRAJECTORY: Tuple[float, float, float, float] = (0.95, 0.95, 0.95, 0.9)

# 프러스텀 1개 = 선분 10개 (꼭짓점→모서리 4 + 밑면 4 + 위쪽 표시 2) = 점 20개
_SEGMENTS_PER_FRUSTUM = 10


def frustum_segments(
    T_map_optical: np.ndarray,
    depth: float,
    half_fov_deg: float = 35.0,
) -> np.ndarray:
    """광학 프레임 포즈 하나에 대한 와이어프레임 프러스텀 선분을 map 좌표로 돌려준다.

    반환: shape (20, 3). 연속한 두 점이 선분 하나(LINE_LIST 규약).

    광학 프레임에서의 모양 (+Z 전방, +X 우, +Y 하):
      - 꼭짓점(apex) = 카메라 중심 (0, 0, 0)
      - 밑면 = z = depth 평면의 정사각형, 반폭 h = depth * tan(half_fov)
      - 위쪽 표시 = 밑면 윗변(-Y 쪽) 위에 얹은 작은 삼각형. 영상의 "위"가 어디인지,
        즉 카메라가 뒤집혀 있지 않은지 RViz 에서 눈으로 확인할 수 있다.
    """
    T = np.asarray(T_map_optical, dtype=np.float64)
    h = depth * math.tan(math.radians(half_fov_deg))
    apex = (0.0, 0.0, 0.0)
    tl = (-h, -h, depth)  # top-left   (영상 좌상단 방향)
    tr = (h, -h, depth)   # top-right
    br = (h, h, depth)    # bottom-right
    bl = (-h, h, depth)   # bottom-left
    tip = (0.0, -1.5 * h, depth)  # 위쪽 표시 삼각형의 꼭대기
    local = np.array(
        [
            apex, tl, apex, tr, apex, br, apex, bl,   # 옆 모서리 4개
            tl, tr, tr, br, br, bl, bl, tl,           # 밑면 사각형
            tl, tip, tip, tr,                         # 위쪽 표시
        ],
        dtype=np.float64,
    )
    return local @ T[:3, :3].T + T[:3, 3]


def _as_se3(name: str, T: Sequence[Sequence[float]]) -> np.ndarray:
    """(4, 4) 유한값 행렬인지 확인하고 float64 사본을 돌려준다."""
    arr = np.array(T, dtype=np.float64)
    if arr.shape != (4, 4):
        raise ValueError(f"{name}: shape (4, 4) 이어야 하는데 {arr.shape} 입니다")
    if not np.all(np.isfinite(arr)):
        raise ValueError(f"{name}: NaN/Inf 가 포함되어 있습니다")
    return arr


def _points(xyz: np.ndarray) -> List[Point]:
    return [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in xyz]


def _rgba(c: Sequence[float]) -> ColorRGBA:
    return ColorRGBA(r=float(c[0]), g=float(c[1]), b=float(c[2]), a=float(c[3]))


def progress_color(t: float) -> Tuple[float, float, float, float]:
    """진행도 t∈[0,1] → 색. 파랑(처음) → 초록 → 빨강(최근) 순의 HSV 그라데이션."""
    t = min(1.0, max(0.0, float(t)))
    hue = (240.0 - 240.0 * t) / 360.0
    r, g, b = colorsys.hsv_to_rgb(hue, 0.9, 1.0)
    return (r, g, b, 1.0)


@dataclass
class _Keyframe:
    """키프레임 1개의 캐시. Point 메시지는 한 번만 만들어 두고 재사용한다."""

    index: int
    position: Point              # cam_rig_link 위치 (구체/궤적용)
    front_points: List[Point]    # 전면 프러스텀 선분 점 20개
    rear_points: List[Point]     # 후면 프러스텀 선분 점 20개


class ScanCoverageVisualizer:
    """키프레임 캡처 지점·궤적·카메라 프러스텀을 MarkerArray 로 만든다.

    Section 2.6 계약의 시그니처를 그대로 따르며, 추가 인자는 전부 keyword-only 이고
    기본값이 있다.

    Parameters
    ----------
    frame_id:
        모든 마커의 `header.frame_id`. 계약상 "map".
    frustum_depth:
        프러스텀 길이 [m] (카메라 중심 → 밑면).
    frustum_half_fov_deg:
        프러스텀을 그릴 때 쓰는 상징적 반화각 [deg].
    sphere_diameter:
        캡처 지점 구체 지름 [m].
    line_width:
        궤적/프러스텀 선 굵기 [m].
    max_frustums:
        한 번에 그릴 프러스텀(키프레임) 수의 상한. 키프레임이 이보다 많으면 균등하게
        솎아서 그리되 가장 최근 키프레임은 항상 포함한다. 구체와 궤적은 솎지 않는다.
        None 이면 제한 없음.
    """

    def __init__(
        self,
        frame_id: str = "map",
        frustum_depth: float = 0.25,
        *,
        frustum_half_fov_deg: float = 35.0,
        sphere_diameter: float = 0.08,
        line_width: float = 0.01,
        max_frustums: Optional[int] = 300,
    ) -> None:
        if frustum_depth <= 0.0:
            raise ValueError("frustum_depth 는 0 보다 커야 합니다")
        if not 0.0 < frustum_half_fov_deg < 90.0:
            raise ValueError("frustum_half_fov_deg 는 (0, 90) 범위여야 합니다")
        if max_frustums is not None and max_frustums < 1:
            raise ValueError("max_frustums 는 1 이상이거나 None 이어야 합니다")
        self._frame_id = frame_id
        self._frustum_depth = float(frustum_depth)
        self._half_fov_deg = float(frustum_half_fov_deg)
        self._sphere_diameter = float(sphere_diameter)
        self._line_width = float(line_width)
        self._max_frustums = max_frustums
        self._keyframes: Dict[int, _Keyframe] = {}
        # clear() 이후 첫 build 에서 RViz 에 남아 있는 마커를 지우라고 알려야 한다.
        self._pending_delete_all = False

    # ------------------------------------------------------------------ 상태
    @property
    def frame_id(self) -> str:
        return self._frame_id

    @property
    def num_keyframes(self) -> int:
        return len(self._keyframes)

    def __len__(self) -> int:
        return len(self._keyframes)

    def add_keyframe(
        self,
        index: int,
        T_map_cam_rig: np.ndarray,
        T_map_front_optical: np.ndarray,
        T_map_rear_optical: np.ndarray,
    ) -> None:
        """키프레임 하나를 등록한다.

        세 행렬 모두 4×4 `frame → map` 동차 변환(Section 2.5 행렬 규약).
        같은 index 로 다시 부르면 덮어쓴다(중복 호출에 안전).
        shape 이 (4, 4)가 아니거나 NaN/Inf 가 있으면 ValueError — 잘못된 포즈를 조용히
        그리는 것보다 호출 쪽에서 바로 알 수 있게 한다.
        """
        T_rig = _as_se3("T_map_cam_rig", T_map_cam_rig)
        T_front = _as_se3("T_map_front_optical", T_map_front_optical)
        T_rear = _as_se3("T_map_rear_optical", T_map_rear_optical)
        index = int(index)
        self._keyframes[index] = _Keyframe(
            index=index,
            position=Point(
                x=float(T_rig[0, 3]), y=float(T_rig[1, 3]), z=float(T_rig[2, 3])
            ),
            front_points=_points(
                frustum_segments(T_front, self._frustum_depth, self._half_fov_deg)
            ),
            rear_points=_points(
                frustum_segments(T_rear, self._frustum_depth, self._half_fov_deg)
            ),
        )

    def clear(self) -> None:
        """등록된 키프레임을 모두 지운다.

        다음 `build_marker_array()` 결과의 맨 앞에 DELETEALL 마커가 한 번 들어가서
        RViz 에 남아 있던 마커도 함께 지워진다.
        """
        self._keyframes.clear()
        self._pending_delete_all = True

    # ---------------------------------------------------------------- 마커 생성
    def build_marker_array(self, stamp: Optional[TimeMsg] = None) -> MarkerArray:
        """현재까지의 전체 상태를 담은 MarkerArray 를 만든다.

        - 키프레임 0개: 빈 배열 (clear() 직후라면 DELETEALL 마커 1개).
        - 키프레임 1개 이상: keyframes / trajectory / frustums(front, rear) 4개.
          모두 `action = Marker.ADD`, `header.frame_id = frame_id`.

        stamp 가 None 이면 0 시각(= RViz 가 "최신 TF" 로 해석)을 쓴다.
        """
        if stamp is None:
            stamp = TimeMsg()
        array = MarkerArray()

        if self._pending_delete_all:
            array.markers.append(self._delete_all_marker(stamp))
            self._pending_delete_all = False

        if not self._keyframes:
            return array

        ordered = [self._keyframes[i] for i in sorted(self._keyframes)]
        array.markers.append(self._keyframes_marker(ordered, stamp))
        array.markers.append(self._trajectory_marker(ordered, stamp))
        shown = self._select_frustums(ordered)
        array.markers.append(
            self._frustum_marker(
                FRUSTUM_ID_FRONT, COLOR_FRONT, [k.front_points for k in shown], stamp
            )
        )
        array.markers.append(
            self._frustum_marker(
                FRUSTUM_ID_REAR, COLOR_REAR, [k.rear_points for k in shown], stamp
            )
        )
        return array

    # ------------------------------------------------------------------ 내부
    def _base_marker(self, ns: str, marker_id: int, marker_type: int, stamp: TimeMsg) -> Marker:
        m = Marker()
        m.header.frame_id = self._frame_id
        m.header.stamp = stamp
        m.ns = ns
        m.id = marker_id
        m.type = marker_type
        m.action = Marker.ADD
        # 점 좌표가 이미 map 기준이므로 마커 자체의 pose 는 항등.
        # (orientation 을 0 으로 두면 RViz 가 "uninitialized quaternion" 경고를 낸다)
        m.pose.orientation.w = 1.0
        m.frame_locked = False
        # lifetime 기본값 0 = 영구 표시
        return m

    def _delete_all_marker(self, stamp: TimeMsg) -> Marker:
        m = Marker()
        m.header.frame_id = self._frame_id
        m.header.stamp = stamp
        m.action = Marker.DELETEALL
        return m

    def _keyframes_marker(self, ordered: List[_Keyframe], stamp: TimeMsg) -> Marker:
        m = self._base_marker(NS_KEYFRAMES, 0, Marker.SPHERE_LIST, stamp)
        d = self._sphere_diameter
        m.scale.x = d
        m.scale.y = d
        m.scale.z = d
        n = len(ordered)
        m.points = [k.position for k in ordered]
        # 진행 순서(정렬된 index 순)에 따른 그라데이션. 1개뿐이면 "가장 최근" 색.
        m.colors = [
            _rgba(progress_color(i / (n - 1) if n > 1 else 1.0)) for i in range(n)
        ]
        # 점별 색을 쓰더라도 alpha 0 인 marker.color 는 일부 RViz 버전에서 경고가 난다.
        m.color = _rgba(progress_color(1.0))
        return m

    def _trajectory_marker(self, ordered: List[_Keyframe], stamp: TimeMsg) -> Marker:
        m = self._base_marker(NS_TRAJECTORY, 0, Marker.LINE_STRIP, stamp)
        m.scale.x = self._line_width
        m.color = _rgba(COLOR_TRAJECTORY)
        pts = [k.position for k in ordered]
        if len(pts) == 1:
            # 점 1개짜리 LINE_STRIP 은 그릴 선분이 없다. 마커 구성을 키프레임 수와
            # 무관하게 일정하게 유지하려고 같은 점을 두 번 넣어 길이 0 선분으로 만든다.
            pts = [pts[0], pts[0]]
        m.points = pts
        return m

    def _select_frustums(self, ordered: List[_Keyframe]) -> List[_Keyframe]:
        """프러스텀을 그릴 키프레임을 고른다 (상한 초과 시 균등 솎기 + 최신 포함)."""
        limit = self._max_frustums
        n = len(ordered)
        if limit is None or n <= limit:
            return ordered
        if limit == 1:
            return [ordered[-1]]
        # 0 … n-1 을 limit 개로 균등 분할 (양 끝 포함)
        picks = sorted({round(i * (n - 1) / (limit - 1)) for i in range(limit)})
        return [ordered[i] for i in picks]

    def _frustum_marker(
        self,
        marker_id: int,
        color: Sequence[float],
        point_groups: List[List[Point]],
        stamp: TimeMsg,
    ) -> Marker:
        m = self._base_marker(NS_FRUSTUMS, marker_id, Marker.LINE_LIST, stamp)
        m.scale.x = self._line_width
        m.color = _rgba(color)
        pts: List[Point] = []
        for group in point_groups:
            pts.extend(group)
        m.points = pts  # 항상 짝수 개 (프러스텀당 20개)
        return m
