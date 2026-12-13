# Autonomous Digital Twin Scanner — 구현 계획 및 멀티 에이전트 분업 가이드

> 본 문서는 [ROS2_virtual_3D_project_proposal.md](./ROS2_virtual_3D_project_proposal.md)를 기반으로 **구현 항목, 기술 계약(Interface Contracts), 에이전트별 담당 영역(Opus / Sonnet / Fable), 2단계 코드 리뷰 절차(Fable 1차 → Antigravity 최종)**를 정리한 마스터 계획서입니다.

---

## 1. 멀티 에이전트 협업 워크플로우

```text
[Wave 0: 설계]   Antigravity  ──▶ 아키텍처, 인터페이스 계약, 분업 계획 확정 (본 문서)
                      │
[Wave 1: 구현]   ┌────┼─────────────┐
                 ▼    ▼             ▼
               Sonnet Opus        Fable
              (인프라·  (핵심 노드·   (시각화·녹화·
               로봇·심)  Nav·수학)   Stage2러너·테스트)
                 │    │             │
[Wave 2: 통합]   └────┴──────┬──────┘
                             ▼
                      통합 런치 & 빌드/테스트 검증 (Opus + Fable)
                             │
[Wave 3: 1차 리뷰]     Claude Fable ──▶ 전체 코드 교차 검토 + REVIEW_STAGE1.md 작성
                             │           (BLOCKER/MAJOR 이슈 수정 후 재확인)
                             ▼
[Wave 4: 최종 리뷰]    Antigravity  ──▶ Fable 작성 코드 포함 전체 최종 감사 및 승인
```

### 에이전트 역할 및 파일 소유권 (충돌 방지)

| 에이전트 | 핵심 역할 | 소유 파일 / 디렉토리 (독점 편집 원칙) |
| :--- | :--- | :--- |
| **Antigravity** (설계 & 최종 리뷰) | 아키텍처 설계, 계약 정의, **최종 코드 리뷰(Wave 4)** | `IMPLEMENTATION_PLAN.md` |
| **Claude Sonnet** (인프라·시뮬·로봇 모델) | Docker(Jazzy+Harmonic) 환경, 4개 패키지 스캐폴딩, URDF/Xacro + `ros2_control`, Gazebo 실내 월드 & `ros_gz_bridge`, RViz 설정 | `Dockerfile.dt`, `compose.yaml` (`dt` 프로파일)<br>`ws/src/dt_robot_description/**`<br>`ws/src/dt_sim_gz/**`<br>4개 패키지 초기 스캐폴딩(`package.xml`, `CMakeLists.txt`, `setup.py`, `setup.cfg`) |
| **Claude Opus** (핵심 시스템·알고리즘) | SLAM/Nav2/Explore 핵심 설정 및 런치, `keyframe_capture_node`, SE(3)/TF 수학, Equidistant 어안 기하/ERP 변환, COLMAP/`transforms.json` Exporter | `ws/src/dt_navigation/config/**`<br>`ws/src/dt_navigation/launch/**`<br>`ws/src/dt_navigation/scripts/exploration_monitor.py`<br>`ws/src/dt_capture_bridge/dt_capture_bridge/pose_utils.py`<br>`ws/src/dt_capture_bridge/dt_capture_bridge/fisheye_geometry.py`<br>`ws/src/dt_capture_bridge/dt_capture_bridge/keyframe_capture_node.py`<br>`ws/src/dt_capture_bridge/dt_capture_bridge/dataset_exporter.py` |
| **Claude Fable** (시각화·녹화·QA & 1차 리뷰) | RViz `MarkerArray` 시각화, `rosbag2` MCAP 녹화, Stage 2 검증/실행 러너, 마스터 통합 런치, 전체 단위/통합 테스트, 런북, **1차 전체 코드 리뷰(Wave 3)** | `ws/src/dt_capture_bridge/dt_capture_bridge/marker_visualizer.py`<br>`ws/src/dt_capture_bridge/dt_capture_bridge/bag_recorder.py`<br>`ws/src/dt_capture_bridge/dt_capture_bridge/reconstruct_runner.py`<br>`ws/src/dt_capture_bridge/launch/**`<br>`ws/src/*/test/**`<br>`docs/dt_scanner/RUNBOOK.md`<br>`docs/dt_scanner/REVIEW_STAGE1.md` |

> **원칙:** 모든 에이전트는 본 문서의 **Section 2 (공통 기술 계약)**을 단일 진실 공급원(Single Source of Truth)으로 따르며, 다른 에이전트 소유 파일을 수정해야 할 경우 인터페이스를 깨지 않도록 이슈로 기록하거나 리뷰 단계에서 조율합니다.

---

## 2. 공통 기술 계약 (Interface Contracts — 필수 준수)

에이전트 간 불일치(토픽명, 프레임명, 메시지 타입, 좌표계 규약)를 원천 차단하기 위해 아래 계약을 고정합니다.

### 2.1 환경 및 호환성 규약
- **ROS 2 배포판:** ROS 2 **Jazzy** (`osrf/ros:jazzy-desktop`)
- **시뮬레이터:** **Gazebo Harmonic** (`ros-jazzy-ros-gz`, `ros-jazzy-gz-ros2-control`)
- **기존 학습 환경 보존:** 기존 `compose.yaml`의 `ros` 서비스와 `ws/src/{ros2_study,latency_lab,ipc_lab}`, `turtlesim/`은 수정하거나 깨뜨리지 않습니다. 신규 환경은 `Dockerfile.dt` + `compose.yaml`의 `dt` 서비스(`profiles: ["dt"]`)로 분리합니다.
- **Headless 우선 지원:** macOS / CI / 원격 서버에서도 실행·검증할 수 있도록 모든 시뮬레이션·통합 런치는 `headless:=true` 인자를 기본 지원합니다 (`gz sim -s -r`, RViz 선택 실행).
- **시뮬레이션 시간 통일:** 모든 노드에 `use_sim_time: true`를 일괄 적용하고, `ros_gz_bridge`가 `/clock` (`rosgraph_msgs/msg/Clock[gz.msgs.Clock`)을 반드시 브릿지합니다.

### 2.2 ROS 2 Jazzy `TwistStamped` 및 토픽 계약

| 토픽 / 액션 | 타입 | 방향 / 발행자 → 구독자 | 비고 (Jazzy 핵심 주의사항) |
| :--- | :--- | :--- | :--- |
| `/clock` | `rosgraph_msgs/msg/Clock` | `ros_gz_bridge` → 전체 노드 | `use_sim_time: true` 필수 |
| `/cmd_vel` | `geometry_msgs/msg/TwistStamped` | `nav2` / `teleop` → `diff_drive_controller` | Jazzy `diff_drive_controller` 기본값. `gz_ros2_control` `<ros><remapping>`으로 `~/cmd_vel:=/cmd_vel` 매핑. Nav2는 `enable_stamped_cmd_vel: true` 설정 |
| `/odom` | `nav_msgs/msg/Odometry` | `diff_drive_controller` → `slam_toolbox`, `nav2` | `~/odom:=/odom` 리매핑, `enable_odom_tf: true` |
| `/joint_states` | `sensor_msgs/msg/JointState` | `joint_state_broadcaster` → `robot_state_publisher` | 좌/우 휠 조인트 상태 |
| `/scan` | `sensor_msgs/msg/LaserScan` | `ros_gz_bridge` → `slam_toolbox`, `nav2` | `frame_id: lidar_link` |
| `/imu` | `sensor_msgs/msg/Imu` | `ros_gz_bridge` → (선택 EKF/로깅) | `frame_id: imu_link` |
| `/map` | `nav_msgs/msg/OccupancyGrid` | `slam_toolbox` → `nav2`, `explore_lite` | `frame_id: map` |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | `explore_lite` → `nav2_bt_navigator` | 자율 탐색 목표 액션 |
| `/fisheye_front/image_raw` | `sensor_msgs/msg/Image` | `ros_gz_bridge` → `keyframe_capture_node` | `frame_id: fisheye_front_optical_frame` |
| `/fisheye_front/camera_info` | `sensor_msgs/msg/CameraInfo` | `ros_gz_bridge` → `keyframe_capture_node` | `frame_id: fisheye_front_optical_frame` |
| `/fisheye_rear/image_raw` | `sensor_msgs/msg/Image` | `ros_gz_bridge` → `keyframe_capture_node` | `frame_id: fisheye_rear_optical_frame` |
| `/fisheye_rear/camera_info` | `sensor_msgs/msg/CameraInfo` | `ros_gz_bridge` → `keyframe_capture_node` | `frame_id: fisheye_rear_optical_frame` |
| `/scan_coverage/markers` | `visualization_msgs/msg/MarkerArray` | `keyframe_capture_node` → `RViz2` | `frame_id: map` |
| `/exploration/complete` | `std_msgs/msg/Bool` | `exploration_monitor` → `keyframe_capture_node` / 사용자 | 탐색 종료 신호 |
| `/keyframe_capture/finalize` | `std_srvs/srv/Trigger` | 사용자 / `exploration_monitor` → `keyframe_capture_node` | 저장 큐 플러시 및 세션 마감 |

### 2.3 TF2 좌표계 트리 & 기하 계약

```text
map
 └── odom                                [slam_toolbox]
      └── base_footprint                 [diff_drive_controller, z=0 바닥면]
           └── base_link                 [static TF, z=0.075 (wheel_radius)]
                ├── left_wheel_link      [continuous joint: left_wheel_joint, y=+0.17]
                ├── right_wheel_link     [continuous joint: right_wheel_joint, y=-0.17]
                ├── caster_wheel_link    [fixed joint, 저마찰 구형 캐스터]
                ├── lidar_link           [static TF: xyz="0.0 0.0 0.14" rpy="0 0 0"]
                ├── imu_link             [static TF: xyz="0.0 0.0 0.06" rpy="0 0 0"]
                └── cam_rig_link         [static TF: xyz="0.0 0.0 0.28" rpy="0 0 0"]
                     ├── fisheye_front_link           [xyz="0.03 0.0 0.0" rpy="0 0 0"]
                     │    └── fisheye_front_optical_frame [xyz="0 0 0" rpy="-1.57079632679 0 -1.57079632679"]
                     └── fisheye_rear_link            [xyz="-0.03 0.0 0.0" rpy="0 0 3.14159265359"]
                          └── fisheye_rear_optical_frame  [xyz="0 0 0" rpy="-1.57079632679 0 -1.57079632679"]
```

- **로봇 물리 사양 (URDF ↔ `controllers.yaml` ↔ `nav2_params.yaml` 일치 필수):**
  - 섀시 크기: `0.38m (L) × 0.30m (W) × 0.10m (H)` (Nav2 `robot_radius: 0.24` 또는 footprint `[[0.21, 0.19], [0.21, -0.19], [-0.21, -0.19], [-0.21, 0.19]]`)
  - 휠 반지름(`wheel_radius`): `0.075 m`
  - 윤거(`wheel_separation`): `0.34 m`
- **Gazebo 센서 프레임 규약:** Gazebo Harmonic `<sensor>`는 자체 링크의 `+X`를 전방으로 보므로 센서는 `fisheye_front_link` / `fisheye_rear_link`에 부착하되, `<gz_frame_id>`는 `fisheye_front_optical_frame` / `fisheye_rear_optical_frame`으로 지정하여 브릿지된 `Image.header.frame_id`가 OpenCV/COLMAP 광학 좌표계(`+Z` 전방, `+X` 우, `+Y` 하)와 일치하도록 합니다.

### 2.4 어안 렌즈 Intrinsic 단일 스펙 (`fisheye_intrinsics.yaml`)

Gazebo `wideanglecamera`의 브릿지 `CameraInfo`는 표준 핀홀 왜곡 모델로 채워질 수 있으므로, 아래 YAML을 `dt_robot_description/config/fisheye_intrinsics.yaml`에 두고 Stage 2 Exporter의 단일 기준(Source of Truth)으로 사용합니다.

```yaml
fisheye_camera:
  model: "equidistant"          # COLMAP: OPENCV_FISHEYE, Nerfstudio: OPENCV_FISHEYE
  width: 1024
  height: 1024
  fov_deg: 200.0                # cutoff_angle = 100 deg = 1.74532925 rad
  # 이상적 equidistant: r = f * theta, 경계(r = width/2 = 512)가 theta = 100 deg (1.74532925 rad)
  fx: 293.354396                # (width / 2) / (fov_rad / 2)
  fy: 293.354396
  cx: 512.0
  cy: 512.0
  distortion_coeffs: [0.0, 0.0, 0.0, 0.0]  # k1, k2, k3, k4
  valid_fov_deg: 176.0          # 실제로 영상이 채워지는 화각 (아래 주 참고)
```

> **주 (Stage 1 O-1, Wave 4 결정):** `fov_deg: 200.0` / `fx: 293.354396` 은 **명목 투영 스펙**으로 유지합니다. 다만 Gazebo Harmonic(gz-rendering8)의 `wideanglecamera` 는 `<cutoff_angle>` 과 무관하게 광축에서 90° 를 넘는 영역을 렌더링하지 않으므로, 실제 유효 영역은 180°(여유를 둔 `valid_fov_deg: 176.0`)입니다. 마스크·ERP 블렌딩·핀홀 뷰 유효성 판정은 `valid_fov_deg` 를 따르고, 투영식(`fx`, `cx`, `cy`)은 그대로 둡니다. 전·후면 영상이 겹치지 않으므로 ERP 에는 좌우 ±90° 방향에 이음 띠가 남습니다.

### 2.5 키프레임 세션 저장 포맷 (`keyframes.jsonl` & `session_meta.json`)

세션 출력 디렉토리 구조 (`<session_dir>/`):
```text
<session_dir>/
├── session_meta.json         # intrinsics 경로/값, 총 키프레임 수, 생성 시각, 파라미터
├── keyframes.jsonl           # 키프레임별 1줄 JSON
├── images/
│   ├── 000000_front.png
│   ├── 000000_rear.png
│   └── ...
└── bag_mcap/                 # (옵션) rosbag2 MCAP 백업
```

`keyframes.jsonl` 각 라인 스키마 (Opus `keyframe_capture_node` 작성 → Opus `dataset_exporter` & Fable `reconstruct_runner` 소비):
```json
{
  "index": 0,
  "stamp_sec": 12.345678901,
  "front_image": "images/000000_front.png",
  "rear_image": "images/000000_rear.png",
  "T_map_cam_rig": [[...], [...], [...], [0, 0, 0, 1]],
  "T_map_front_optical": [[...], [...], [...], [0, 0, 0, 1]],
  "T_map_rear_optical": [[...], [...], [...], [0, 0, 0, 1]],
  "delta_translation_m": 0.35,
  "delta_rotation_deg": 4.2
}
```
> **행렬 규약:** `T_map_X`는 4×4 `frame X → map` 동차 변환 행렬(Camera-to-World in ROS `map` frame, row-major 2D list of floats).

### 2.6 모듈 간 Python API 계약 (Opus ↔ Fable)

`dt_capture_bridge/dt_capture_bridge/marker_visualizer.py` (Fable 구현, Opus `keyframe_capture_node` 호출):
```python
class ScanCoverageVisualizer:
    def __init__(self, frame_id: str = "map", frustum_depth: float = 0.25) -> None: ...
    def add_keyframe(
        self,
        index: int,
        T_map_cam_rig: "np.ndarray",         # shape (4, 4)
        T_map_front_optical: "np.ndarray",   # shape (4, 4)
        T_map_rear_optical: "np.ndarray",    # shape (4, 4)
    ) -> None: ...
    def build_marker_array(self, stamp: "TimeMsg") -> "MarkerArray": ...
    def clear(self) -> None: ...
```

---

## 3. 에이전트별 상세 구현 태스크 (Implementation Backlog)

### 3.1 Claude Sonnet — 인프라, 로봇 모델, Gazebo 시뮬레이션

#### [S-1] Docker & 개발 환경 (`Dockerfile.dt`, `compose.yaml`)
- [ ] `Dockerfile.dt` 작성 (`FROM osrf/ros:jazzy-desktop`):
  - apt 설치: `ros-jazzy-ros-gz`, `ros-jazzy-ros2-control`, `ros-jazzy-ros2-controllers`, `ros-jazzy-gz-ros2-control`, `ros-jazzy-xacro`, `ros-jazzy-slam-toolbox`, `ros-jazzy-navigation2`, `ros-jazzy-nav2-bringup`, `ros-jazzy-rosbag2-storage-mcap`, `ros-jazzy-message-filters`, `ros-jazzy-cv-bridge`, `ros-jazzy-teleop-twist-keyboard`, `python3-scipy`, `python3-numpy`, `python3-opencv`, `python3-pytest`, `git`.
  - `m-explore-ros2` 처리: `ros-jazzy-explore-lite` apt 가용 여부 확인 후, 미지원 시 `/opt/dt_deps_ws/src`에 `https://github.com/robo-friends/m-explore-ros2.git` (Jazzy 호환 브랜치/커밋) 클론 및 사전 빌드하여 `/root/.bashrc`에서 overlay source.
  - `GZ_SIM_RESOURCE_PATH` 및 `LIBGL_ALWAYS_SOFTWARE` 옵션 주석 문서화.
- [ ] `compose.yaml`에 `dt` 서비스 추가 (`profiles: ["dt"]`, 기존 `ros` 서비스 무변경, `./ws:/ws`, `init: true`, X11 옵션 유지).

#### [S-2] 4개 패키지 초기 스캐폴딩
- [ ] `ws/src/dt_robot_description` (`ament_cmake`)
- [ ] `ws/src/dt_sim_gz` (`ament_cmake`)
- [ ] `ws/src/dt_navigation` (`ament_cmake` + Python 스크립트 install 지원 또는 `ament_python` — `ament_cmake` + `install(PROGRAMS ...)` 권장)
- [ ] `ws/src/dt_capture_bridge` (`ament_python`, `console_scripts`에 `keyframe_capture_node`, `dataset_exporter`, `reconstruct_runner` 등록)

#### [S-3] `dt_robot_description` 구현 (Phase 1 & 2)
- [ ] `urdf/chassis.xacro`: 2륜 차동 구동 본체, 관성 모멘트(정확한 박스/실린더 공식 적용), 좌/우 휠, 저마찰 캐스터, `base_footprint` → `base_link`.
- [ ] `urdf/sensors.xacro`:
  - 2D LiDAR (`gpu_lidar`, 360°, 720 samples, 10 Hz, range `0.12m ~ 12.0m`, `<gz_frame_id>lidar_link</gz_frame_id>`, topic `/scan`).
  - IMU (`imu`, 50 Hz, `<gz_frame_id>imu_link</gz_frame_id>`, topic `/imu`).
  - Dual Fisheye (`wideanglecamera`, `1024×1024`, 10 Hz, `<lens><type>equidistant</type><cutoff_angle>1.74532925</cutoff_angle><env_texture_size>512</env_texture_size></lens>`, 전/후면 링크 + `*_optical_frame` `rpy="-1.57079632679 0 -1.57079632679"`).
- [ ] `urdf/ros2_control.xacro`: `gz_ros2_control/GazeboSimSystem` 인터페이스 + `<plugin filename="gz_ros2_control-system" name="gz_ros2_control::GazeboSimROS2ControlPlugin">` + `controllers.yaml` 경로 + `/cmd_vel`, `/odom` 리매핑.
- [ ] `urdf/dt_robot.urdf.xacro`: 전체 조합 엔트리포인트.
- [ ] `config/controllers.yaml`: `joint_state_broadcaster` + `diff_drive_controller` (Section 2.2~2.3 사양 엄수).
- [ ] `config/fisheye_intrinsics.yaml`: Section 2.4 스펙 작성.
- [ ] `launch/robot_description.launch.py`: xacro 파싱 후 `robot_state_publisher` 실행 (`use_sim_time` 인자).
- [ ] `rviz/dt_scanner.rviz`: TF, RobotModel, `/scan`, `/map`, Costmaps, Path, `/scan_coverage/markers`, 전·후면 어안 Image 패널 사전 구성.

#### [S-4] `dt_sim_gz` 구현 (Phase 1 & 2)
- [ ] `worlds/indoor_apartment.sdf`:
  - **폐쇄형 다실 실내 구조** (약 `10m × 8m`, 방 3개 + 복도, 출입문 폭 `≥ 1.1m`로 로봇 통과 보장).
  - **3D 복원용 시각적 텍스처/기하 풍부화:** 단색 회색 벽 지양. 방별 색상·패턴, 가구(테이블, 의자, 책장, 소파, 상자, 액자/포스터 형태 컬러 패널), 적절한 다중 조명 배치(어두운 영역 방지).
  - Gazebo Harmonic 필수 시스템 플러그인 포함 (`Physics`, `UserCommands`, `SceneBroadcaster`, `Sensors` with `ogre2`, `Imu`).
- [ ] `config/bridge.yaml`: `/clock`, `/scan`, `/imu`, `/fisheye_front/{image_raw,camera_info}`, `/fisheye_rear/{image_raw,camera_info}` 정확한 GZ↔ROS 타입 매핑.
- [ ] `launch/sim.launch.py`:
  - 인자: `headless` (bool, default `false`), `world`, `x`, `y`, `yaw`, `use_sim_time` (default `true`).
  - `gz_sim` 실행 + `robot_state_publisher` + `ros_gz_sim create`로 로봇 스폰 + `ros_gz_bridge` 실행.
  - 로봇 스폰 완료 이벤트(`OnProcessExit`) 이후 `joint_state_broadcaster` → `diff_drive_controller` 순차 스폰.

---

### 3.2 Claude Opus — SLAM/Nav2/Explore, Keyframe Capture, 기하·변환 파이프라인

#### [O-1] `dt_navigation` 설정 및 런치 (Phase 3)
- [ ] `config/slam_toolbox_params.yaml`:
  - `online_async` 모드, `map_frame: map`, `odom_frame: odom`, `base_frame: base_footprint`, `scan_topic: /scan`, `use_sim_time: true`.
  - 실내 2D LiDAR 해상도(`resolution: 0.05`), 루프 클로저 파라미터 튜닝, 스캔 큐 크기 설정.
- [ ] `config/nav2_params.yaml`:
  - ROS 2 Jazzy 스키마 준수 (`bt_navigator`, `controller_server`, `planner_server`, `behavior_server`, `velocity_smoother`, `collision_monitor`, `local_costmap`, `global_costmap`).
  - **`enable_stamped_cmd_vel: true`** 적용 (velocity_smoother/collision_monitor/controller_server 전 구간 일관성 유지).
  - `robot_base_frame: base_footprint`, `use_sim_time: true`, `dt_robot_description` 풋프린트와 일치.
  - AMCL/map_server 제외 (SLAM이 `map → odom` 제공).
- [ ] `config/explore_params.yaml`:
  - `m-explore-ros2`(`explore_lite`) 파라미터: `robot_base_frame: base_footprint`, `costmap_topic: /map`, `costmap_updates_topic: /map_updates`, `visualize: true`, `planner_frequency: 0.5`, `progress_timeout: 30.0`, `min_frontier_size: 0.5`.
- [ ] `launch/navigation.launch.py`: `slam_toolbox` + `nav2_bringup/navigation_launch.py` 실행.
- [ ] `launch/exploration.launch.py`: `navigation.launch.py` 포함 + Nav2/SLAM 준비 후 `explore_lite` + `exploration_monitor.py` 기동.
- [ ] `scripts/exploration_monitor.py`: 탐색 프론티어/액션 활동 및 로봇 정지 상태를 감시해 탐색 종료 시 `/exploration/complete` 발행 및 선택적으로 `/keyframe_capture/finalize` 서비스 호출.

#### [O-2] `dt_capture_bridge` 수학·기하 모듈 (Phase 4 기반)
- [ ] `dt_capture_bridge/pose_utils.py`:
  - `transform_stamped_to_matrix(tf_msg) -> np.ndarray` (4×4 float64).
  - `compute_pose_delta(T_prev, T_curr) -> tuple[float, float]`: 이동 거리(m)와 측지 회전각(deg, `arccos(clip((trace(R_rel) - 1) / 2, -1, 1))`).
  - 좌표계 변환 유틸리티 (단위 테스트 용이하게 순수 함수화):
    - `ros_optical_c2w_to_colmap_w2c(T_map_opt) -> tuple[np.ndarray, np.ndarray]`: `T_opt_map = inv(T_map_opt)`에서 `qvec (qw, qx, qy, qz)`와 `tvec` 추출.
    - `ros_optical_c2w_to_opengl_c2w(T_map_opt) -> np.ndarray`: OpenCV/ROS optical(`+X right, +Y down, +Z forward`) → Nerfstudio/OpenGL(`+X right, +Y up, -Z forward`) 변환 (`T @ diag(1, -1, -1, 1)`).
    - 행렬 정규직교성 검증 헬퍼 (`validate_se3(T)`).
- [ ] `dt_capture_bridge/fisheye_geometry.py`:
  - `FisheyeIntrinsics` dataclass + `fisheye_intrinsics.yaml` 로더.
  - Equidistant 투영/역투영 (`project_equidistant`, `unproject_equidistant`).
  - Dual Fisheye (전/후면 200°) → **360° ERP(Equirectangular) 스티칭** 함수 (`stitch_dual_fisheye_to_erp`, 겹침 영역 코사인/선형 블렌딩 포함).
  - Equidistant 어안 → **가상 핀홀 원근 뷰 변환** 함수 (`fisheye_to_pinhole_views`, 일반 3DGS/Open3D 호환용).

#### [O-3] `keyframe_capture_node.py` (Phase 4 핵심 Bridge 노드)
- [ ] `message_filters.ApproximateTimeSynchronizer`로 `/fisheye_front/image_raw` + `/fisheye_rear/image_raw` 동기화 (파라미터: `sync_queue_size=15`, `sync_slop=0.05`).
- [ ] `tf2_ros.Buffer` + `TransformListener`로 동기화 타임스탬프 기준 `map → cam_rig_link`, `map → fisheye_front_optical_frame`, `map → fisheye_rear_optical_frame` 조회 (실패 시 경고 로그 후 드롭, 노드 크래시 금지).
- [ ] 모션 필터링: 첫 프레임 또는 `delta_t >= min_translation_m (0.3)` 또는 `delta_r >= min_rotation_deg (15.0)`일 때만 캡처.
- [ ] **비동기 디스크 I/O:** `queue.Queue` + 백그라운드 워커 스레드로 PNG 저장 및 `keyframes.jsonl` flush (ROS 콜백 블로킹 방지, 종료/Finalize 시 `queue.join()`으로 유실 0 보장).
- [ ] Fable의 `ScanCoverageVisualizer`를 호출해 `/scan_coverage/markers` 발행.
- [ ] `/keyframe_capture/finalize` (`std_srvs/srv/Trigger`) 서비스 및 `/exploration/complete` 구독 시 `session_meta.json` 작성.

#### [O-4] `dataset_exporter.py` (Stage 2 데이터셋 변환기)
- [ ] 입력: `--session-dir`, `--intrinsics`, `--output-dir`, `--formats colmap,nerfstudio`, `--mode fisheye|pinhole|erp`, (선택) `--mcap-bag` (최종 루프 클로저가 반영된 MCAP `/tf`에서 포즈 재조회 옵션).
- [ ] **COLMAP 포맷 출력 (`colmap/sparse/0/`):**
  - `cameras.txt`: `OPENCV_FISHEYE` 모델 (`w h fx fy cx cy k1 k2 k3 k4`) — 전/후면 공유 또는 개별 camera_id.
  - `images.txt`: `IMAGE_ID QW QX QY QZ TX TY TZ CAMERA_ID NAME` + 빈 2D 포인트 라인 (표준 COLMAP 2-line 포맷 엄수).
  - `points3D.txt`: 표준 헤더 포함 빈 파일.
  - `images/`: 원본 이미지 복사/심볼릭 링크.
- [ ] **Nerfstudio / 3DGS `transforms.json` 출력:**
  - `camera_model: "OPENCV_FISHEYE"`, intrinsic 필드, `frames` 배열에 OpenGL 규약 `transform_matrix` 포함.
- [ ] `--mode pinhole` 선택 시 가상 핀홀 이미지 + `PINHOLE` 모델 `cameras.txt` / `transforms.json` 자동 생성 (일반 3DGS / Open3D 바로 투입 가능).

---

### 3.3 Claude Fable — 시각화, 녹화, Stage 2 러너, 테스트, 통합 런치 & 1차 코드 리뷰

#### [F-1] RViz 커버리지 시각화 (`marker_visualizer.py`)
- [ ] Section 2.6의 `ScanCoverageVisualizer` 계약 엄수 구현.
- [ ] `/scan_coverage/markers` 구성:
  - Namespace `keyframes`: 캡처 지점 구체(Sphere) 마커 (인덱스 진행에 따른 그라데이션 색상).
  - Namespace `trajectory`: 키프레임 연결 `LINE_STRIP`.
  - Namespace `frustums`: 전·후면 카메라 위치와 광학 축 방향을 나타내는 와이어프레임 `LINE_LIST` 프러스텀(전면 청록, 후면 주황).
  - 모든 마커의 `header.frame_id = "map"`, 유효한 `ns`, 고유 `id`, `action = Marker.ADD`.

#### [F-2] `rosbag2` MCAP 녹화 & 런치 (`bag_recorder.py`, `dt_capture_bridge/launch/**`)
- [ ] `dt_capture_bridge/bag_recorder.py` 및 `launch/record_bag.launch.py`:
  - `ros2 bag record -s mcap -o <session_dir>/bag_mcap` 실행 래퍼.
  - 필수 토픽: `/tf`, `/tf_static`, `/clock`, `/scan`, `/odom`, `/fisheye_front/image_raw`, `/fisheye_front/camera_info`, `/fisheye_rear/image_raw`, `/fisheye_rear/camera_info`.
- [ ] `launch/capture_bridge.launch.py`: `keyframe_capture_node` + 조건부 `record_bag` 실행.
- [ ] `launch/full_pipeline.launch.py`:
  - `dt_sim_gz/sim.launch.py` + `dt_navigation/exploration.launch.py` (옵션 `explore:=true|false`) + `dt_capture_bridge/capture_bridge.launch.py` + `rviz2` (옵션 `headless:=false`일 때만) 통합 기동.

#### [F-3] Stage 2 데이터셋 검증 및 복원 실행 러너 (`reconstruct_runner.py`)
- [ ] 데이터셋 무결성 검증 (`--verify-only` 모드, CPU-only Docker에서도 실행 가능):
  - `images/` 파일 존재 및 해상도/비어있지 않음(전부 흑색/NaN 아님) 검사.
  - `transforms.json` 및 COLMAP `cameras.txt` / `images.txt` 파싱 검증.
  - 회전 행렬 직교성(`||R^T R - I|| < 1e-5`, `det(R) ≈ +1`), 전·후면 카메라 간 상대 각도 `~180°` 및 베이스라인 `~0.06m` 검증.
  - 요약 리포트 출력 및 (Open3D 설치 시) 카메라 포즈 프러스텀 `.ply` 저장.
- [ ] 외부 3D 복원 파이프라인 실행 래퍼 (`--backend fisheye-gs|nerfstudio|3dgs|open3d-preview`):
  - GPU/외부 툴 유무를 자동 감지하고, 미설치 환경에서는 실행 가능한 정확한 CLI 명령어와 가이드를 출력 (하드 크래시 금지).

#### [F-4] 자동화 테스트 스위트 & 런북
- [ ] `ws/src/dt_robot_description/test/test_urdf.py`: Xacro 렌더링 성공, TF 체인 존재, `*_optical_frame` 회전값 검증, `controllers.yaml`과 URDF 조인트명·파라미터 일치 검증.
- [ ] `ws/src/dt_capture_bridge/test/test_pose_utils.py`: SE(3) 거리/회전각, ROS Optical ↔ COLMAP W2C ↔ OpenGL C2W 변환 정합성 테스트.
- [ ] `ws/src/dt_capture_bridge/test/test_fisheye_geometry.py`: Equidistant 투영↔역투영 왕복 오차 `< 1e-4`, 합성 이미지 ERP 스티칭 및 핀홀 변환 출력 크기/값 테스트.
- [ ] `ws/src/dt_capture_bridge/test/test_keyframe_filter.py`: `0.3m` / `15°` 임계값 경계 테스트, `ScanCoverageVisualizer` 마커 생성 검증.
- [ ] `ws/src/dt_capture_bridge/test/test_dataset_exporter.py`: 합성 세션 생성 → COLMAP + `transforms.json` 내보내기 → `reconstruct_runner` 검증 통과 E2E 테스트.
- [ ] `docs/dt_scanner/RUNBOOK.md`: Phase 1~4 단계별 빌드·실행·확인 명령어 (키보드 `TwistStamped` 주행 포함).

#### [F-5] 1차 전체 코드 리뷰 (Wave 3 — Stage 1 Review)
- [ ] Sonnet과 Opus의 모든 산출물을 아래 Section 4 체크리스트 기준으로 전수 점검하고 `docs/dt_scanner/REVIEW_STAGE1.md` 작성.
- [ ] 발견된 `[BLOCKER]`, `[MAJOR]` 이슈를 Sonnet/Opus와 해소한 뒤 `colcon build` 및 전체 `pytest` 통과 상태를 확인하여 Antigravity 최종 리뷰로 이관.

---

## 4. 2단계 코드 리뷰 체크리스트 (Fable 1차 → Antigravity 최종)

### Stage 1 Review (담당: Claude Fable) — `docs/dt_scanner/REVIEW_STAGE1.md` 작성
1. **계약 정합성:** 모든 패키지에서 토픽명, 액션명, TF 프레임명, `fisheye_intrinsics.yaml` 값이 Section 2와 100% 일치하는가?
2. **Jazzy 호환성:** `diff_drive_controller` ↔ `Nav2` ↔ `teleop` 전 구간 `TwistStamped`가 일치하는가? Deprecated된 Humble 파라미터/API를 사용하지 않았는가?
3. **시간 동기화:** 모든 노드/런치에 `use_sim_time`이 전달되고 `/clock`이 브릿지되는가?
4. **리소스/안정성:** `keyframe_capture_node`의 이미지 저장이 콜백을 블로킹하지 않으며, TF 조회 실패·종료 시그널(`SIGINT`)·큐 플러시가 안전하게 처리되는가?
5. **빌드 & 테스트:** `colcon build --packages-select dt_robot_description dt_sim_gz dt_navigation dt_capture_bridge`와 모든 `pytest` 테스트가 에러 없이 통과하는가?
6. **기존 저장소 무결성:** 기존 `ros2_study`, `latency_lab`, `ipc_lab`, `turtlesim`, 기본 `compose.yaml` `ros` 서비스에 영향이 없는가?

### Stage 2 Final Review (담당: Antigravity) — 최종 감사 및 승인
1. **교차 감사 (Fable 코드 포함):** Fable이 작성한 시각화, 녹화, Stage 2 러너, 마스터 런치, 테스트 코드의 누락·가정 오류까지 전면 감사.
2. **3D 기하 & 좌표계 심층 검증:**
   - URDF `fisheye_rear_link` (`yaw=π`) + `fisheye_rear_optical_frame` (`rpy=-π/2, 0, -π/2`) 합성 결과가 실제 후방(`-X`) 시선 및 우측/하단 축 방향과 일치하는지 수식 검증.
   - COLMAP `w2c` (`qvec` 부호/순서 `w,x,y,z`, `tvec = -R^T C`) 및 Nerfstudio `c2w` (OpenGL 축 반전 `diag(1,-1,-1,1)`)의 왼손/오른손 좌표계(`det(R)=+1`) 무결성 검증.
   - Gazebo `wideanglecamera` `<cutoff_angle>`과 `fisheye_intrinsics.yaml`의 `fx, fy` 수치 일치 여부 검증.
3. **시뮬레이션·자율주행 실패 모드 검증:**
   - `indoor_apartment.sdf` 문 폭 vs Nav2 `inflation_radius` + `robot_radius` 통과 가능성 검토.
   - `slam_toolbox` + `nav2` + `explore_lite` 기동 순서(레이스 컨디션) 및 탐색 종료 감지 로직 검토.
4. **Stage 1 리뷰 해소 확인:** `REVIEW_STAGE1.md`의 모든 항목이 실제로 수정·반영되었는지 확인 후 최종 승인.

---

## 5. 마일스톤별 완료 기준 (Definition of Done)

| Phase | 목표 | 검증 기준 (Pass Condition) |
| :--- | :--- | :--- |
| **Phase 1** | 모바일 로봇 & `ros2_control` | `sim.launch.py` 실행 후 `/joint_states`, `/odom` 발행 확인. `teleop_twist_keyboard --ros-args -p stamped:=true`로 전진/회전 시 Gazebo 로봇 이동 및 `/odom` 변화 확인. |
| **Phase 2** | 2D LiDAR + Dual Fisheye & `tf2` | `tf2_tools view_frames`에서 Section 2.3 트리 완전 일치. `/scan`, `/fisheye_front/image_raw`, `/fisheye_rear/image_raw` 수신 및 동기화 확인. |
| **Phase 3** | Stage 1 자율 탐색 | `exploration.launch.py` 실행 시 사람 개입 없이 `slam_toolbox`로 `/map` 생성, `explore_lite` → `Nav2`로 전 방 탐색 완료 및 `/exploration/complete` 발행. |
| **Phase 4** | Bridge & Stage 2 3D Recon | `full_pipeline.launch.py` 주행 중 `0.3m` / `15°` 기준으로 키프레임 저장 + `/scan_coverage/markers` 표시 + MCAP 녹화. 종료 후 `dataset_exporter` → `reconstruct_runner --verify-only` 전 항목 PASS. |

---

## 6. 에이전트 투입 순서 요약 (바로 실행용)

1. **Wave 1 (병렬 실행 가능):**
   - **Sonnet:** `[S-1]` → `[S-2]` → `[S-3]` → `[S-4]` 구현
   - **Opus:** `[O-1]` (설정 YAML) + `[O-2]` (`pose_utils`, `fisheye_geometry`) + `[O-3]` (`keyframe_capture_node`) + `[O-4]` (`dataset_exporter`) 구현
   - **Fable:** `[F-1]` (`marker_visualizer`) + `[F-2]` (`bag_recorder`) + `[F-3]` (`reconstruct_runner`) + `[F-4]` (단위 테스트 초안) 구현
2. **Wave 2 (통합):**
   - **Opus:** `[O-1]` 런치 파일 + `exploration_monitor.py` 마무리 및 `keyframe_capture_node` ↔ `ScanCoverageVisualizer` 연동
   - **Fable:** `capture_bridge.launch.py`, `full_pipeline.launch.py`, `RUNBOOK.md` 완성 및 `colcon build` + `pytest` 실행
3. **Wave 3 (1차 리뷰):**
   - **Fable:** `[F-5]` 전체 코드 검토 → `docs/dt_scanner/REVIEW_STAGE1.md` 작성 → Sonnet/Opus 수정 반영 확인
4. **Wave 4 (최종 리뷰):**
   - **Antigravity:** 전체 diff 및 `REVIEW_STAGE1.md` 기반 최종 코드 리뷰 및 승인
