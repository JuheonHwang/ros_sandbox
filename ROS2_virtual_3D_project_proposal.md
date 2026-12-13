# Autonomous Digital Twin Scanner (ROS 2 Side Project)

## 1. 프로젝트 개요
- **목표:** `ros2_control` 프로토콜과 ROS 2 핵심 생태계(`tf2`, `Nav2`, `slam_toolbox`, `visualization_msgs`, `message_filters` 등)를 학습하면서, 가상 환경에서 **자율 주행 + 360° 영상 취득 + 3D 디지털 트윈 복원** 파이프라인을 구축.
- **컨셉:** 미지의 실내 공간을 모바일 로봇이 자율 탐색하며 Dual Fisheye 360° 영상을 수집하고, 탐색 완료 후 고해상도 3D 디지털 트윈을 생성하는 **2-Stage 자율 주행 디지털 트윈 스캐너**.
- **시뮬레이터:** Gazebo Harmonic (또는 NVIDIA Isaac Sim)

---

## 2. 센서 및 하드웨어 구성 (최소 비용 / 현실성 기준)
실제 모바일 로봇에 이미 탑재되어 있다고 가정할 수 있는 최소 센서 구성에 360° 카메라 페이로드만 추가하는 구조.

| 구분 | 센서 / 장치 | 역할 | 비고 |
| :--- | :--- | :--- | :--- |
| **기본 플랫폼** | 휠 엔코더 + IMU | `ros2_control` 구동 및 오도메트리(`/odom`) 추정 | 모바일 로봇 기본 사양 |
| **기본 플랫폼** | 보급형 2D LiDAR (1대) | Stage 1 실시간 2D SLAM 및 장애물 회피 | 약 8~12만 원대 (로봇 기본 탑재 가정) |
| **핵심 페이로드** | Dual Fisheye 360° 카메라 (전/후면 2대) | Stage 2 오프라인 3D 복원용 고해상도 영상 취득 | FOV 195°~210°, `equidistant` 왜곡 모델 |

---

## 3. 2-Stage 파이프라인 설계

| 구분 | Stage 1: Online (실시간 주행 & 탐색) | Stage 2: Offline (주행 후 정밀 복원) |
| :--- | :--- | :--- |
| **핵심 목적** | 장애물 회피, 미탐색 영역(Frontier) 판단, 스캔 커버리지 확인 | 고화질 3D 디지털 트윈(3DGS / Mesh) 생성 |
| **입력 데이터** | 휠 오도메트리(`/odom`), 2D LiDAR(`/scan`) | 동기화된 Dual Fisheye 원본 + 최적화된 `tf2` Pose |
| **출력 결과** | `OccupancyGrid` (2D 지도), 실시간 촬영 마커 | 3D Gaussian Splatting(`.ply`) 또는 Textured Mesh(`.obj`) |
| **핵심 패키지** | `ros2_control`, `Nav2`, `slam_toolbox`, `m-explore-ros2` | `rosbag2` (MCAP), Keyframe Exporter, Fisheye-GS / Open3D |
| **시각화** | RViz2 (로봇 경로, Costmap, 촬영 완료 Keyframe 마커) | 외부 3D 뷰어 / Foxglove |

---

## 4. 전체 ROS 2 노드 아키텍처 (4개 레이어)

### Layer 1: Simulation & Hardware (`Gazebo` + `ros2_control`)
- `gz_sim` & `ros_gz_bridge`: 물리 시뮬레이션, 2D LiDAR(`/scan`), IMU(`/imu`), 전·후면 어안 카메라(`/fisheye_front/image_raw`, `/fisheye_rear/image_raw`) 발행.
- `controller_manager`: `gz_ros2_control` 플러그인을 통해 `joint_state_broadcaster`, `diff_drive_controller` 실행.
- `robot_state_publisher`: URDF와 `/joint_states` 기반으로 로봇 내부 정적/동적 TF 발행.

### Layer 2: Stage 1 — Real-time Mapping & Exploration
- `slam_toolbox` (Online Async): `/scan`과 `/odom`으로 실시간 2D 지도(`/map`) 작성 및 `map → odom` 보정 TF 발행.
- `nav2_bringup`: `/map`, `/scan`, `/odom` 기반 경로 계획 및 `/cmd_vel` 제어 명령 발행.
- `explore_lite` (`m-explore-ros2`): `/map`에서 미탐색 경계(Frontier)를 탐색해 `Nav2`의 `NavigateToPose` 액션으로 목표 좌표 자동 전송.

### Layer 3: Bridge — Keyframe Capture & Visualization (핵심 커스텀 노드)
- `keyframe_capture_node`: 전·후면 어안 영상과 `tf2` 포즈를 동기화해 일정 이동량 이상일 때만 키프레임 저장.
- RViz2에 `visualization_msgs/MarkerArray`로 촬영 완료 지점 및 카메라 시야각을 실시간 표시.

### Layer 4: Stage 2 — Offline 3D Reconstruction
- `dataset_exporter`: 탐색 종료 후 키프레임 이미지, 어안 Intrinsic(`equidistant`), `map → fisheye_*_optical_frame` Extrinsic을 COLMAP 또는 `transforms.json` 포맷으로 변환.
- 3D Recon 파이프라인: Fisheye 지원 3DGS(Fisheye-GS, 3DGUT 등) 또는 ERP 스티칭 후 표준 3DGS/Open3D 복원 수행.

---

## 5. 핵심 토픽 및 인터페이스 명세

| Publisher 노드 | 토픽 / 액션 이름 | 메시지 타입 | Subscriber 노드 | 역할 |
| :--- | :--- | :--- | :--- | :--- |
| `explore_lite` | `/navigate_to_pose` (Action) | `nav2_msgs/action/NavigateToPose` | `nav2_bt_navigator` | 미탐색 영역 목표 좌표 전송 |
| `nav2_controller` | `/cmd_vel` | `geometry_msgs/msg/TwistStamped` | `diff_drive_controller` | 로봇 선속도/각속도 제어 명령 |
| `diff_drive_controller` | `/odom` | `nav_msgs/msg/Odometry` | `slam_toolbox`, `nav2` | 휠 엔코더 기반 오도메트리 |
| `ros_gz_bridge` | `/scan` | `sensor_msgs/msg/LaserScan` | `slam_toolbox`, `nav2` | 2D LiDAR 거리 데이터 |
| `slam_toolbox` | `/map` | `nav_msgs/msg/OccupancyGrid` | `nav2`, `explore_lite` | 실시간 2D 점유 격자 지도 |
| `ros_gz_bridge` | `/fisheye_front/image_raw`<br>`/fisheye_rear/image_raw` | `sensor_msgs/msg/Image` | `keyframe_capture_node` | 전·후면 200° 어안 원본 영상 |
| `ros_gz_bridge` | `/fisheye_front/camera_info`<br>`/fisheye_rear/camera_info` | `sensor_msgs/msg/CameraInfo` | `keyframe_capture_node` | 어안 렌즈 Intrinsic 파라미터 |
| `keyframe_capture_node` | `/scan_coverage/markers` | `visualization_msgs/msg/MarkerArray` | `RViz2` | 촬영된 카메라 위치·시야각 시각화 |

---

## 6. TF2 좌표계 트리 (Coordinate Frames)

```text
map                                 (월드 고정 좌표계)
 └── odom                           [발행: slam_toolbox — 드리프트 보정]
      └── base_footprint            [발행: diff_drive_controller — 바닥면 2D 포즈]
           └── base_link            [발행: robot_state_publisher — 로봇 본체 중심]
                ├── lidar_link      [정적 TF — 2D LiDAR 위치]
                ├── imu_link        [정적 TF — IMU 위치]
                └── cam_rig_link    [정적 TF — 상단 360° 카메라 마운트 중심]
                     ├── fisheye_front_link (+X 방향)
                     │    └── fisheye_front_optical_frame (Z-앞, X-우, Y-하)
                     └── fisheye_rear_link  (-X 방향, Yaw 180°)
                          └── fisheye_rear_optical_frame  (Z-앞, X-우, Y-하)
```

> **Note:** OpenCV/COLMAP/3DGS 좌표계 호환을 위해 URDF에서 `*_optical_frame`에 `rpy="-1.5708 0 -1.5708"` 회전을 미리 적용해 둔다.

---

## 7. Bridge 노드 (`keyframe_capture_node`) 동작 로직
1. **시간 동기화:** `message_filters::ApproximateTimeSynchronizer`로 전·후면 어안 이미지 토픽 쌍을 동기화 수신.
2. **모션 기반 필터링:** `tf2_ros::Buffer.lookupTransform("map", "cam_rig_link", stamp)` 조회 후, 직전 키프레임 대비 **이동 거리 0.3m 이상** 또는 **회전각 15° 이상**일 때만 저장.
3. **저장 및 시각화:** 전·후면 이미지와 `map → fisheye_*_optical_frame` 4x4 행렬을 기록하고, RViz2에 `MarkerArray`로 스캔 위치 표시.
4. **백업 (`rosbag2` MCAP):** 주행 중 `/tf`, `/tf_static`, `/fisheye_*/image_raw`, `/scan`을 MCAP 포맷으로 녹화해 오프라인 재현성 확보.

---

## 8. 권장 ROS 2 워크스페이스 패키지 구조
- `dt_robot_description`: 모바일 로봇 + 2D LiDAR + Dual Fisheye URDF/Xacro, `ros2_control` YAML
- `dt_sim_gz`: Gazebo Harmonic 실내 World 파일, `ros_gz_bridge` YAML, 시뮬레이션 런치 파일
- `dt_navigation`: `slam_toolbox`, `Nav2`, `explore_lite` 파라미터 및 자율 탐색 런치 파일
- `dt_capture_bridge`: `keyframe_capture_node`, RViz2 마커 시각화, Stage 2 데이터셋 변환 스크립트

---

## 9. 단계별 구현 마일스톤
1. **Phase 1: 모바일 로봇 & `ros2_control` 셋업**
   - Gazebo 실내 공간에 2륜 차동 구동 로봇 스폰, `diff_drive_controller` 연동 및 키보드 주행 확인.
2. **Phase 2: 2D LiDAR + Dual Fisheye 릭 & `tf2` 검증**
   - 센서 부착 후 RViz2에서 `TF` 트리, `/scan`, 전·후면 어안 영상 동기화 확인.
3. **Phase 3: Stage 1 자율 탐색 구축**
   - `slam_toolbox` + `Nav2` + `explore_lite` 연동해 사람 개입 없이 실내 전체 2D 매핑 및 자율 탐색 완료.
4. **Phase 4: Bridge 노드 & Stage 2 오프라인 3D Recon**
   - `keyframe_capture_node`로 데이터셋 자동 추출 후, 3DGS(또는 Open3D)로 최종 3D 디지털 트윈 생성.
