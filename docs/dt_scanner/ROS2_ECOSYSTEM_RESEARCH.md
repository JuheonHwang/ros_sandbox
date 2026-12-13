# Autonomous Digital Twin Scanner — ROS 2 생태계 리서치 & 스터디 발표 정리

> **문서 목적:** ROS 2 기초(노드·토픽·서비스·액션·QoS)를 넘어, **실제 자율 주행 + 3D 디지털 트윈 스캐너** 프로젝트를 구축하려면 ROS 2 생태계(Ecosystem)에서 어떤 시스템을 가져다 어떻게 조립해야 하는지 **물리적 직관 + 시각화 중심**으로 정리한 리서치 문서입니다.  
> **활용 계획:** 본 문서(및 동반 Word 파일 `ROS2_ECOSYSTEM_RESEARCH.docx`)를 리뷰하신 뒤, 스터디 발표용 **PPT 또는 인터랙티브 HTML 슬라이드**로 변환합니다.

---

## 1. 한눈에 보는 핵심 관점: "ROS 2를 왜 쓰는가?"

스터디([docs/study/](../study/README.md))에서 배운 개념과 오늘 리서치할 생태계의 관계는 다음 한 문장으로 정리됩니다.

> **Node · Topic · Service · Action · QoS · Parameter**는 **"전기선과 콘센트 규격"**이고,  
> **URDF · `ros2_control` · `tf2` · `slam_toolbox` · `Nav2` · `message_filters` · `RViz2` · `rosbag2`**는 그 콘센트에 꽂아 쓰는 **"검증된 오픈소스 모듈(가전제품)"**입니다.

실무와 연구에서 ROS 2를 쓰는 가장 큰 이유는 모든 알고리즘을 처음부터 짜는 것이 아니라, **전체 시스템의 약 90%는 검증된 ROS 2 생태계 패키지를 조립(Configuration & Integration)**하고, **나머지 10%만 우리 프로젝트만의 핵심 커스텀 노드(`keyframe_capture_node`, `dataset_exporter`)**로 구현할 수 있기 때문입니다.

### 전체 2-Stage & 4-Layer 파이프라인 아키텍처

![전체 2-Stage & 4-Layer 파이프라인 아키텍처](figures/01_system_architecture.png)

### 왜 2-Stage + 최소 센서 구조인가?

| 구분 | Stage 1: Online (실시간 자율 주행 & 탐색) | Stage 2: Offline (주행 후 정밀 3D 복원) |
| :--- | :--- | :--- |
| **핵심 역할** | 장애물 회피, 미탐색 영역(Frontier) 판단, 스캔 커버리지 확보 | 고화질 3D 디지털 트윈(3DGS `.ply` / Mesh `.obj`) 생성 |
| **사용 센서** | 휠 엔코더 + IMU + **보급형 2D LiDAR (1대)** | **Dual Fisheye 360° 카메라 (전·후면 2대, FOV 200°)** |
| **설계 이유** | 주행 중에는 가벼운 2D 센서로 안정적·저비용 자율 탐색 | 연산량이 큰 3D 복원을 오프라인으로 분리 + Loop Closure 보정 완료된 Pose 활용 |

---

## 2. 자율주행 폐루프(Closed-Loop) 흐름 & Gazebo vs RViz2

ROS 2 입문자가 가장 먼저 머릿속에 그려야 할 그림은 **"로봇이 스스로 집을 탐색할 때 데이터가 어떻게 한 바퀴 순환하는가?"**입니다.

![자율주행 폐루프 데이터 흐름 & Gazebo vs RViz2 구분](figures/02_closed_loop_control.png)

### 데이터 순환 5단계 (시계 방향)
1. **`explore_lite` (어디로 갈지 판단):** 현재 2D 지도(`/map`)에서 아는 영역(흰색)과 모르는 영역(회색)의 경계(**Frontier**)를 찾아 목표 좌표를 결정하고, `Nav2`에 `/navigate_to_pose` **Action**을 보냅니다.
2. **`Nav2` (어떻게 갈지 경로·속도 계산):**
   - **Costmap:** 지도와 실시간 LiDAR를 겹쳐 벽 주변에 로봇 크기만큼 '위험 여백(Inflation)'을 칠합니다.
   - **Planner vs Controller:** Planner가 방 A→방 B 전체 경로를 짜고, Controller가 당장 다음 0.1초 동안의 선속도·각속도(`/cmd_vel`, `TwistStamped`)를 계산합니다.
   - **Behavior Tree:** 앞이 막히면 정지 → 제자리 회전(복구) → 경로 재탐색 같은 예외 처리를 관리합니다.
3. **`diff_drive_controller` (`ros2_control`):** 속도 명령(`/cmd_vel`)을 좌·우 바퀴 회전 속도로 변환해 전달하고, 바퀴 엔코더 값을 읽어 이동 거리(`/odom`)를 계산합니다.
4. **`Gazebo Harmonic` + `ros_gz_bridge` (가상 물리 세계 & 통역사):**
   - 물리 엔진이 마찰·충돌을 반영해 로봇을 실제로 움직이고, 가상 LiDAR 레이저와 200° 어안 영상을 생성합니다.
   - Gazebo와 ROS 2는 내부 통신 규격이 다르므로 **`ros_gz_bridge`가 통역사** 역할을 해 `/scan`, `/fisheye_*/image_raw`, `/clock` 토픽으로 번역합니다.
5. **`slam_toolbox` (지도 갱신 & 위치 보정):** `/scan`과 `/odom`을 합쳐 실시간 2D 지도(`/map`)를 업데이트하고, 다시 `explore_lite`와 `Nav2`로 넘겨 순환이 완성됩니다.

### 초보자 필독: Gazebo vs RViz2 (둘 다 3D 화면이지만 완전히 다릅니다!)

| 항목 | Gazebo Harmonic (시뮬레이터) | RViz2 (시각화 뷰어) |
| :--- | :--- | :--- |
| **본질** | 물리 법칙이 돌아가는 **'가상 현실 세계 (정답)'** | 로봇이 센서를 통해 **'인지하고 있는 머릿속'** |
| **보여주는 것** | 실제 벽, 가구, 조명, 로봇 모델, 물리 충돌 | LiDAR 점군(`/scan`), SLAM 지도(`/map`), Costmap, TF 축, 촬영 마커(`MarkerArray`) |
| **실제 로봇 전환 시** | **제거됨** (진짜 현실 세계가 대체) | **그대로 유지됨** (디버깅·모니터링 핵심 도구) |

### 스터디 복습 연결: Topic · Action · Service는 각각 어디에 쓰나?
- **Topic (연속 스트림, 1:N):** `/scan`, `/odom`, `/cmd_vel`, `/map`, 어안 이미지 — 멈추지 않고 계속 흐르는 센서·제어 데이터
- **Action (장기 작업 + 중간 피드백 + 취소):** `/navigate_to_pose` — 목표 지점까지 이동하는 데 수~수십 초가 걸리고, 중간 진행 상황 확인·목표 취소가 필수
- **Service (단발 요청/응답):** `/keyframe_capture/finalize` — "탐색 끝났으니 저장 큐 비우고 세션 마감해줘" 같은 1회성 명령

---

## 3. 물리적 로봇 구조 & `tf2` 좌표계 트리

3D 복원 프로젝트에서 가장 중요한 핵심 인프라는 **`tf2` (Transform Library 2)**입니다.  
카메라가 사진을 찍었을 때 **"방 전체 지도(`map`) 기준으로 카메라 광학 렌즈가 정확히 어느 위치·각도에 있었는가?"**를 틀리지 않고 알아야 3D 공간에 픽셀을 정확히 복원할 수 있기 때문입니다.

![물리적 로봇 센서 배치 & TF2 좌표계 트리](figures/03_robot_physics_and_tf2.png)

### URDF / Xacro + `robot_state_publisher`
- **URDF(Unified Robot Description Format):** 바퀴, 섀시, LiDAR, IMU, 전·후면 어안 카메라가 로봇 본체 기준으로 몇 cm 위, 몇 도 회전해서 붙어 있는지 XML로 적은 **로봇 설계도**입니다.
- **Xacro:** URDF에서 변수·수학식·매크로를 쓸 수 있게 해주는 전처리기입니다.
- **`robot_state_publisher`:** URDF와 `/joint_states`(바퀴 회전각)를 읽어 로봇 내부의 모든 정적·동적 좌표 변환(TF)을 자동으로 방송합니다.

### Dual Fisheye 200° × 2 배치의 물리적 이유
- 전방(`+X`)과 후방(`-X`, Yaw 180°)에 **FOV 200°** 어안 카메라 2대를 등지게 장착하면, 좌·우 측면에서 각각 **약 20°씩 시야가 겹치게(Overlap)** 됩니다.
- 덕분에 사각지대 없는 **완전 360° 영상**을 취득할 수 있으며, 겹침 영역에서 부드러운 블렌딩(ERP 스티칭)이나 Fisheye-GS 직접 학습이 가능합니다.

---

## 4. 초보자가 가장 헷갈리는 2가지 물리적 직관

ROS 2 문서를 처음 읽을 때 글로만 보면 이해하기 어려운 **두 가지 핵심 개념**을 그림으로 풀었습니다.

![map vs odom 분리 원리 & ROS vs OpenCV/COLMAP 광학 좌표축 변환](figures/04_map_odom_and_optical_frame.png)

### 직관 ①: 왜 `map`과 `odom` 프레임을 굳이 두 개로 나누는가?
- **`odom → base_footprint` (발행: `diff_drive_controller`)**
  - 바퀴 회전량(엔코더)을 적분해서 계산합니다.
  - **장점:** 매 순간 부드럽고 끊김(점프)이 없습니다.
  - **단점:** 바닥 미끄러짐이나 미세한 바퀴 반지름 오차가 쌓여 시간이 지날수록 실제 위치와 멀어집니다(**드리프트, Drift**).
- **`map → odom` (발행: `slam_toolbox`)**
  - LiDAR로 주변 벽 모양을 보고, 이미 지나갔던 곳을 다시 만나면(**Loop Closure**) 누적된 드리프트를 한 번에 보정합니다.
  - **특징:** 보정 순간 좌표가 뚝 **점프(불연속)**할 수 있습니다.
- **분리해서 얻는 이점:**
  - 주행 제어기(`Nav2` Local Controller)는 갑자기 위치가 튀면 로봇이 급발진/휘청거리므로 **부드러운 `odom`**을 쓰고,
  - 지도 작성과 3D 복원(`keyframe_capture_node`)은 전역 정확도가 중요하므로 **보정된 `map`**을 동시에 쓸 수 있습니다!

### 직관 ②: 왜 `*_optical_frame`에 `rpy=(-90°, 0, -90°)` 회전을 미리 달아두는가?
- **ROS 로봇 표준 좌표계 (REP-103):** 로봇이 바라보는 쪽이 **`+X`**, 왼쪽이 **`+Y`**, 위가 **`+Z`** (오른손 법칙).
- **컴퓨터 비전(OpenCV / COLMAP / 3DGS) 카메라 좌표계:** 카메라가 바라보는 시선(깊이)이 **`+Z`**, 이미지 오른쪽이 **`+X`**, 이미지 아래쪽이 **`+Y`**.
- URDF에서 `fisheye_*_link` 아래에 `rpy="-1.5708 0 -1.5708"`(`-90°, 0°, -90°`) 회전된 `*_optical_frame`을 고정 자식으로 붙여두면, **`tf2`가 자동으로 비전 표준 좌표계 기준의 4×4 카메라 행렬을 계산**해 줍니다.

---

## 5. `ros2_control` 하드웨어 추상화: 시뮬레이션 → 실제 로봇 이식 원리

이 프로젝트의 핵심 학습 목표 중 하나가 **`ros2_control` 프로토콜**입니다.  
왜 Gazebo 플러그인에 바로 `/cmd_vel`을 연결하지 않고, 한 단계 더 거쳐서 `ros2_control`을 쓸까요?

![ros2_control 하드웨어 추상화 계층](figures/05_ros2_control_hal.png)

- **`controller_manager`:** 표준 제어기(`diff_drive_controller`, `joint_state_broadcaster`)를 관리하는 컨테이너입니다.
- **Hardware Interface 플러그인 교체:**
  - **지금(가상 시뮬레이션):** 맨 아래에 `gz_ros2_control` 플러그인 + Gazebo Harmonic 연결.
  - **나중(실제 모바일 로봇):** 맨 아래 플러그인만 실물 모터 드라이버(CAN/Serial/MCU)와 실물 LiDAR·360° 카메라 드라이버로 교체.
- **결과:** 위쪽의 `explore_lite`, `Nav2`, `slam_toolbox`, `keyframe_capture_node`, `RViz2`는 **단 한 줄의 코드 수정 없이 그대로 동작**합니다. 이것이 ROS 2가 산업계·연구실 표준이 된 핵심 이유입니다.

---

## 6. Bridge 노드 동작 원리 & Stage 1 → Stage 2 실내 탐색·복원 흐름

우리가 직접 작성하는 10% 핵심 커스텀 노드인 **`keyframe_capture_node`**는 ROS 2 생태계의 4가지 도구를 한데 묶는 **오케스트레이터** 역할을 합니다.

![Bridge 노드 동기화·모션 필터링 & 실내 Frontier 탐색 → 3D 복원 흐름](figures/06_bridge_sync_and_exploration.png)

### `keyframe_capture_node`의 4가지 핵심 동작
1. **시간 동기화 (`message_filters::ApproximateTimeSynchronizer`):**
   - 스터디 [07_sync.md](../study/07_sync.md) / [sync.py](../../ws/src/latency_lab/latency_lab/sync.py)에서 실습한 바로 그 도구입니다.
   - 10 Hz로 들어오는 전·후면 어안 영상은 미세한 시간 오차(jitter)가 있을 수 있으므로, `slop ≤ 50ms` 이내로 가장 가까운 쌍만 묶어 콜백을 실행합니다.
2. **과거 시점 포즈 조회 (`tf2_ros::Buffer.lookupTransform`):**
   - 이미지가 처리 노드에 도착한 '현재 시각'이 아니라, **실제로 촬영된 시각(`header.stamp`)**의 `map → cam_rig_link` 포즈를 `tf2` 버퍼에서 정확히 꺼냅니다.
3. **모션 기반 필터링 (0.3m 이동 또는 15° 회전):**
   - 로봇이 제자리에 멈춰 있거나 천천히 움직일 때 초당 10장씩 저장하면 중복 이미지만 수천 장 쌓여 3DGS 학습이 느려지고 품질이 떨어집니다.
   - 직전 키프레임 대비 **이동 거리 ≥ 0.3m 또는 회전각 ≥ 15°**일 때만 비동기 스레드로 PNG + 4×4 변환 행렬(`keyframes.jsonl`)을 저장합니다.
4. **실시간 시각화(`visualization_msgs/MarkerArray`) & 블랙박스 백업(`rosbag2` MCAP):**
   - 촬영된 지점의 구체·이동 궤적·카메라 시야각 프러스텀을 `/scan_coverage/markers`로 발행해 **RViz2에서 어디가 찍혔고 어디가 비었는지 실시간 확인**합니다.
   - 동시에 `rosbag2` **MCAP** 포맷(ROS 2 Jazzy 기본 저장소, 고속·Foxglove 호환)으로 `/tf`, `/scan`, 어안 원본을 녹화해 오프라인 재현성을 보장합니다.

### Stage 2 오프라인 3D 복원 (`dataset_exporter` → 3DGS / Open3D)
- 탐색 완료 후 `dataset_exporter`가 수집된 키프레임과 `equidistant` 어안 Intrinsic 파라미터를 **COLMAP(`OPENCV_FISHEYE`)** 및 **Nerfstudio/3DGS(`transforms.json`)** 포맷으로 변환합니다.
- 필요 시 전·후면 200° 어안을 **360° ERP(Equirectangular)** 또는 **가상 핀홀 뷰**로 변환해 일반 3DGS/Open3D 파이프라인에도 바로 투입할 수 있습니다.

---

## 7. 리서치하며 발견한 실전 함정 (ROS 2 Jazzy + Gazebo Harmonic 인사이트)

> 스터디 발표에서 이 섹션을 짚어주면 **"단순 개념 나열이 아니라 실제 Jazzy 환경에서 부딪힐 기술 이슈까지 사전 조사했다"**는 강한 인상을 줄 수 있습니다.

1. **ROS 2 Jazzy의 `Twist` → `TwistStamped` 전환:**
   - 기존 ROS 2 Humble 예제들은 타임스탬프가 없는 `geometry_msgs/Twist`를 쓰지만, **Jazzy의 `diff_drive_controller`는 타임스탬프가 포함된 `TwistStamped`가 기본**입니다.
   - 따라서 `Nav2`(`enable_stamped_cmd_vel: true`), `diff_drive_controller`, 키보드 조종(`teleop_twist_keyboard --ros-args -p stamped:=true`) 전 구간의 메시지 타입을 일치시켜야 로봇이 움직입니다.
2. **`use_sim_time: true` 및 `/clock` 브릿지 누락:**
   - 노드 하나라도 현실 시스템 시계(`use_sim_time: false`)를 쓰면 `tf2`에서 `"Extrapolation into the past/future"` 에러가 발생하며 SLAM과 동기화가 깨집니다.
3. **3D 복원을 위한 실내 Gazebo 월드 텍스처 설계:**
   - 단색 회색 벽만 있는 가상 방에서는 Feature(특징점)가 없어 3DGS/SfM이 실패합니다. 방별 색상·가구·패턴·충분한 조명을 배치해야 하고, `explore_lite`가 무한 공간으로 나가지 않도록 **외벽이 완전히 닫힌 폐쇄 구조**여야 탐색이 깔끔하게 종료됩니다.
4. **Gazebo `wideanglecamera`의 `CameraInfo` 주의:**
   - Gazebo 어안 센서에서 브릿지되는 `CameraInfo`는 표준 핀홀 모델 값으로 채워질 수 있어, 실제 `equidistant` Intrinsic(`fx, fy, cx, cy, k1..k4`)은 별도 단일 설정 파일(`fisheye_intrinsics.yaml`)로 관리하는 것이 안전합니다.

---

## 8. 오늘 저녁 스터디 발표 구성안 (10~12분 + Q&A 5분)

| 슬라이드 | 제목 | 시간 | 사용할 시각화 | 핵심 멘트 |
| :---: | :--- | :---: | :---: | :--- |
| **1** | **배경 & 프로젝트 컨셉** | 1.5분 | 그림 1 (전체 아키텍처) | "노드·토픽 기초 다음 단계로, 실제 로봇 프로젝트를 설계하며 ROS 2 생태계 지도를 리서치해 보았다." |
| **2** | **왜 2-Stage + 최소 센서인가?** | 1.5분 | 표 + 그림 1 | "실시간은 가벼운 2D LiDAR 자율 탐색, 무거운 3D 복원은 오프라인으로 분리해 현실성과 화질을 동시에 잡는다." |
| **3** | **자율주행 폐루프 & 통신 규격** | 2.0분 | 그림 2 (폐루프 & Gazebo/RViz2) | "Topic/Action/Service가 각각 어디에 쓰이는지 + Gazebo(현실) vs RViz2(로봇 머릿속) 차이 강조." |
| **4** | **몸체, 좌표계(`tf2`) & 물리적 직관** | 2.5분 | 그림 3 + 그림 4 | "`map` vs `odom`을 나누는 이유(드리프트 vs 점프)와 `*_optical_frame` 회전 이유를 그림으로 직관 설명." |
| **5** | **`ros2_control`의 힘 (이식성)** | 1.5분 | 그림 5 (`ros2_control` HAL) | "하드웨어 플러그인만 바꾸면 시뮬레이션 코드를 실제 로봇에 수정 없이 옮길 수 있다." |
| **6** | **Bridge 노드 & 탐색→복원 흐름** | 2.0분 | 그림 6 (타임라인 & 실내 맵) | "스터디 7장(`message_filters`)이 실제 전·후면 카메라 동기화에 그대로 쓰인다 + 모션 필터링 + RViz 마커 + MCAP." |
| **7** | **Jazzy 실전 포인트 & 구현 로드맵** | 1.0분 | 요약 표 | "`TwistStamped`, `use_sim_time`, 텍스처 월드 등 사전 조사 포인트 + Phase 1~4 단계별 구현 계획." |

---

## 9. 예상 질문(Q&A) 치트시트

| 예상 질문 | 2~3문장 핵심 답변 |
| :--- | :--- |
| **Q1. Gazebo랑 RViz2가 둘 다 3D인데 뭐가 다른가요?** | **Gazebo**는 물리 법칙과 센서 신호를 만들어 내는 **가상 현실 시뮬레이터(정답 세계)**이고, **RViz2**는 로봇이 센서를 통해 **인지한 ROS 토픽(LiDAR, 지도, TF, 마커)**을 보는 시각화 도구입니다. 실제 로봇으로 넘어가면 Gazebo는 없어지지만 RViz2는 그대로 씁니다. |
| **Q2. 왜 `map`이랑 `odom` 프레임을 굳이 두 개로 나누나요?** | 바퀴 기반 `odom`은 부드럽지만 미끄러짐 오차가 쌓이고, SLAM 기반 `map`은 정확하지만 루프 클로저 순간 위치가 튈 수 있습니다. 둘을 분리해야 주행 제어기는 부드러운 `odom`으로 흔들림 없이 달리고, 지도·3D 복원은 정확한 `map`을 쓸 수 있습니다. |
| **Q3. 실시간 3D SLAM 대신 왜 2D SLAM + 오프라인 3DGS로 나눴나요?** | 주행 중 장애물 회피와 탐색 여부 판단은 가벼운 2D LiDAR로 충분합니다. 반면 3DGS/Mesh 복원은 연산량이 크고, 주행이 끝난 뒤 루프 클로저가 완료된 정밀 Pose로 오프라인 복원하는 편이 최종 품질이 훨씬 좋습니다. |
| **Q4. Topic, Service, Action을 이 프로젝트에서 어떻게 구분해 쓰나요?** | 끊임없이 흐르는 센서·속도 데이터(`/scan`, `/odom`, `/cmd_vel`, 이미지)는 **Topic**, 오래 걸리고 진행 피드백·취소가 필요한 자율 이동(`/navigate_to_pose`)은 **Action**, 촬영 세션 마감처럼 1회성 요청/응답은 **Service**를 씁니다. |
| **Q5. 시뮬레이션 말고 실제 로봇에 옮기려면 무엇을 바꿔야 하나요?** | Gazebo, `ros_gz_bridge`, `gz_ros2_control`만 빼고, 실제 모터 드라이버(`ros2_control` Hardware Interface)와 실물 LiDAR·카메라 드라이버 노드로 교체하면 됩니다. 상위 `slam_toolbox`, `Nav2`, `explore_lite`, `keyframe_capture_node`는 그대로 재사용합니다. |

---

## 10. 워드 문서 리뷰 체크리스트 (PPT / HTML 변환 전 확인용)

워드 파일(`ROS2_ECOSYSTEM_RESEARCH.docx`)을 검토하시면서 아래 항목에 의견을 남겨주시면 바로 발표 자료(PPT 또는 HTML)에 반영하겠습니다.

- [ ] **발표 시간 / 분량:** 10~12분(7장) 구성이 적당한지, 더 줄이거나 늘릴 파트가 있는지?
- [ ] **강조할 섹션:** 스터디원 수준에 맞춰 특히 더 자세히 설명하고 싶은 부분(예: `tf2` 수식, `Nav2` 내부 구조, `3DGS` 연결부)이 있는지?
- [ ] **발표 자료 포맷 선택:** PowerPoint(`.pptx`) vs 브라우저용 인터랙티브 HTML 슬라이드(Reveal.js 스타일 단일 파일)?
- [ ] **추가하고 싶은 시각화:** 현재 6개 그림 외에 추가로 그려줬으면 하는 개념이 있는지?
