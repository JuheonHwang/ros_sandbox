# DT Scanner — Stage 2 최종 코드 리뷰 리포트 (Wave 4, Antigravity)

- **최종 리뷰어:** Antigravity
- **리뷰 대상:** Sonnet / Opus / Fable 전체 구현물 (`ws/src/dt_*` 4개 패키지, `Dockerfile.dt`, `compose.yaml`, 테스트 스위트) 및 [REVIEW_STAGE1.md](./REVIEW_STAGE1.md) 해소 여부
- **검증 방식:** 전체 소스 정적 감사 + 독립 3D 기하/좌표계 수치 검증(`pose_utils`, `fisheye_geometry`, COLMAP/OpenGL 왕복 오차, `valid_fov_deg=176°` 시야각 정량 측정) + Stage 1 리뷰 항목 재확인
- **작성일:** 2026-12-13

---

## 1. 최종 판정: **조건부 승인 (Conditional Approve)**

전반적인 코드 품질, 아키텍처 일관성, 테스트 커버리지(350개 테스트), Jazzy/Harmonic 실측 디버깅 수준이 **매우 우수**합니다.  
특히 1차 리뷰(Fable)에서 Docker 실실행으로 잡아낸 F-1(`controller_manager.yaml` 분리), F-2(`image_qos:=reliable`), F-3(이중 SIGINT 보호), F-6(`valid_fov_deg`) 수정이 모두 정확히 반영되었음을 확인했습니다.

다만 1차 리뷰에서 놓친 **신규 이슈 8건(MAJOR 4건, MINOR 4건 — Fable 작성 코드 포함)**을 발견했습니다. 아래 **MAJOR 4건([A-1]~[A-4])**은 수정 분량이 작고 효과가 크므로, 반영 후 최종 Merge를 권장합니다.

---

## 2. 독립 검증 결과 (Section 4, Stage 2 체크리스트)

| # | 검증 영역 | 결과 | 근거 |
| :- | :--- | :--- | :--- |
| 1 | Fable 작성 코드 교차 감사 | **이슈 2건 발견** | `reconstruct_runner.py` `--ros-args` 미처리([A-1]), `dt_scanner.rviz` 마커 QoS 불일치([A-3]). `marker_visualizer.py`, `bag_recorder.py`, 런치 파일들은 설계·시그널 처리 모두 매우 탄탄함 |
| 2 | 3D 기하 & 좌표계 수치 검증 | **통과 (오차 < 1e-15)** | • `front_optical`: `+Z=[1,0,0]`, `+X=[0,-1,0]`, `+Y=[0,0,-1]`, `det=+1.0`<br>• `rear_optical`: `+Z=[-1,0,0]`, `+X=[0,1,0]`, `+Y=[0,0,-1]`, `det=+1.0`<br>• COLMAP `w2c` 투영·왕복 오차 `8.88e-16` / `4.44e-16`<br>• OpenGL `c2w` (`det=+1.0`) 왕복 오차 `0.0`, `RIG_FROM_ERP_GL` `det=+1.0` |
| 3 | 시뮬레이션·자율주행 실패 모드 | **이슈 3건 발견** | `velocity_smoother` 타임스탬프 재발행 버그([A-2]), `keyframe_capture_node` 동시 `finalize` 경쟁([A-4]), 단일 후방 캐스터 급제동 피칭 위험([A-5]) |
| 4 | Stage 1 리뷰(F-1~F-10) 반영 | **전 항목 해소 확인** | F-1~F-10 모두 코드 반영 확인. 미결 O-1~O-3에 대한 최종 판단은 4장에 기록 |
| 5 | 기존 저장소 무결성 | **통과** | `ros2_study`, `latency_lab`, `ipc_lab`, `turtlesim`, 기본 `compose.yaml` `ros` 서비스 무변경 |

---

## 3. Stage 2 신규 발견 이슈 (Antigravity Audit)

### 3.1 MAJOR (수정 권장)

| ID | 대상 (담당) | 위치 | 문제 및 영향 | 권장 수정 |
| :- | :--- | :--- | :--- | :--- |
| **A-1** | `reconstruct_runner.py` (Fable) | `ws/src/dt_capture_bridge/dt_capture_bridge/reconstruct_runner.py:1542-1544` | `dataset_exporter.py`·`bag_recorder.py`와 달리 `--ros-args` 제거 로직이 없음. `ros2 run dt_capture_bridge reconstruct_runner ... --ros-args ...` 또는 런치에서 실행 시 `argparse`가 코드 2로 실패 | `dataset_exporter.main()`과 동일하게 `rclpy.utilities.remove_ros_args()`(또는 `--ros-args` 슬라이스)로 ROS 인자 제거 후 파싱 |
| **A-2** | `nav2_params.yaml` (Opus) | `ws/src/dt_navigation/config/nav2_params.yaml:253` | `velocity_smoother`에 `stamp_smoothed_velocity_with_smoothing_time: false`가 설정됨. Stage 1 O-4에서 관찰된 `diff_drive_controller`의 *"0.5 s 넘게 오래된 메시지 무시"* 경고의 **직접 원인**이며, 감속 램프다운 후반부 명령이 드롭될 수 있음 | `stamp_smoothed_velocity_with_smoothing_time: true`로 변경 |
| **A-3** | `dt_scanner.rviz` (Sonnet) | `ws/src/dt_robot_description/rviz/dt_scanner.rviz:164-174` | `keyframe_capture_node`는 늦게 켠 RViz도 즉시 마커를 받도록 `/scan_coverage/markers`를 `TRANSIENT_LOCAL`로 발행하지만, `dt_scanner.rviz`는 `Durability Policy: Volatile`로 구독함 → 탐색 도중/종료 후 RViz를 켜면 마커가 보이지 않음 | `Scan Coverage` 디스플레이의 `Durability Policy`를 `Transient Local`, `Depth: 1`로 변경 |
| **A-4** | `keyframe_capture_node.py` (Opus) | `ws/src/dt_capture_bridge/dt_capture_bridge/keyframe_capture_node.py:507-537` | `self._finalized`가 `_worker.join()` 이후(533줄)에야 `True`가 됨. `_on_exploration_complete`가 `finalize()`를 수행하는 도중 Ctrl-C가 들어오거나 멀티스레드 실행 시 재진입하면, 이미 종료된 워커 큐에 `None`이 중복 투입되거나 메타가 두 번 쓰일 수 있음 | `self._finalizing` 플래그 + `self._finalize_done = threading.Event()`를 도입해 단 하나의 호출자만 드레인/종료를 수행하고 동시 호출자는 완료를 대기하도록 보강 |

### 3.2 MINOR (개선 권장)

| ID | 대상 (담당) | 위치 | 내용 |
| :- | :--- | :--- | :--- |
| **A-5** | `chassis.xacro` (Sonnet) | `ws/src/dt_robot_description/urdf/chassis.xacro:22,131-150` | 구동축(`x=0`) 뒤쪽(`x=-0.15`)에만 단일 캐스터가 있어, 무게중심(`x≈0`, 센서 포함 `h≈0.09m`) 상태에서 `-1.0 m/s²` 급제동 시 전방 피칭 토크(`~0.77 N·m`)가 복원 토크(`~0.14 N·m`)를 넘어 로봇 코가 바닥 쪽으로 숙여질 수 있음(LiDAR/카메라 틸트 유발). 전방 대칭 저마찰 캐스터(`x=+0.15`) 추가 권장 |
| **A-6** | `fisheye_geometry.py` (Opus) | `ws/src/dt_capture_bridge/dt_capture_bridge/fisheye_geometry.py:467-468` | Gazebo 실제 유효 화각(`valid_fov_deg=176°`) 기준 기본 핀홀 뷰(`fov=90°`, `yaw/pitch=±45°`)의 `v1~v4` 외곽에 **3.6% 검은 테두리**가 발생함. Nerfstudio는 `masks/`로 마스킹되지만, 원본 Graphdeco 3DGS(`--backend 3dgs`)는 마스크를 읽지 않으므로 `fov=80°`, `yaw/pitch=±35°` 조합을 문서화(또는 기본값 조정)하면 검은 테두리 0% 확보 가능 |
| **A-7** | `dataset_exporter.py` (Opus) | `ws/src/dt_capture_bridge/dt_capture_bridge/dataset_exporter.py:239-243` | `--mcap-bag` 포즈 재조회 시 `rear_optical`도 전면 `stamp_sec`로 조회함(실시간 캡처는 `t_rear` 사용). 시뮬레이션에서는 동일 스텝이라 무방하나, 향후 실제 비동기 셔터 하드웨어 확장 시 `rear_stamp_sec` 기록을 고려할 것. 또한 진정한 루프 클로저 사후 보정 포즈를 얻으려면 추후 `slam_toolbox` 포즈 그래프 직렬화 연동이 필요 |
| **A-8** | `exploration_monitor.py` (Opus/Fable) | `ws/src/dt_navigation/scripts/exploration_monitor.py:211-223` | Stage 1(F-5)에서 추가한 정체 판정 로직(`_known_area_m2`, `stall_timeout_sec`)에 대한 단위 테스트가 없음. 순수 Python 단위 테스트 추가 권장 |

---

## 4. Stage 1 미결 사항(O-1 ~ O-3)에 대한 최종 설계 판단

1. **O-1 (Gazebo `wideanglecamera` 실제 180° 제한 vs 계약 200°):**
   - **결정:** 현재 적용된 `valid_fov_deg: 176.0` 완화책을 **채택**하고, 로봇 카메라를 3대로 늘리지 않습니다.
   - **근거:** 프로젝트 컨셉이 상용 듀얼 어안 360° 리그이고, 180° 클리핑은 `gz-rendering8`의 시뮬레이터 제약입니다. 로봇이 실내를 이동·회전하며 다중 시점(0.3m / 15°)을 확보하므로 3DGS/Nerfstudio 학습에는 충분하며, `fisheye_mask.png`로 검은 테두리가 마스킹됩니다. 단, `IMPLEMENTATION_PLAN.md` Section 2.4에 *"명목 투영 FOV 200° / Gazebo 유효 영역 176°"*를 명시합니다.
2. **O-2 (`explore_lite` 탐색 완료가 정체 감지에 의존):**
   - **원인 분석:** `explore_params.yaml`이 팽창(Inflation) 없는 raw `/map`을 구독해 벽·가구 모서리 바로 옆 프론티어를 생성하고, `nav2_params.yaml`의 `xy_goal_tolerance: 0.30` / `NavfnPlanner tolerance: 0.5` 때문에 Nav2가 즉시 `SUCCEEDED`를 반환 → `explore_lite`가 해당 프론티어를 블랙리스트에 올리지 못하고 무한 재전송합니다.
   - **결정:** `exploration_monitor`의 정체 감지는 안전망으로 유지하되, 후속 튜닝으로 `explore_params.yaml`의 `costmap_topic`을 `/global_costmap/costmap`으로 전환하거나 `xy_goal_tolerance`를 `0.15`로 낮추어 근본 원인을 줄이는 것을 권장합니다.
3. **O-3 (`Image.header.frame_id`가 스코프 센서명으로 발행됨):**
   - **결정:** `gz-sensors8` 제약으로 **현 상태 수용**. `keyframe_capture_node`가 파라미터 프레임명으로 TF를 조회하고 `camera_info`는 계약대로 `fisheye_*_optical_frame`을 가지므로 파이프라인 기능에 영향이 없습니다.

---

## 5. 다음 단계 제안

1. **즉시 반영 (약 10분):** 위 **MAJOR 4건([A-1]~[A-4])** + 원할 경우 **A-5(전방 캐스터)** 수정 후 `colcon test` 재확인
2. **최종 승인:** 수정 확인 즉시 Wave 4 완료 및 메인 브랜치 머지 가능
