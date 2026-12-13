# DT Scanner 실행 안내서 (RUNBOOK)

> 핵심 질문: Phase 1~4 를 어떤 명령으로 빌드·실행하고, 각 Phase 의 통과 조건을 어떻게 확인하나?

이 문서의 명령은 모두 `dt` 컨테이너(ROS 2 Jazzy + Gazebo Harmonic) 안에서 실제 인자 이름을 확인한 것입니다. 설계 계약은 `IMPLEMENTATION_PLAN.md` Section 2, 통과 조건은 Section 5 를 따릅니다.

## 1. 준비: 컨테이너와 빌드

### 컨테이너 기동

`dt` 서비스는 compose 프로필 `dt` 에 묶여 있어 기본 `up` 으로는 뜨지 않습니다.

```bash
# 호스트
docker compose --profile dt up -d dt
docker compose exec dt bash          # 터미널마다 하나씩
```

컨테이너의 `~/.bashrc` 가 `/opt/ros/jazzy`, `/opt/dt_deps_ws/install`(explore_lite), `/ws/install` 을 차례로 source 합니다. `bash -lc '...'` 처럼 비대화형으로 쓸 때는 직접 source 해야 합니다.

### 빌드

```bash
cd /ws
colcon build --packages-select dt_robot_description dt_sim_gz dt_navigation dt_capture_bridge
source install/setup.bash
```

### 테스트

```bash
cd /ws
colcon test --packages-select dt_robot_description dt_sim_gz dt_navigation dt_capture_bridge
colcon test-result --verbose
```

- 기대 결과: `349 tests, 0 errors, 0 failures, 0 skipped`.
- 테스트는 ROS 그래프·GPU·네트워크 없이 돌고, 임시 디렉토리 밖에는 쓰지 않습니다.
- `dt_sim_gz` 는 테스트 파일을 추가/삭제하면 다음 빌드에서 자동으로 재구성됩니다(`CONFIGURE_DEPENDS`). `dt_robot_description` 은 `test/test_urdf.py` 하나를 고정 등록합니다.

소스 트리에서 바로 돌릴 수도 있습니다.

```bash
cd /ws/src
python3 -m pytest dt_capture_bridge/test dt_robot_description/test dt_sim_gz/test
```

macOS 의 pixi 환경(`turtlesim/`, xacro·scipy·nav2 없음)에서는 pytest 플러그인 자동 로드를 꺼야 합니다. xacro 가 필요한 테스트는 skip 됩니다(기대: `322 passed, 25 skipped`).

```bash
cd turtlesim
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 pixi run python -m pytest \
  ../ws/src/dt_capture_bridge/test ../ws/src/dt_robot_description/test ../ws/src/dt_sim_gz/test
```

### GPU 가 없을 때 (headless / 소프트웨어 렌더링)

어안 카메라와 LiDAR 는 렌더링 센서라서 GUI 를 꺼도 OpenGL 이 필요합니다. GPU 가 없으면 Mesa 소프트웨어 렌더링을 씁니다.

```bash
export LIBGL_ALWAYS_SOFTWARE=1      # 또는 compose.yaml 의 주석 처리된 줄을 해제
```

이때 시뮬레이션 전체가 느려집니다(센서는 시뮬레이션 시간 기준으로는 10 Hz 그대로). 모든 노드를 `use_sim_time:=true`(기본값)로 두고, 자율 탐색까지 돌릴 때는 어안 카메라 주기를 낮추세요.

```bash
ros2 launch dt_capture_bridge full_pipeline.launch.py headless:=true fisheye_rate:=2
```

Apple Silicon Docker(CPU 10코어) 실측: `fisheye_rate:=10` 은 실시간의 약 0.1 배속, `fisheye_rate:=2` 는 약 0.5 배속입니다.

## 2. Phase 1 — 로봇과 ros2_control

```bash
# 터미널 1
ros2 launch dt_sim_gz sim.launch.py                 # GUI
ros2 launch dt_sim_gz sim.launch.py headless:=true  # GUI 없이
```

| 인자 | 기본값 | 의미 |
|---|---|---|
| `headless` | `false` | Gazebo GUI 를 띄우지 않음 |
| `world`, `world_name` | `indoor_apartment` 월드 | SDF 경로와 월드 이름 |
| `x`, `y`, `yaw` | 스폰 자세 | 로봇 초기 위치 |
| `fisheye_rate` | `10` | 어안 카메라 갱신 주기 [Hz]. GPU 없는 호스트에서는 `2` 권장(아래 "GPU 가 없을 때" 참고) |
| `use_sim_time` | `true` | `/clock` 사용 |

`sim.launch.py` 가 `robot_state_publisher` 를 함께 띄우므로 따로 실행하지 않습니다.

### 확인

```bash
# 터미널 2
ros2 control list_controllers        # joint_state_broadcaster, diff_drive_controller 가 active
ros2 topic hz /joint_states
ros2 topic echo /odom --once
```

키보드 주행. Jazzy 의 `diff_drive_controller` 는 `TwistStamped` 만 받으므로 `stamped:=true` 가 필수입니다.

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
```

**통과 조건:** `/joint_states`, `/odom` 이 발행되고, 전진/회전 키 입력에 Gazebo 의 로봇이 움직이며 `/odom` 값이 변한다.

## 3. Phase 2 — LiDAR, 듀얼 어안, tf2

Phase 1 과 같은 `sim.launch.py` 를 띄운 상태에서 확인합니다.

```bash
ros2 topic hz /scan
ros2 topic hz /fisheye_front/image_raw
ros2 topic hz /fisheye_rear/image_raw
ros2 topic echo /fisheye_front/camera_info --once

ros2 run tf2_tools view_frames       # 현재 디렉토리에 frames PDF 생성
```

`view_frames` 결과를 Section 2.3 트리와 비교합니다. `sim.launch.py` 만 띄운 상태에서는 `odom` 이 루트입니다(`map → odom` 은 Phase 3 의 slam_toolbox 가 발행).

```text
odom → base_footprint → base_link ┬ left_wheel_link / right_wheel_link / caster_wheel_link
                                  ├ lidar_link
                                  ├ imu_link
                                  └ cam_rig_link ┬ fisheye_front_link → fisheye_front_optical_frame
                                                 └ fisheye_rear_link  → fisheye_rear_optical_frame
```

**통과 조건:** TF 트리가 Section 2.3 과 일치하고 `/scan`, 두 `image_raw` 가 수신된다. 전·후면 영상의 동기화는 Phase 4 의 `keyframe_capture_node` 가 키프레임을 저장하는지로 확인합니다(`sync_slop` 기본 0.05 s 안에 짝이 맞아야 저장됨).

## 4. Phase 3 — 자율 탐색 (Stage 1)

```bash
# 터미널 1
ros2 launch dt_sim_gz sim.launch.py headless:=true
# 터미널 2 — 컨트롤러가 active 가 된 뒤에
ros2 launch dt_navigation exploration.launch.py
```

| 인자 | 기본값 | 의미 |
|---|---|---|
| `explore` | `true` | `explore_lite` 실행 여부 |
| `monitor` | `explore` 값 | `exploration_monitor` 실행 여부(`/exploration/complete` 발행). 기본은 `explore` 를 따라감 |
| `finalize_on_complete` | `true` | 완료 시 `/keyframe_capture/finalize` 호출 |
| `use_sim_time` | `true` | |

### 확인

```bash
ros2 topic echo /map --once --no-arr
ros2 topic echo /exploration/complete     # 탐색이 끝나면 data: true (latched)
```

**통과 조건:** 사람 개입 없이 `/map` 이 만들어지고, 모든 방을 돈 뒤 `/exploration/complete` 가 발행된다.

## 5. Phase 4 — 캡처 브릿지와 전체 파이프라인

### 한 번에 실행

```bash
ros2 launch dt_capture_bridge full_pipeline.launch.py headless:=true record_bag:=true
```

| 인자 | 기본값 | 의미 |
|---|---|---|
| `headless` | `false` | `true` 면 Gazebo GUI 와 RViz 를 모두 띄우지 않음 |
| `rviz` | `true` | `headless:=false` 일 때 RViz(`dt_scanner.rviz`) 실행 여부 |
| `world`, `world_name`, `x`, `y`, `yaw` | sim 과 동일 | `sim.launch.py` 로 전달 |
| `fisheye_rate` | `10` | 어안 카메라 갱신 주기 [Hz]. `sim.launch.py` 로 전달. GPU 없는 호스트는 `2` 권장 |
| `explore` | `true` | `false` 면 SLAM + Nav2 만 띄우고 수동 주행 |
| `monitor` | `auto` | `auto` = `explore` 값을 따름. 수동 주행 중 자동 finalize 를 막기 위함 |
| `finalize_on_complete` | `true` | 탐색 완료 시 세션 자동 마감 |
| `session_dir` | `''` | 비우면 `~/dt_sessions/<YYYYmmdd_HHMMSS>` |
| `record_bag` | `false` | MCAP 녹화. 영상 2개로 초당 수십 MB 가 쌓이므로 기본은 꺼 둠 |
| `min_translation_m` / `min_rotation_deg` | `0.3` / `15.0` | 키프레임 기준 |
| `intrinsics_path` | `''` | 비우면 `dt_robot_description/config/fisheye_intrinsics.yaml` |
| `wait_for_controllers` | `true` | diff_drive 스포너가 성공한 뒤에 Nav2/탐색을 시작 |
| `nav_delay` | `0.0` | 위 시점 이후(또는 `wait_for_controllers:=false` 면 시작 후) 추가 지연 [s] |
| `use_sim_time` | `true` | |

시작 순서: 시뮬레이터와 캡처 노드는 즉시 시작하고, Nav2·SLAM·탐색은 `diff_drive_controller` 스포너가 종료 코드 0 으로 끝난 뒤 시작합니다. 스포너가 실패하면 탐색은 시작되지 않고 에러 로그가 남습니다. 캡처 노드는 `map` TF 가 생길 때까지 영상을 버리므로 먼저 떠 있어도 문제가 없습니다.

### 수동 주행으로 캡처

```bash
# 터미널 1
ros2 launch dt_capture_bridge full_pipeline.launch.py explore:=false record_bag:=true
# 터미널 2
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
# 다 돌았으면 세션 마감
ros2 service call /keyframe_capture/finalize std_srvs/srv/Trigger
```

### 캡처만 따로

시뮬레이터와 내비게이션을 이미 띄워 둔 경우입니다.

```bash
ros2 launch dt_capture_bridge capture_bridge.launch.py session_dir:=$HOME/dt_sessions/run1 record_bag:=true
```

추가 인자: `sync_slop`(0.05), `tf_timeout_sec`(1.0), `publish_markers`(true), `bag_extra_topics`, `bag_on_exists`(backup). 세션 디렉토리는 런치에서 한 번만 정해져 캡처 노드와 bag 녹화가 같은 곳을 씁니다.

### 실행 중 확인

```bash
ros2 topic echo /scan_coverage/markers --once --no-arr   # RViz 에서는 MarkerArray 로 표시
ls ~/dt_sessions/<세션>/images | wc -l                    # 0.3 m / 15° 마다 2장씩 증가
tail -n 1 ~/dt_sessions/<세션>/keyframes.jsonl
```

세션 디렉토리 구조:

```text
<session_dir>/session_meta.json      마감 시 최종 기록
<session_dir>/keyframes.jsonl        키프레임당 한 줄 (stamp, T_map_* 자세)
<session_dir>/images/NNNNNN_front.png, NNNNNN_rear.png
<session_dir>/bag_mcap/              record_bag:=true 일 때
```

### 내보내기와 검증 (Stage 2)

```bash
S=~/dt_sessions/<세션>
ros2 run dt_capture_bridge dataset_exporter --session-dir $S --output-dir ~/dt_exports/run1
ros2 run dt_capture_bridge reconstruct_runner --dataset-dir ~/dt_exports/run1 --verify-only
```

- `dataset_exporter`: `--formats colmap,nerfstudio`, `--mode fisheye|pinhole|erp`, `--intrinsics`, `--mcap-bag <bag 디렉토리>`, `--overwrite`. 출력은 `images/`, `colmap/sparse/0/{cameras,images,points3D}.txt`, `transforms.json`, `export_meta.json` 입니다(`erp` 모드는 COLMAP 모델 없음).
- `--mode pinhole` 기본 뷰(화각 90°, yaw/pitch ±45°)는 Gazebo 의 유효 화각(`valid_fov_deg: 176.0`) 때문에 비스듬한 4개 뷰 가장자리 3.6% 가 검게 나옵니다. Nerfstudio 는 `masks/` 로 가려지지만 원본 3DGS(`--backend 3dgs`)는 마스크를 읽지 않으므로, 그 용도로는 `--pinhole-fov 80 --pinhole-yaw 0,35,-35,0,0 --pinhole-pitch 0,0,0,35,-35` 로 내보내십시오(검은 영역 0%, 컨테이너에서 계산으로 확인).
- `reconstruct_runner --verify-only`: 회전행렬 직교성, 전·후면 베이스라인 0.06 m, 상대 회전 180°, COLMAP ↔ transforms 자세·intrinsic 일치, 영상 해상도·단색 여부를 검사합니다. `--report out.json`, `--frustum-ply cams.ply` 로 결과를 남길 수 있습니다.
- 실제 복원은 `--backend {fisheye-gs,nerfstudio,3dgs,open3d-preview}` 로 고르며, 툴이나 GPU 가 없으면 명령과 안내만 출력합니다(`--dry-run` 으로 명령만 볼 수도 있음).

**통과 조건:** 주행 중 0.3 m / 15° 기준으로 키프레임이 저장되고, `/scan_coverage/markers` 가 표시되고, MCAP 이 녹화되며, 종료 후 `dataset_exporter` → `reconstruct_runner --verify-only` 가 전 항목 PASS.

## 6. 통과 조건 요약

| Phase | 실행 | 확인 |
|---|---|---|
| 1 | `sim.launch.py` | `ros2 control list_controllers`, `/joint_states`, teleop(`stamped:=true`) 후 `/odom` 변화 |
| 2 | `sim.launch.py` | `view_frames` = Section 2.3, `/scan`·`/fisheye_*/image_raw` 수신 |
| 3 | `sim.launch.py` + `exploration.launch.py` | `/map`, `/exploration/complete` = true |
| 4 | `full_pipeline.launch.py record_bag:=true` | 키프레임·마커·`bag_mcap/`, `reconstruct_runner --verify-only` PASS |

## 7. 문제 해결

| 증상 | 원인과 조치 |
|---|---|
| 로봇이 teleop 에 반응하지 않음 | `-p stamped:=true` 누락. `/cmd_vel` 은 `geometry_msgs/msg/TwistStamped` 여야 함 |
| 영상 토픽이 안 나오거나 Gazebo 가 렌더링 오류로 종료 | GPU 없음 → `export LIBGL_ALWAYS_SOFTWARE=1` |
| 센서가 2 Hz 정도로 느림 | 소프트웨어 렌더링의 정상 동작. sim time 기준으로는 정상 |
| 키프레임이 하나도 저장되지 않음 | `map` TF 없음(SLAM 미기동) 또는 로봇이 0.3 m / 15° 이상 움직이지 않음. 캡처 노드 로그의 TF drop 경고 확인 |
| 수동 주행 중 세션이 저절로 마감됨 | `monitor:=true` 를 직접 준 경우입니다. `exploration_monitor` 는 정지 상태가 이어지면 완료로 판정하므로 수동 주행에서는 `monitor` 를 켜지 마세요(기본값은 `explore` 를 따라가므로 `explore:=false` 면 꺼집니다) |
| 새 테스트가 `colcon test` 에 안 잡힘 | `dt_robot_description` 은 `CMakeLists.txt` 에 테스트를 직접 등록해야 합니다. 그래도 안 잡히면 `colcon build --cmake-force-configure` |
| pixi 에서 pytest 가 시작하자마자 실패 | `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` 지정 |
| 디스크가 빨리 참 | `record_bag:=true` 는 초당 수십 MB. 필요할 때만 켜고 `session_dir` 을 여유 있는 곳으로 지정 |
| `dataset_exporter --mcap-bag` 가 import 오류 | `rosbag2_py` 필요 → ROS 2 Jazzy 를 source 한 셸에서 실행 |

## 8. 알려진 한계

- **어안 영상의 실제 화각은 180° 입니다(계약은 200°).** Gazebo Harmonic(gz-rendering8 ogre2)의 `wideanglecamera` 는 `<cutoff_angle>` 을 무시하고 광축에서 90° 를 넘는 영역을 검게 칠합니다(컨테이너 실측: 영상 원 반지름 461 px). 초점거리(`fx` = 293.354)는 실측과 1 px 이내로 일치하므로 투영식은 그대로 두고, `fisheye_intrinsics.yaml` 의 `valid_fov_deg: 176.0` 으로 마스크와 ERP 블렌딩의 유효 영역만 제한합니다. 그 결과 전·후면 영상이 겹치지 않아 ERP 에는 좌우 ±90° 방향에 검은 이음 띠가 남습니다.
- **GPU 없는 호스트에서는 `fisheye_rate:=2` 를 쓰세요.** 소프트웨어 렌더링으로 듀얼 어안을 10 Hz 로 돌리면 시뮬레이션이 실시간의 0.1 배 수준으로 느려지고(Apple Silicon Docker 실측), SLAM 지도가 어긋나 탐색이 끝나지 않았습니다. `fisheye_rate:=2` 에서는 약 0.5 배속으로 방 3개 탐색이 끝났습니다.
- **탐색 완료는 대개 "정체 감지"로 판정됩니다.** `explore_lite` 가 로봇 바로 옆(목표 허용 오차 안)의 프론티어를 계속 다시 보내는 상태에 빠지면 `/explore/status` 의 완료 보고가 오지 않습니다. `exploration_monitor` 는 로봇이 60 s(시뮬레이션 시간) 동안 멈춰 있고 지도 면적이 0.5 m² 이상 늘지 않으면 완료로 판정합니다(`stall_timeout_sec`, `stall_min_growth_m2`). 가구 뒤 그림자 영역은 미탐색으로 남을 수 있습니다.
- **영상 구독은 RELIABLE 이 기본입니다.** 3 MB 영상을 BEST_EFFORT 로 구독하면 같은 컨테이너 안에서도 대부분 유실됩니다(실측 14/42 장 수신). 필요하면 `image_qos:=sensor_data` 로 바꿀 수 있습니다.

- **Ctrl-C 종료 시 마감 동작.** `keyframe_capture_node` 는 종료 시 쓰기 큐를 모두 비우고 `session_meta.json` 을 마감합니다. `ros2 launch` 를 Ctrl-C 로 끝내면 SIGINT 가 두 번 전달되지만 마감 중에는 무시하므로 키프레임이 유실되지 않습니다(테스트 `test_second_sigint_during_finalize_does_not_lose_keyframes`). 다만 launch 가 일정 시간 뒤 SIGKILL 로 강제 종료할 수 있으니, 큐가 길 때는 먼저 `ros2 service call /keyframe_capture/finalize std_srvs/srv/Trigger` 로 마감한 뒤 끝내는 편이 안전합니다.
- **어안 `Image.header.frame_id` 가 광학 프레임이 아닙니다.** 브릿지된 영상의 frame_id 는 `dt_robot/base_footprint/fisheye_front`(`rear`) 이고, `camera_info` 만 `*_optical_frame` 을 가집니다. 캡처 노드는 메시지의 frame_id 가 아니라 파라미터로 지정한 광학 프레임 이름으로 TF 를 조회하므로 저장되는 자세에는 영향이 없습니다.
- **`camera_info` 의 K 는 쓰지 않습니다.** 어안 intrinsic 의 기준은 `dt_robot_description/config/fisheye_intrinsics.yaml` 입니다.
- **`--mcap-bag` 재조회는 사후 루프 클로저를 반영하지 않습니다.** bag 의 `/tf` 에는 녹화 당시의 `map → odom` 추정만 들어 있습니다.
- `/cmd_vel`, `/odom` 리맵은 URDF 의 `<ros><remapping>` 이 아니라 `sim.launch.py` 의 컨트롤러 스포너 인자로 전달됩니다.
- 실제 3D 복원 백엔드(3DGS 등)는 GPU 와 외부 툴이 필요하며 이 컨테이너에서는 검증(`--verify-only`)까지만 수행합니다.
