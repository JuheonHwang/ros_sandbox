# DT Scanner — Stage 1 코드 리뷰 (Wave 3)

- 리뷰어: Claude Fable (1차 리뷰), 대상: Sonnet / Opus / Fable 이 작성한 `ws/src/dt_*` 4개 패키지, `Dockerfile.dt`, `compose.yaml`, `docs/dt_scanner/RUNBOOK.md`
- 기준: [IMPLEMENTATION_PLAN.md](../../IMPLEMENTATION_PLAN.md) Section 2(계약), Section 4(체크리스트), Section 5(완료 기준)
- 검증 환경: Docker Desktop(Apple Silicon, CPU 10코어 / 12 GB, **GPU 없음 → Mesa 소프트웨어 렌더링, headless**), `dt` 이미지(Jazzy + Gazebo Harmonic)
- 작성일: 2026-12-13

## 1. 결론

**BLOCKER 1건, MAJOR 5건을 찾아 모두 수정(또는 완화)했고, 빌드와 전체 테스트가 통과한 상태로 최종 리뷰에 넘깁니다.**
다만 아래 세 가지는 계획서의 가정과 실제가 달라 **최종 리뷰에서 판단이 필요**합니다.

1. Gazebo 어안 영상의 실제 화각이 180° 입니다(계약 200°). 코드로 완화했지만 계약(Section 2.4) 수정 여부는 결정이 필요합니다. → [O-1](#o-1)
2. 자율 탐색의 완료 판정이 `explore_lite` 의 완료 보고가 아니라 "정체 감지"로 이루어집니다. → [O-2](#o-2)
3. GUI(RViz/Gazebo 창), GPU 복원 백엔드, 계약 기본값(`fisheye_rate:=10`)에서의 자율 탐색 완주는 이 환경에서 검증하지 못했습니다. → [5장](#5-검증하지-못한-것)

## 2. 체크리스트 결과 (Section 4, Stage 1)

| # | 항목 | 결과 | 근거 |
| :- | :--- | :--- | :--- |
| 1 | 계약 정합성 (토픽·프레임·intrinsic) | **조건부 통과** | 토픽·타입·TF 트리·로봇 치수는 계약과 일치(테스트 + 실행 확인). 편차 2건: 어안 유효 화각([O-1](#o-1)), 어안 `Image.header.frame_id`([O-3](#o-3)) |
| 2 | Jazzy 호환성 (`TwistStamped` 전 구간) | **통과** | 실행 확인: `/cmd_vel` 타입 `geometry_msgs/msg/TwistStamped`, Nav2 → `diff_drive_controller` 로 실제 주행. `enable_stamped_cmd_vel: true` 5개 노드(테스트) |
| 3 | 시간 동기화 (`use_sim_time`, `/clock`) | **통과** | `/clock` 브릿지 확인, 모든 런치가 `use_sim_time` 전달(테스트), bag 도 sim time 으로 녹화 |
| 4 | 리소스/안정성 (`keyframe_capture_node`) | **통과 (수정 후)** | 비동기 쓰기·TF 논블로킹 대기·멱등 finalize 확인. 수정 2건: [F-2](#f-2), [F-3](#f-3) |
| 5 | 빌드 & 테스트 | **통과** | 컨테이너 `colcon build` 4개 패키지 성공, `colcon test` **350 tests, 0 errors, 0 failures, 0 skipped**. macOS pixi 환경 323 passed, 25 skipped(xacro·scipy 없음) |
| 6 | 기존 저장소 무결성 | **통과** | `git status`: 변경된 기존 파일은 `compose.yaml` 하나(18줄 추가, `ros` 서비스 무변경). `docker compose config --services` 기본값은 `ros` 만 |

## 3. 완료 기준 (Section 5) 실행 결과

모두 headless 컨테이너에서 실제로 실행한 결과입니다.

| Phase | 결과 | 관찰 |
| :--- | :--- | :--- |
| 1. 로봇 & `ros2_control` | **통과** | 두 컨트롤러 `active`. `/cmd_vel`(TwistStamped) 발행 시 `/odom` 이 0.28 m 전진 + 회전으로 변함. `/joint_states` 발행 |
| 2. LiDAR + 듀얼 어안 & tf2 | **통과 (편차 있음)** | `/scan`(`lidar_link`), `/imu`, 어안 영상·`camera_info` 수신, 센서 주기는 sim time 기준 10 Hz. `odom → fisheye_rear_optical_frame` TF 조회 성공. 편차: [O-1](#o-1), [O-3](#o-3). `view_frames` 는 실행하지 않고 테스트(`test_urdf.py`)와 TF 조회로 대신함 |
| 3. 자율 탐색 | **조건부 통과** | `full_pipeline.launch.py headless:=true fisheye_rate:=2` 로 사람 개입 없이 복도 + 방 3개를 지도화(68.6 m²)하고 `/exploration/complete = true` 발행. 단, 완료는 정체 감지로 판정됨([O-2](#o-2)) |
| 4. Bridge & Stage 2 | **통과** | 키프레임 117개 저장, 탐색 완료 시 세션 자동 마감, MCAP 9개 토픽 녹화(278.8 s, 123,275 메시지). `dataset_exporter` fisheye(`--mcap-bag` 포함) / pinhole / erp → `reconstruct_runner --verify-only` 세 모드 모두 **PASS (FAIL 0, WARN 0)**. `/scan_coverage/markers` 의 RViz 표시는 미확인 |

실측으로 확인한 기하:

- 전·후면 광학축 상대 각도 180.000°, 베이스라인 0.0600 m (117쌍 전부)
- 전면 영상에서 섀시 앞 모서리 위치: 실측 반지름 280.5 px, `fx = 293.354` 예측 279.5 px → 초점거리와 영상 방향(아래 = +Y) 일치
- 별도 월드에서 좌우 방향 확인: 카메라 오른쪽 68° / 79° 에 둔 기둥이 예측 픽셀(861 / 915)에 나타남 → +u = 오른쪽

## 4. 발견 사항

심각도: **BLOCKER**(동작 불가) / **MAJOR**(결과가 틀리거나 유실) / **MINOR**.

### 4.1 수정한 것

| ID | 심각도 | 담당 | 문제 | 조치 |
| :- | :--- | :--- | :--- | :--- |
| <a id="f-1"></a>F-1 | BLOCKER | Sonnet | **컨트롤러가 하나도 로드되지 않음** (`/odom`, `/joint_states` 없음). Jazzy `controller_manager` 는 자신의 인자를 컨트롤러 노드로 복사할 때 `robot_description` 문자열이 든 인자를 걸러내는데, 파라미터 파일 경로 `.../dt_robot_description/config/controllers.yaml` 이 여기에 걸려 `--params-file` 의 값만 사라짐 | controller_manager 용 파라미터를 `dt_sim_gz/config/controller_manager.yaml` 로 분리. 컨트롤러별 파라미터와 `/cmd_vel`·`/odom` 리맵은 `sim.launch.py` 의 spawner 인자(`--param-file`, `--controller-ros-args`)로 전달. Gazebo 플러그인 블록은 `controller_manager_yaml` xacro 인자가 있을 때만 생성 |
| <a id="f-2"></a>F-2 | MAJOR | Opus | **어안 영상 대부분 유실.** `keyframe_capture_node` 가 3 MB 영상을 BEST_EFFORT 로 구독. 실제 브릿지 상대로 측정: BEST_EFFORT 14/42 장, RELIABLE 51/51 장 수신. 두 카메라가 모두 와야 하므로 키프레임 사이 회전이 80° 이상 벌어짐 | 기본값을 `image_qos:=reliable`(KEEP_LAST 5)로 변경. 수정 후 키프레임 간격이 0.30~0.45 m 로 정상화 |
| <a id="f-3"></a>F-3 | MAJOR | Opus | **Ctrl-C 두 번이면 키프레임 유실.** finalize 중 두 번째 SIGINT 가 `queue.join()` 을 끊음(`ros2 launch` + Ctrl-C 의 정상 경로). 재현 테스트에서 3개 중 0개 저장 | `main()` 에서 finalize 전에 SIGINT/SIGTERM 무시, `destroy_node()` 예외 보호. xfail 이던 테스트를 일반 테스트로 전환(통과) |
| <a id="f-4"></a>F-4 | MAJOR | Opus | **수동 주행 중 세션이 저절로 마감됨.** `exploration.launch.py` 의 `monitor` 기본값이 `explore:=false` 여도 `true` | `monitor` 기본값이 `explore` 를 따르도록 변경 |
| <a id="f-5"></a>F-5 | MAJOR | Opus | **탐색이 끝나지 않음.** `explore_lite` 가 로봇 옆 프론티어를 계속 재전송(목표가 즉시 성공, 1,300회 이상)해 "목표 없음 20 s" 조건이 영원히 성립하지 않음 | `exploration_monitor` 에 정체 기준 추가: 로봇 정지 + 지도 면적 증가 0.5 m² 미만이 60 s(sim) 지속되면 완료. 완료 시 `/explore/resume` 에 `false` 발행. 근본 원인은 미해결([O-2](#o-2)) |
| <a id="f-6"></a>F-6 | MAJOR | Sonnet / Opus | **어안 유효 영역 불일치.** 실제 영상 원은 반지름 461 px(180°)인데 마스크와 ERP 블렌딩은 512 px(200°)로 가정 → 검은 테두리가 유효 화소로 취급됨 | `FisheyeIntrinsics.valid_fov_deg`(선택 항목) 추가, YAML 에 `176.0` 기록. 투영식은 불변, 유효 영역만 제한. 상세는 [O-1](#o-1) |
| F-7 | MINOR | Sonnet | `controllers.yaml` 의 `use_stamped_vel` 은 Jazzy 에 없는 파라미터 | 삭제 |
| F-8 | MINOR | Sonnet | 테스트 파일을 추가해도 `--cmake-force-configure` 없이는 `colcon test` 에 등록되지 않음 | `dt_robot_description` 은 고정 등록, `dt_sim_gz` 는 `CONFIGURE_DEPENDS` |
| F-9 | MINOR | Sonnet | `dt_capture_bridge/package.xml` 에 `full_pipeline` 이 쓰는 패키지 의존성 누락 | `dt_robot_description`, `dt_sim_gz`, `dt_navigation`, `rviz2` 추가 |
| F-10 | MINOR | (추가) | GPU 없는 호스트에서 듀얼 어안 10 Hz 렌더링이 시뮬레이션을 실시간의 약 0.1 배로 늦춤 | `fisheye_rate` 런치 인자 추가(기본 10, 계약 유지). `2` 에서 약 0.5 배속 |

### 4.2 남은 것 (최종 리뷰 판단 필요)

<a id="o-1"></a>**O-1 [MAJOR, 계약 편차] 어안 화각이 180° 로 제한됨**

- 사실: Gazebo Harmonic(gz-rendering8, ogre2)의 `wideanglecamera` 는 `<cutoff_angle>` 을 무시합니다. `cutoff_angle` 을 1.745 / 1.2 로, 렌즈 타입을 `equidistant` / `custom` 으로 바꿔도 영상 원은 항상 반지름 461 px(광축에서 90°)였습니다(88~90° 는 페이드 구간).
- 영향: 전·후면 영상이 겹치지 않습니다. ERP 스티칭 결과에 좌우 ±90° 방향으로 검은 이음 띠가 남고, 카메라 바로 옆 방향은 어느 영상에도 없습니다. `fx`, `cx` 는 계약 값이 맞습니다.
- 현재 상태: `valid_fov_deg: 176.0` 으로 유효 영역만 제한했습니다. Section 2.4 의 `fov_deg: 200.0` 과 URDF 의 `<cutoff_angle>` 은 그대로 뒀습니다.
- 결정할 것: Section 2.4 를 "명목 200°, 유효 180°"로 고칠지, 카메라를 3대 이상으로 늘리거나 바깥쪽으로 기울여 겹침을 확보할지.
- 한계: 소프트웨어 렌더링(Mesa)에서만 확인했습니다. GPU 렌더링에서 같은지는 미확인입니다.

<a id="o-2"></a>**O-2 [MAJOR, 부분 해결] 탐색 완료가 정체 감지에 의존**

- `explore_lite` 의 `exploration_complete` 보고는 두 번의 실행에서 한 번도 오지 않았습니다. 완료는 [F-5](#f-5) 의 정체 기준으로 판정됐습니다.
- 추정 원인: Nav2 목표 허용 오차(`xy_goal_tolerance: 0.30`)가 프론티어까지 거리보다 커서 목표가 즉시 성공하고, `explore_lite` 는 같은 프론티어를 다시 고릅니다. 확인하지는 않았습니다.
- 영향: 가구 뒤 그림자 영역은 미탐색으로 남습니다(지도 68.6 m², 실내 약 80 m²). 정체 판정까지 60 s(sim)를 더 기다립니다.
- 정체 기준에는 단위 테스트가 없습니다(실제 실행으로만 확인).

<a id="o-3"></a>**O-3 [MINOR, 계약 편차] 어안 `Image.header.frame_id`**

- 실제 값은 `dt_robot/base_footprint/fisheye_front`(`rear`)입니다. `<gz_frame_id>`, `<optical_frame_id>` 모두 영상에는 적용되지 않았습니다(`camera_info` 는 계약대로 `fisheye_*_optical_frame`).
- 영향 없음: `keyframe_capture_node` 는 메시지 헤더가 아니라 파라미터의 프레임 이름으로 TF 를 조회합니다(테스트 있음). bag 의 영상을 헤더 frame_id 로 TF 조회하는 외부 도구는 실패합니다.

**O-4 [MINOR] 그 밖의 관찰**

- `diff_drive_controller` 가 "0.5 s 넘게 오래된 메시지 무시" 경고를 냅니다. `velocity_smoother` 가 마지막 명령을 원래 타임스탬프로 재발행하기 때문으로 보이며 주행에는 영향이 없었습니다.
- 탐색 중 `planner_server` 가 `worldToMap failed` 오류를 다수 출력합니다(코스트맵 밖 프론티어). 동작에는 영향이 없었습니다.
- `record_bag` 기본값이 `false` 입니다(디스크 사용량: 2 Hz 로 278 s 녹화에 3.5 GB). Phase 4 완료 기준을 재현하려면 `record_bag:=true` 가 필요합니다.
- `dt_navigation/package.xml` 은 `explore_lite` 의존성을 선언하지 않습니다(rosdep 키 없음, 주석으로 설명됨).
- `marker_visualizer` 는 키프레임마다 구 마커 하나가 아니라 `SPHERE_LIST` 하나를 쓰고, `clear()` 직후 `DELETEALL` 을 한 번 보냅니다(계획서 "모든 마커 ADD" 와 다름, 의도된 선택).
- Section 2.4 의 `fx: 293.354396` 은 정확한 값(293.3543911)과 4.9e-6 px 다릅니다.
- `camera_info` 의 K 는 핀홀 기본값이라 쓸 수 없습니다(계획서가 예상한 대로 YAML 이 기준).

## 5. 검증하지 못한 것

| 항목 | 이유 |
| :--- | :--- |
| `fisheye_rate:=10`(계약 기본값)에서 자율 탐색 완주 | 이 호스트에서는 약 0.1 배속. 10 Hz 로 돌린 첫 실행은 SLAM 지도가 어긋나 완주하지 못했는데, 그 실행에는 F-2(영상 유실)도 섞여 있어 원인을 분리하지 못함 |
| RViz / Gazebo GUI, `/scan_coverage/markers` 표시, `dt_scanner.rviz` | macOS Docker 에 GPU·디스플레이 없음. 마커는 단위 테스트로만 확인 |
| `ros2 launch` 를 Ctrl-C 로 끝냈을 때 전체 파이프라인의 정리 | 백그라운드 실행 방식 때문에 launch 에 SIGINT 가 전달되지 않았음. 확인된 것: `bag_recorder` 에 종료 신호를 주면 10 s 안에 MCAP 이 닫힘, `capture_bridge.launch.py` 단독 SIGINT 종료(Wave 2), 노드의 이중 SIGINT 테스트 |
| GPU 복원 백엔드(nerfstudio, 3DGS, Fisheye-GS) 실제 학습 | GPU·외부 도구 없음. 러너는 실행 명령 안내까지만 확인 |
| `teleop_twist_keyboard` 키보드 주행 | 대화형 터미널 필요. `ros2 topic pub` 의 TwistStamped 로 대신함 |
| 루프 클로저 이후 포즈 재조회의 효과 | `--mcap-bag` 재조회는 동작하지만(117개 갱신, 변화 0) bag 의 `/tf` 는 녹화 당시 추정이라 사후 최적화가 반영되지 않음 |

## 6. 리뷰 중 변경한 파일

- `dt_robot_description`: `urdf/ros2_control.xacro`, `urdf/sensors.xacro`, `config/controllers.yaml`, `config/fisheye_intrinsics.yaml`, `launch/robot_description.launch.py`, `CMakeLists.txt`, `test/test_urdf.py`
- `dt_sim_gz`: `config/controller_manager.yaml`(신규), `launch/sim.launch.py`, `CMakeLists.txt`, `test/test_sim_config.py`
- `dt_navigation`: `launch/exploration.launch.py`, `scripts/exploration_monitor.py`
- `dt_capture_bridge`: `dt_capture_bridge/keyframe_capture_node.py`, `dt_capture_bridge/fisheye_geometry.py`, `launch/full_pipeline.launch.py`, `package.xml`, `test/test_keyframe_capture_node.py`, `test/test_fisheye_geometry.py`, `test/test_dataset_exporter.py`
- `docs/dt_scanner/RUNBOOK.md`

파일 소유권 원칙과 달리 Sonnet·Opus 소유 파일을 리뷰어가 직접 고쳤습니다. 각 수정의 이유는 해당 파일의 주석과 위 표에 있습니다.

## 7. 재현 방법

```bash
docker compose --profile dt up -d --build dt
docker compose exec dt bash
# 컨테이너 안
cd /ws && colcon build --packages-select dt_robot_description dt_sim_gz dt_navigation dt_capture_bridge
source install/setup.bash
colcon test --packages-select dt_robot_description dt_sim_gz dt_navigation dt_capture_bridge
colcon test-result            # 350 tests, 0 errors, 0 failures, 0 skipped

export LIBGL_ALWAYS_SOFTWARE=1
ros2 launch dt_capture_bridge full_pipeline.launch.py headless:=true fisheye_rate:=2 \
    record_bag:=true session_dir:=/root/sessions/s2
# /exploration/complete 발행과 세션 마감 로그를 확인한 뒤 종료
ros2 run dt_capture_bridge dataset_exporter --session-dir /root/sessions/s2 \
    --output-dir /root/exports/fisheye --mcap-bag /root/sessions/s2/bag_mcap
ros2 run dt_capture_bridge reconstruct_runner --dataset-dir /root/exports/fisheye --verify-only
```

자세한 절차는 [RUNBOOK.md](./RUNBOOK.md)를 보세요.
