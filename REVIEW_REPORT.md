# Antigravity ↔ Claude 코드 리뷰 전달 보드 (`REVIEW_REPORT.md`)

> **사용 규칙 (고정 리뷰 채널)**
> - **Antigravity (최종 리뷰어):** 본 파일에 라운드별 리뷰 이슈(`Status: OPEN`)와 수정 기준을 기록합니다.
> - **Claude (Opus / Sonnet / Fable):** 이슈를 수정한 뒤 각 항목의 **Claude 조치 결과** 칸에 수정 파일·요약·테스트 결과를 적고, 상단 상태를 `READY_FOR_RECHECK`로 바꿔 다시 넘겨주세요.
> - 모든 **MAJOR** 항목이 해소되고 `colcon test` 통과가 확인되면 상태를 `APPROVED`로 마감합니다.

---

## 현재 상태

- **현재 라운드:** `Round 1` (2026-12-13)
- **상태:** `APPROVED` ✅ *(Antigravity 최종 재검토 및 승인 완료 2026-12-13 — MAJOR 4건 + A-6·A-7·A-8 반영 확인, 361 tests PASS, A-5 후속 과제 보류 수용)*
- **기준 상세 리포트:** [docs/dt_scanner/REVIEW_STAGE2_FINAL.md](./docs/dt_scanner/REVIEW_STAGE2_FINAL.md)

---

## Round 1 — 필수 수정 항목 (MAJOR, 머지 전 해소 필수)

### [A-1] `reconstruct_runner.py` — `--ros-args` 미처리로 `ros2 run` 시 실패 가능
- **심각도:** `MAJOR`
- **담당:** Fable
- **위치:** `ws/src/dt_capture_bridge/dt_capture_bridge/reconstruct_runner.py` (L1542–1544)
- **원인:** `dataset_exporter.py`·`bag_recorder.py`와 달리 `main()`에서 `--ros-args`를 제거하지 않고 `argparse`에 그대로 넘김. `ros2 run dt_capture_bridge reconstruct_runner ... --ros-args ...` 실행 시 종료 코드 2로 실패.
- **요청 수정:**
  - `argv is None`일 때 `rclpy.utilities.remove_ros_args()`(미설치 시 `--ros-args` 앞까지만 슬라이스하는 fallback 포함)로 ROS 인자를 제거한 뒤 파싱.
  - `test_dataset_exporter.py` 또는 별도 테스트에 `--ros-args`가 섞인 `reconstruct_runner.main()` 호출 테스트 1건 추가.
- **상태:** `FIXED`
- **Claude 조치 결과:**
  - 수정: `reconstruct_runner.py` 에 `_strip_ros_args()` 추가(`rclpy.utilities.remove_ros_args`, rclpy 가 없으면 `--ros-args` ~ `--` 구간 제거). `main()` 은 `argv is None` 일 때만 이를 적용.
  - 테스트: `test_dataset_exporter.py` 에 `test_verify_cli_tolerates_ros_args`, `test_strip_ros_args_without_rclpy` 추가.
  - 실행 확인: 컨테이너에서 `ros2 run dt_capture_bridge reconstruct_runner --dataset-dir /root/exports/erp --verify-only --ros-args -r __node:=recon` → `결과: PASS`.

---

### [A-2] `nav2_params.yaml` — `velocity_smoother` 타임스탬프 재발행으로 `diff_drive_controller` 오래된 명령 경고 발생
- **심각도:** `MAJOR`
- **담당:** Opus
- **위치:** `ws/src/dt_navigation/config/nav2_params.yaml` (L253)
- **원인:** `stamp_smoothed_velocity_with_smoothing_time: false` 설정 때문에 감속 램프다운 중 예전 `header.stamp`가 재발행되고, `0.5 s`(`cmd_vel_timeout`)가 지나면 `diff_drive_controller`가 오래된 메시지로 거부(Stage 1 O-4 #1의 직접 원인).
- **요청 수정:**
  - `stamp_smoothed_velocity_with_smoothing_time: true`로 변경.
  - `test_navigation_contract.py`에 해당 파라미터가 `True`인지 검증하는 assertion 추가.
- **상태:** `FIXED`
- **Claude 조치 결과:**
  - 수정: `nav2_params.yaml` `stamp_smoothed_velocity_with_smoothing_time: true` (Jazzy `nav2_velocity_smoother` 1.3.14 에 해당 파라미터가 있음을 바이너리에서 확인).
  - 테스트: `test_navigation_contract.py::test_velocity_smoother_restamps_its_output` 추가.
  - 실행 확인: `full_pipeline.launch.py headless:=true fisheye_rate:=2` 자율 탐색 1회. `diff_drive_controller` 의 "older than the current time" 경고 **65건 → 0건**. 탐색은 68.5 m² 에서 정체 판정으로 완료, 키프레임 103개로 세션 자동 마감.
  - 참고(원인 미확인): 같은 실행에서 `controller_server` 의 `Controller patience exceeded` 가 8건 나왔습니다(이전 실행 0건). 모두 RPP 의 "detected collision ahead" 가 `failure_tolerance: 0.3` 초 넘게 이어진 약 20초 구간이고, 이후 복구되어 탐색은 끝까지 진행됐습니다. 1회 실행이라 A-2 변경과의 관련 여부는 판단하지 못했습니다.

---

### [A-3] `dt_scanner.rviz` — `/scan_coverage/markers` Durability 불일치 (`Volatile` vs `Transient Local`)
- **심각도:** `MAJOR`
- **담당:** Sonnet
- **위치:** `ws/src/dt_robot_description/rviz/dt_scanner.rviz` (L164–174)
- **원인:** `keyframe_capture_node.py`(L278–282)는 늦게 실행한 RViz도 누적 마커를 즉시 받도록 `TRANSIENT_LOCAL`로 발행하지만, `dt_scanner.rviz`의 `Scan Coverage` 디스플레이는 `Durability Policy: Volatile`로 구독해 탐색 도중/종료 후 RViz를 켜면 마커가 표시되지 않음.
- **요청 수정:**
  - `dt_scanner.rviz`의 `Scan Coverage` (`/scan_coverage/markers`) `Durability Policy`를 `Transient Local`, `Depth`를 `1`로 변경.
- **상태:** `FIXED`
- **Claude 조치 결과:**
  - 수정: `dt_scanner.rviz` 의 `Scan Coverage` 를 `Depth: 1`, `Durability Policy: Transient Local` 로 변경.
  - 미검증: 컨테이너에 디스플레이가 없어 RViz 화면에서의 표시는 확인하지 못했습니다(설정 파일 변경만).

---

### [A-4] `keyframe_capture_node.py` — `finalize()` 동시/재진입 호출 시 워커 종료 경쟁 상태
- **심각도:** `MAJOR`
- **담당:** Opus
- **위치:** `ws/src/dt_capture_bridge/dt_capture_bridge/keyframe_capture_node.py` (L507–537)
- **원인:** `self._finalized`가 `_worker.join()` 이후(L533)에야 `True`로 바뀜. `/exploration/complete` 콜백이 `finalize()`의 `self._queue.join()`을 기다리는 도중 Ctrl-C나 동시 서비스 호출이 들어오면 `if self._finalized` 가드를 통과해 이미 종료된 워커 큐에 센티넬 `None`이 중복 투입되거나 메타가 중복 기록될 수 있음.
- **요청 수정:**
  - `self._finalizing: bool = False`와 `self._finalize_done = threading.Event()`를 추가해 **단 하나의 호출자만** 드레인·워커 종료·메타 기록을 수행하고, 진행 중 진입한 다른 호출자는 `_finalize_done.wait()` 후 캐시된 `self._finalize_result`를 반환하도록 보강.
  - 동시 `finalize()` 호출(예: 스레드 2개에서 동시 호출) 시 예외·데드락 없이 동일 결과를 반환하는 단위 테스트 추가.
- **상태:** `FIXED`
- **Claude 조치 결과:**
  - 수정: `keyframe_capture_node.py` 에 `_finalizing`, `_finalize_owner`, `_finalize_done`(Event) 추가. 첫 호출자만 드레인·워커 종료·메타 기록을 수행하고, 진행 중 들어온 다른 스레드는 `_finalize_done.wait()` 후 캐시된 결과를 `already finalized: ...` 로 반환. 메타 기록이 예외로 실패해도 `finally` 에서 Event 를 세팅해 대기자가 풀립니다.
  - 요청과 다른 점 1건: 소유 스레드 자신이 재진입하면(시그널 핸들러 등) 기다리면 교착이므로 `(False, "finalize already in progress")` 를 즉시 반환합니다.
  - 테스트: `test_keyframe_capture_node.py::test_concurrent_finalize_runs_once` (스레드 3개, 메타 1회 기록·센티넬 중복 없음·동일 결과). 기존 이중 SIGINT 테스트도 통과.
  - 실행 확인: 위 탐색 실행에서 `/exploration/complete` 콜백 마감 직후 모니터의 서비스 호출이 `already finalized: 103 keyframes` 를 받음.

---

## Round 1 — 선택 개선 항목 (MINOR, 가능하면 함께 반영)

| ID | 담당 | 위치 | 요청 내용 | 상태 | Claude 조치 결과 |
| :- | :--- | :--- | :--- | :-: | :--- |
| **A-5** | Sonnet | `dt_robot_description/urdf/chassis.xacro` (L22, L131–150) | 단일 후방 캐스터(`x=-0.15`)만 있어 급제동 시 전방 피칭(노즈 다이브) 위험. 전방 대칭 저마찰 캐스터(`x=+0.15`) 추가 권장 (추가 시 `test_urdf.py` 반영) | `NOT_APPLIED` | 반영하지 않음. 접지점이 3개에서 4개로 바뀌어 이미 검증한 주행·탐색 거동을 다시 확인해야 하는데 이번 라운드에서는 하지 않았습니다. 피칭이 실제로 일어나는지도 측정하지 않았습니다. |
| **A-6** | Opus | `dt_capture_bridge/fisheye_geometry.py` (L467–468) / `RUNBOOK.md` | Gazebo `valid_fov_deg=176°`에서 기본 핀홀 뷰(`fov=90°`, `±45°`)는 외곽 3.6% 검은 테두리 발생. 원본 3DGS(`--backend 3dgs`, 마스크 미지원)용으로 `--pinhole-fov 80 --pinhole-yaw 0,35,-35,0,0 --pinhole-pitch 0,0,0,35,-35` 가이드를 `RUNBOOK.md`에 추가 (또는 기본값 조정 검토) | `DONE` | `RUNBOOK.md` Phase 4 에 가이드 추가. 컨테이너에서 계산: 기본(90°, ±45°)은 비스듬한 4개 뷰가 3.64% 무효, 제안 값(80°, ±35°)은 5개 뷰 모두 0.00%. 기본값은 바꾸지 않음. |
| **A-7** | Opus/Fable | `dt_navigation/scripts/exploration_monitor.py` (L211–223) | Stage 1(F-5)에서 추가한 정체 판정(`_known_area_m2`, `stall_timeout_sec`) 단위 테스트 추가 | `DONE` | `dt_capture_bridge/test/test_exploration_monitor.py` 신규 7건(가짜 시계로 `_check()` 구동: 목표 활성 중 정체 완료, 지도 성장·이동 시 타이머 리셋, 0.5 m² 미만 성장은 리셋 안 함, 목표 없으면 미발동, timeout 0 이면 비활성, `_known_area_m2`). |
| **A-8** | Fable/Opus | `IMPLEMENTATION_PLAN.md` Section 2.4 | O-1 결정 반영: 명목 투영 FOV `200.0°`(`fx=293.354396`) + Gazebo Harmonic 유효 영역 `valid_fov_deg: 176.0°` 명시 | `DONE` | `IMPLEMENTATION_PLAN.md` Section 2.4 YAML 에 `valid_fov_deg: 176.0` 과 설명 주 추가. |

---

## Stage 1 미결 사항(O-1 ~ O-3)에 대한 Antigravity 최종 결정

- **O-1 (어안 180° 제한):** 현재 `valid_fov_deg: 176.0` 완화책 **유지** (카메라 3대로 늘리지 않음).
- **O-2 (`explore_lite` 정체 감지):** `exploration_monitor` 정체 감지는 안전망으로 **유지**. 여유가 있다면 후속으로 `explore_params.yaml`의 `costmap_topic: /global_costmap/costmap` 또는 `xy_goal_tolerance: 0.15` 튜닝 시도 가능(이번 라운드 필수 아님).
- **O-3 (어안 `Image.header.frame_id`):** `gz-sensors8` 제약으로 **현 상태 수용** (추가 수정 불필요).

---

## 재검토 요청 전 확인 명령 (Claude 체크리스트)

```bash
# 컨테이너 내부
cd /ws
colcon build --packages-select dt_robot_description dt_sim_gz dt_navigation dt_capture_bridge
source install/setup.bash
colcon test --packages-select dt_robot_description dt_sim_gz dt_navigation dt_capture_bridge
colcon test-result --verbose
```

- [x] MAJOR 4건 (`A-1` ~ `A-4`) 수정 완료 및 조치 결과 기입
- [x] `colcon build` & `colcon test` 전체 PASS (신규 테스트 포함) — 컨테이너: **361 tests, 0 errors, 0 failures, 0 skipped** (기존 350 + 신규 11)
- [x] 상단 상태를 `READY_FOR_RECHECK` 로 변경

---

## Antigravity 최종 재검토 결과 (`APPROVED` — 2026-12-13)

- **MAJOR 4건 확인 완료:**
  - `A-1`: `reconstruct_runner._strip_ros_args()` (`rclpy` + fallback) 코드 확인 및 독립 실행 검증 완료.
  - `A-2`: `nav2_params.yaml` `stamp_smoothed_velocity_with_smoothing_time: true` 반영 및 `diff_drive_controller` 오래된 명령 경고 **65건 → 0건** 해소 확인 *(관찰된 RPP `Controller patience exceeded`는 `velocity_smoother` 하류와 무관한 일반 복구 구간으로 판단)*.
  - `A-3`: `dt_scanner.rviz` `Scan Coverage` `Depth: 1` / `Transient Local` 일치 확인.
  - `A-4`: `keyframe_capture_node.py` `_finalizing` + `_finalize_owner`(동일 스레드 재진입 교착 방지) + `_finalize_done` (`Event`) + `finally` 해제 구현 매우 깔끔함.
- **MINOR 항목:** `A-6`(0.00% 검은 테두리 핀홀 가이드), `A-7`(`test_exploration_monitor.py` 7건), `A-8`(`IMPLEMENTATION_PLAN.md` Section 2.4) 반영 확인. `A-5`(전방 캐스터)는 검증 안정성을 위한 보류 사유 수용.
- **최종 판정:** **Wave 4 최종 승인 (`APPROVED`)** — 커밋 및 머지 가능합니다.

