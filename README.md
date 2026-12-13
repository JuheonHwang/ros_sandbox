# ros_sandbox

ROS 2 **Jazzy** 기반 스터디 실습 환경과, Gazebo Harmonic 환경에서 동작하는 **Autonomous Digital Twin Scanner** 프로젝트를 함께 담고 있는 저장소입니다. OS와 상관없이 동일한 환경에서 실행할 수 있도록 Docker Compose로 구성되어 있습니다.

## 저장소 구성

| 경로 | 설명 | 실행 환경 |
|---|---|---|
| `ws/src/dt_robot_description` | 차동 구동 스캔 로봇 URDF/Xacro, 2D LiDAR, Dual 180° Fisheye 카메라 모델 및 내부 파라미터 | `dt` 프로필 |
| `ws/src/dt_sim_gz` | Gazebo Harmonic 4룸 실내 아파트 월드, `gz_ros2_control` 및 `ros_gz_bridge` 런치 | `dt` 프로필 |
| `ws/src/dt_navigation` | `slam_toolbox` + `Nav2` + `explore_lite` 무인 프론티어 자율 탐색 및 완료 모니터 | `dt` 프로필 |
| `ws/src/dt_capture_bridge` | Dual Fisheye 시간·TF2 동기화, 모션 필터 키프레임 수집, MCAP 녹화, Stage 2 COLMAP/Nerfstudio 익스포터 | `dt` 프로필 |
| `ws/src/ros2_study` | 노드·토픽·QoS·서비스·파라미터·Executor 기초 학습 예제 | 기본 `ros` 서비스 |
| `ws/src/latency_lab` | 토픽 통신 지연(DDS별/QoS별) 및 `message_filters` 센서 동기화 실습 | 기본 `ros` 서비스 |
| `ws/src/ipc_lab` | Intra-process zero-copy 통신 실습 | 기본 `ros` 서비스 |
| `turtlesim/` | macOS(Apple Silicon)용 RoboStack + pixi 기반 turtlesim 튜토리얼 ([가이드](turtlesim/README.md)) | macOS 로컬 |
| `docs/dt_scanner/` | DT Scanner 실행 안내서([RUNBOOK](docs/dt_scanner/RUNBOOK.md)), ROS 2 에코시스템 리서치, 아키텍처 다이어그램 및 검증 결과 | 문서 |
| `docs/study/` | ROS 2 주제별 학습 노트 01~08 ([목차](docs/study/README.md)) | 문서 |

---

## Autonomous Digital Twin Scanner (ROS 2 Jazzy + Gazebo Harmonic)

사람의 조종 없이 로봇이 가상 실내 공간을 스스로 탐색하며 **2D SLAM 지도**와 **6-DoF 포즈가 정렬된 360° Dual Fisheye 키프레임 데이터셋**을 수집하고, 오프라인 3D 복원(3DGS / Nerfstudio / COLMAP) 입력으로 내보내는 2단계 파이프라인입니다.

![Autonomous Digital Twin Scanner 전체 시스템 아키텍처](docs/dt_scanner/figures/01_system_architecture.png)

### 핵심 파이프라인 요약

- **Stage 1 (ROS 2 + Gazebo 자율 스캔):** `ros2_control`(`diff_drive_controller`)과 `slam_toolbox` + `Nav2` + `explore_lite`가 폐루프로 실내 미지 영역(Frontier)을 자동 탐색합니다. `keyframe_capture_node`는 전·후방 어안 이미지를 `ApproximateTimeSynchronizer`(slop `0.05 s`)로 동기화하고, TF2(`map → *_optical_frame`) 및 모션 필터(`≥ 0.30 m` 또는 `≥ 15°`)를 통과한 프레임만 저장합니다.
- **Stage 2 (오프라인 3D 복원 입력 생성):** `dataset_exporter`가 수집된 세션을 `fisheye` / `pinhole`(4-view 큐브맵) / `erp`(360° 파노라마) 3가지 모드로 변환해 COLMAP(`cameras.txt`, `images.txt`, `points3D.txt`)과 Nerfstudio(`transforms.json`) 포맷으로 내보내고, `reconstruct_runner --verify-only`로 포즈·투영 무결성을 검증합니다.

### 실제 Headless 자율 탐색 검증 결과

| 검증 항목 | 결과 |
|---|---|
| 무인 자율 탐색 | 4개 방 실내 아파트 100% 자율 탐색 후 `/exploration/complete` 자동 마감 |
| 수집 키프레임 | **117 keyframes** (Front + Rear Dual Fisheye 234장, 모션 필터 0.30 m / 15° 적용) |
| 자동 테스트 | **`361 tests, 0 errors, 0 failures`** (`colcon test` 전체 패키지 PASS) |
| Stage 2 내보내기 검증 | `fisheye` · `pinhole` · `erp` 3개 모드 모두 `reconstruct_runner --verify-only` PASS |
| Stage 2 3DGS 실증 학습 | **PSNR `25.00 dB` · SSIM `0.929`** (47 Novel Views, 20,000 steps, **271,724 splats**, Apple M5 Metal GPU) |

#### 1) 자율 탐색으로 생성된 2D SLAM 지도 (`slam_toolbox`)

<p align="center">
  <img src="docs/dt_scanner/results/slam_map.png" alt="자율 탐색으로 생성된 2D SLAM 점유 격자 지도" width="540" />
</p>

#### 2) 동기화 캡처된 Dual 180° Fisheye 원본 키프레임 (Front / Rear)

| Front Fisheye (`+X`) | Rear Fisheye (`-X`) |
| :---: | :---: |
| ![Front Fisheye 키프레임](docs/dt_scanner/results/keyframe_front_fisheye.jpg) | ![Rear Fisheye 키프레임](docs/dt_scanner/results/keyframe_rear_fisheye.jpg) |

#### 3) Stage 2 `dataset_exporter` 360° ERP 파노라마 스티칭 결과

![360도 ERP 파노라마 스티칭 결과](docs/dt_scanner/results/erp_stitched.jpg)

#### 4) Stage 2 실제 3D Gaussian Splatting 학습 결과 (Novel-View 검증)

`dataset_exporter --mode pinhole` 출력(1,123 학습 뷰 + 47 Eval 뷰, COLMAP 포즈)에 LiDAR+어안 RGB 초기점 24,302개를 `points3D.txt`로 시딩하고, 오픈소스 Metal/WebGPU 3DGS 엔진 **Brush (`v0.3.0`)**으로 Apple M5 GPU에서 실제 학습한 결과입니다.

![Stage 2 3D Gaussian Splatting Novel-View 비교 결과](docs/dt_scanner/results/stage2_3dgs_comparison.png)

| 학습 스텝 | Eval PSNR (47 Novel Views) | Eval SSIM | 3D Gaussian Splats | 소요 시간 (Apple M5 Metal) |
|---:|---:|---:|---:|---:|
| 5,000 steps | 22.52 dB | 0.914 | 102,017 | ~1m 30s |
| 8,000 steps | 23.51 dB | 0.919 | 133,691 | 2m 13s |
| **20,000 steps** | **25.00 dB** *(최고 뷰 38.87 dB)* | **0.929** | **271,724** | **8m 11s** |

<details>
<summary>추가 설계 시각화 보기 (로봇 물리/TF2 트리 &amp; 브릿지·동기화 흐름)</summary>

![로봇 물리 모델 및 TF2 좌표계 트리](docs/dt_scanner/figures/03_robot_physics_and_tf2.png)

![센서 브릿지 동기화 및 프론티어 탐색 흐름](docs/dt_scanner/figures/06_bridge_sync_and_exploration.png)

</details>

### DT Scanner 빠른 시작 (`dt` 프로필)

`dt` 컨테이너는 기본 `docker compose up`에 포함되지 않으며 `--profile dt`로 별도 실행합니다.

```bash
# 1) 컨테이너 기동 및 접속 (호스트)
docker compose --profile dt up -d --build dt
docker compose exec dt bash

# 2) 패키지 빌드 및 테스트 (컨테이너 내부)
cd /ws
colcon build --packages-select dt_robot_description dt_sim_gz dt_navigation dt_capture_bridge
source install/setup.bash
colcon test --packages-select dt_robot_description dt_sim_gz dt_navigation dt_capture_bridge
colcon test-result --verbose
```

전체 자율 탐색 및 키프레임 캡처 파이프라인 실행(GPU가 없는 환경에서는 `export LIBGL_ALWAYS_SOFTWARE=1` 후 `fisheye_rate:=2` 권장):

```bash
# Stage 1: 시뮬레이션 + SLAM + Nav2 + explore_lite + 키프레임 캡처 한 번에 실행
ros2 launch dt_capture_bridge full_pipeline.launch.py headless:=true fisheye_rate:=2 record_bag:=true

# Stage 2: 세션 내보내기 및 무결성 검증 (fisheye | pinhole | erp)
S=~/dt_sessions/<세션명>
ros2 run dt_capture_bridge dataset_exporter --session-dir "$S" --output-dir ~/dt_exports/run1 --mode fisheye
ros2 run dt_capture_bridge reconstruct_runner --dataset-dir ~/dt_exports/run1 --verify-only
```

자세한 Phase별 실행 방법과 파라미터는 아래 문서를 참고하세요.
- **실행 안내서:** [docs/dt_scanner/RUNBOOK.md](docs/dt_scanner/RUNBOOK.md)
- **ROS 2 에코시스템 리서치 & 시각화:** [docs/dt_scanner/ROS2_ECOSYSTEM_RESEARCH.md](docs/dt_scanner/ROS2_ECOSYSTEM_RESEARCH.md)
- **구현 설계서 & 최종 코드 리뷰:** [IMPLEMENTATION_PLAN.md](IMPLEMENTATION_PLAN.md) · [REVIEW_REPORT.md](REVIEW_REPORT.md) · [docs/dt_scanner/REVIEW_STAGE2_FINAL.md](docs/dt_scanner/REVIEW_STAGE2_FINAL.md)

---

## ROS 2 기본 스터디 환경 (`ros` 서비스)

### 준비물

- Docker, Docker Compose v2 (`docker compose version`으로 확인)
- Linux에서 sudo 없이 docker를 쓰려면 실행 후 재로그인: `sudo usermod -aG docker $USER`

### 빠른 시작

```bash
git clone https://github.com/JuheonHwang/ros_sandbox.git
cd ros_sandbox
docker compose up -d --build     # 처음 한 번은 이미지를 받느라 몇 분 걸립니다
docker compose exec ros bash     # 컨테이너 셸에 들어가기 (터미널마다 실행)
```

설치 확인 (터미널 두 개에서 각각 실행):

```bash
ros2 run demo_nodes_cpp talker     # 터미널 1
ros2 run demo_nodes_py listener    # 터미널 2 → "I heard: [Hello World: N]"이 보이면 성공
```

### 자주 쓰는 명령

| 하고 싶은 일 | 명령 (호스트에서) |
|---|---|
| 기본 스터디 셸 들어가기 | `docker compose exec ros bash` |
| DT Scanner 셸 들어가기 | `docker compose exec dt bash` |
| 컨테이너 멈추기 / 다시 켜기 | `docker compose stop` / `docker compose start` |
| 컨테이너 삭제 (`ws/`의 내용은 남음) | `docker compose down` |

### 워크스페이스

호스트의 `ws/` 폴더가 컨테이너의 `/ws`로 마운트됩니다. 패키지는 `ws/src`에 만들고 빌드는 컨테이너 안에서 진행합니다.

```bash
cd /ws/src && ros2 pkg create --build-type ament_python my_pkg
cd /ws && colcon build
source install/setup.bash          # 새 셸을 열면 자동으로 적용됩니다
```

- `build/`, `install/`, `log/`는 git에서 제외됩니다.
- 컨테이너 안에서는 root로 실행되므로 생성된 빌드 산출물을 지울 때는 컨테이너 안에서 삭제하세요.

### 학습 자료 및 macOS 로컬 튜토리얼

- **ROS 2 핵심 개념 학습 노트:** [docs/study/README.md](docs/study/README.md) — 노드 → 파라미터 → 토픽 → QoS → 서비스 → Executor → 지연 측정 → 동기화 → Intra-process 순서로 정리되어 있습니다.
- **macOS(Apple Silicon) turtlesim 실습:** Docker 없이 RoboStack + pixi로 바로 실행할 수 있습니다. [turtlesim/README.md](turtlesim/README.md)를 참고하세요.

---

## 실습: 통신 지연과 동기화 (`latency_lab`)

`ws/src/latency_lab`은 토픽 지연(latency)과 센서 동기화를 직접 측정해 보는 패키지입니다.

```bash
cd /ws && colcon build --packages-select latency_lab --symlink-install && source install/setup.bash
```

### 1) 토픽 지연 측정

talker가 메시지에 보낸 시각(`header.stamp`)을 넣고, listener가 받은 시각과의 차이를 1초마다 출력합니다.

```bash
ros2 run latency_lab talker   --ros-args -p size:=1024 -p rate:=100.0   # 터미널 1
ros2 run latency_lab listener                                          # 터미널 2
# 출력 예: n=100 lost=0 | latency ms: mean=0.39 p50=0.32 p99=0.92 max=0.92
```

| 파라미터 | 기본값 | 의미 |
|---|---|---|
| `size` | 1024 | 메시지 크기(byte). 1920×1080 RGB 영상은 6220800 |
| `rate` | 100.0 | 초당 발행 횟수(Hz) |
| `reliability` | reliable | `reliable` 또는 `best_effort` (talker와 listener에 같이 지정) |
| `depth` | 10 | QoS history depth |

64코어 서버의 컨테이너 1개 안에서 Python으로 측정한 예시입니다(p50 / p99, ms):

| 조건 | Fast DDS | Cyclone DDS |
|---|---|---|
| 1 KB, 100 Hz | 0.33 / 0.9 | 0.28 / 0.9 |
| 1 MB, 30 Hz | 3.7 / 15 | — |
| 6 MB, 30 Hz | 24 / 37 | 20 / 90~130 |
| 6 MB, 30 Hz, best_effort | 16 / 22, **약 70% 유실** | — |

### 2) 센서 동기화 (`message_filters`)

camera(30 Hz)와 lidar(10 Hz)를 `header.stamp` 기준으로 짝짓습니다. `slop`은 짝으로 인정하는 최대 시각 차이(초)입니다.

```bash
ros2 run latency_lab fake_sensors  --ros-args -p jitter_ms:=5.0   # 터미널 1
ros2 run latency_lab sync_listener --ros-args -p slop:=0.02       # 터미널 2
# 출력 예: pairs=10/10 lidar msgs | mean |dt|=1.51 ms
```

---

## GUI (`turtlesim`, `rviz2`, Gazebo GUI)

Linux 데스크톱이나 WSL2처럼 화면이 있는 환경에서는 호스트에서 아래를 먼저 실행한 뒤 컨테이너를 다시 생성하세요.

```bash
xhost +local:docker
docker compose up -d --force-recreate
docker compose exec ros ros2 run turtlesim turtlesim_node
```

원격 서버(SSH)나 macOS 환경에서는 X 포워딩을 설정하거나, DT Scanner 실행 시 `headless:=true` 모드를 사용하세요.

## 주의

이 저장소는 **public**입니다. 회사 코드, 데이터, 내부 자료는 올리지 마세요.
