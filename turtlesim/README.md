# ROS 2 turtlesim 공부 (macOS)

macOS(Apple Silicon)에서 Ubuntu/Docker 없이 ROS 2 **Jazzy**를 [RoboStack](https://robostack.github.io) + [pixi](https://pixi.sh)로 돌린다.
모든 패키지는 이 폴더의 `.pixi/` 안에만 설치된다 (지우려면 `.pixi/` 폴더만 삭제).

## 처음 설정 (한 번만)
```bash
brew install pixi                # pixi 설치
pixi install                     # ROS 2 Jazzy + turtlesim 설치 (.pixi/ 에, 수 분 소요)
pixi run fetch-source            # turtlesim 원본 소스를 reference/ 에 받기 (소스 코드 지도용)
```

## 폴더 구조
```
tutorials/                    ← 여기서 시작: 01 ~ 10 순서대로 (README.md 에 목차 + 소스 코드 지도)
  03_key_visualizer/          ← 키를 누르면 거북이가 어떻게 움직이는지 단계별로 보여주는 도구
reference/ros_tutorials/      ← turtlesim 원본 소스 (pixi run fetch-source 로 받음, git 에는 안 올라감)
pixi.toml                     ← 설치 패키지 + 단축 명령
```

## 빠른 시작
터미널마다 이 폴더(`pixi.toml` 이 있는 곳)에서 `pixi shell` 을 먼저 실행 (ROS 환경이 잡힌 셸, 나갈 때 `exit`).

```bash
pixi shell
```

| 단축 명령 | 실제 명령 | 설명 |
|---|---|---|
| `pixi run turtlesim` | `ros2 run turtlesim turtlesim_node` | 거북이 창 |
| `pixi run teleop` | `ros2 run turtlesim turtle_teleop_key` | 공식 키보드 조종 |
| `pixi run viz` | `python tutorials/03_key_visualizer/key_visualizer.py` | 키 입력 → 움직임 시각화 조종 |
| `pixi run monitor` | `python tutorials/05_subscriber/pose_monitor.py` | cmd_vel / pose 모니터 |
| `pixi run follow` | `ros2 launch tutorials/10_launch/follow.launch.py` | turtle2 가 turtle1 따라가기 |

👉 **[tutorials/README.md](tutorials/README.md)** 부터 순서대로 따라가면 된다.

## 주의사항
- 노드를 백그라운드로 띄운 뒤 `kill`로 `ros2 run`만 종료하면 실제 노드가 살아남을 수 있다.
  이상하게 동작하면 `ros2 node list`로 중복 노드가 있는지 확인하고, `pkill -f turtlesim_node`로 정리.
- 같은 네트워크의 다른 ROS 2 기기와 섞이는 게 싫으면 `export ROS_DOMAIN_ID=42` (임의 숫자)
  또는 `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`.
