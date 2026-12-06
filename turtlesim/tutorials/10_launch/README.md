# 10. Launch + 종합 — 따라가는 거북이

## 목표
- 터미널 여러 개에서 하나씩 실행하던 노드를 **launch 파일 하나**로 함께 띄운다.
- 지금까지 배운 서비스(spawn) + 구독(pose 2개) + 발행(cmd_vel) + 파라미터(게인)를 한 노드에 모은다.

## 실행
```bash
# 터미널 1 — turtlesim + follower 를 한 번에
ros2 launch tutorials/10_launch/follow.launch.py
#   인자 바꾸기:  ros2 launch tutorials/10_launch/follow.launch.py background_b:=50 k_linear:=0.5

# 터미널 2 — turtle1 조종 (teleop 또는 03 의 시각화 도구)
ros2 run turtlesim turtle_teleop_key
```
turtle1 을 움직이면 turtle2 가 따라온다. Ctrl+C 한 번이면 launch 가 띄운 노드가 모두 종료된다.

실행 중 확인:
```bash
ros2 node list                                  # /sim (이름을 바꿨음), /follower
ros2 param set /follower k_angular 1.0          # 회전이 굼떠짐
ros2 param set /follower stop_distance 3.0      # 멀찍이 따라옴
rqt_graph                                       # 연결 구조 보기
```

## 봐야 할 코드
**[follow.launch.py](follow.launch.py)**
- `Node(package=..., executable=..., name=..., parameters=[...])` — 패키지에 있는 실행 파일 띄우기 (`ros2 run` 과 같음)
- `ExecuteProcess(cmd=[...])` — 임의 명령 실행 (우리 스크립트는 아직 패키지가 아니라서 이걸로)
- `DeclareLaunchArgument` + `LaunchConfiguration` — `name:=value` 인자
- `TimerAction` — turtlesim 이 뜬 뒤 1초 후 follower 실행

공식 launch 예제: [launch/multisim.launch.py](../../reference/ros_tutorials/turtlesim/launch/multisim.launch.py) — turtlesim 두 개를 **네임스페이스**(`turtlesim1`, `turtlesim2`)로 분리해서 띄움
→ `ros2 launch turtlesim multisim.launch.py` 로 실행해 보고 `ros2 topic list` 비교

**[follower.py](follower.py)**
- 시작할 때 `/spawn` 서비스로 turtle2 생성 (07)
- `/turtle1/pose`, `/turtle2/pose` 구독 (05)
- 거리·방향 오차에 게인을 곱한 **P 제어**로 `/turtle2/cmd_vel` 발행 (04, 06)
- 게인은 파라미터 (08)

## 실습 과제
- [ ] launch 파일에 `ros2 run turtlesim turtle_teleop_key` 를 넣으면 왜 안 될까? (키보드 입력은 터미널이 필요 → `prefix='xterm -e'` 등)
- [ ] turtle3 이 turtle2 를 따라가는 기차 만들기 (follower 에 `leader`/`me` 이름 파라미터 추가)
- [ ] multisim 처럼 네임스페이스를 써서 turtlesim 두 개에 각각 follower 붙이기

## 다음 단계 (이 튜토리얼 이후)
- **패키지 만들기**: `ros2 pkg create --build-type ament_python my_turtle` → `colcon build` → `ros2 run my_turtle ...`
  (pixi 환경에 colcon 이 이미 설치되어 있다)
- `ros2 bag record /turtle1/cmd_vel` 로 조종 기록 → `ros2 bag play` 로 재생
- tf2 로 좌표 변환 (공식 튜토리얼 "Introducing tf2" 도 turtlesim 을 쓴다)
