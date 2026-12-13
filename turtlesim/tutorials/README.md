# turtlesim 튜토리얼 목차

순서대로 따라가면 ROS 2의 핵심 개념(노드 → 토픽 → 서비스 → 파라미터 → 액션 → launch)을 거북이로 하나씩 익힌다.
각 폴더의 `README.md`에 **목표 / 실행 방법 / 봐야 할 코드 / 실습 과제**가 있다.

| # | 폴더 | 배우는 것 | 내 코드 |
|---|---|---|---|
| 01 | [01_run_turtlesim](01_run_turtlesim/) | turtlesim 실행, 키보드 조종, 노드란? | (없음, 실행만) |
| 02 | [02_cli_explore](02_cli_explore/) | `ros2` 명령으로 노드/토픽/서비스/파라미터/액션 엿보기 | (없음, CLI) |
| 03 | [03_key_visualizer](03_key_visualizer/) | **키를 누르면 거북이가 어떻게 움직이는지** 단계별 화면 | `key_visualizer.py` |
| 04 | [04_publisher](04_publisher/) | Publisher: 명령 보내기 | `move_circle.py` |
| 05 | [05_subscriber](05_subscriber/) | Subscriber: 메시지 받기 | `pose_monitor.py` |
| 06 | [06_pub_sub](06_pub_sub/) | 받으면서 보내기 (피드백 제어) | `draw_square.py` |
| 07 | [07_service_client](07_service_client/) | Service: 요청/응답 | `spawn_and_draw.py` |
| 08 | [08_parameters](08_parameters/) | Parameter: 실행 중 설정 변경 | `param_circle.py` |
| 09 | [09_action_client](09_action_client/) | Action: 목표/진행상황/결과/취소 | `rotate_client.py` |
| 10 | [10_launch](10_launch/) | Launch: 여러 노드 한 번에 + 종합 예제(따라가는 거북이) | `follow.launch.py`, `follower.py` |

## 공통 준비

터미널을 열 때마다 프로젝트 폴더에서 `pixi shell` 을 먼저 실행한다 (ROS 환경이 잡힌 셸).

```bash
cd <프로젝트 폴더>      # pixi.toml 이 있는 폴더
pixi shell
```

이후 명령은 모두 이 셸 안에서 실행한다고 가정한다 (경로는 프로젝트 폴더 기준).

## 소스 코드 지도 — turtlesim 은 어디를 보면 되나

turtlesim 원본 소스(설치된 버전 1.8.4 와 같은 jazzy 브랜치)를 [reference/ros_tutorials/turtlesim/](../reference/ros_tutorials/turtlesim/) 에 받아 두었다. C++ 이지만 구조는 Python 예제와 똑같다.

### 키 하나가 거북이를 움직이기까지의 흐름

```
[키보드] --바이트--> turtle_teleop_key 노드 --Twist--> /turtle1/cmd_vel --> turtlesim_node 노드
                    (teleop_turtle_key.cpp)                              (turtle.cpp)
                                                                           |  16ms마다 위치 계산
[내 코드] <--------------------- /turtle1/pose <---------------------------+
```

| 단계 | 파일 : 줄 | 내용 |
|---|---|---|
| ① 키 읽기 | [teleop_turtle_key.cpp:155](../reference/ros_tutorials/turtlesim/tutorials/teleop_turtle_key.cpp#L155) | `read()` 로 1바이트씩 읽음. 화살표는 `ESC [ A` 3바이트 |
| | [teleop_turtle_key.cpp:49-62](../reference/ros_tutorials/turtlesim/tutorials/teleop_turtle_key.cpp#L49-L62) | 키 코드 상수 (`KEYCODE_UP = 0x41` ...) |
| ② 퍼블리셔 준비 | [teleop_turtle_key.cpp:188-196](../reference/ros_tutorials/turtlesim/tutorials/teleop_turtle_key.cpp#L188-L196) | `scale_linear/angular` 파라미터, cmd_vel 퍼블리셔, 액션 클라이언트 생성 |
| ③ 키 → 속도 | [teleop_turtle_key.cpp:226-241](../reference/ros_tutorials/turtlesim/tutorials/teleop_turtle_key.cpp#L226-L241) | ↑=전진 +1, ↓=-1, ←=회전 +1, →=-1 |
| | [teleop_turtle_key.cpp:242-277](../reference/ros_tutorials/turtlesim/tutorials/teleop_turtle_key.cpp#L242-L277) | g/b/v/c/d/e/r/t → 절대각도 회전 **액션**, f → 취소 |
| ④ 발행 | [teleop_turtle_key.cpp:289-293](../reference/ros_tutorials/turtlesim/tutorials/teleop_turtle_key.cpp#L289-L293) | `scale × 값` 을 Twist 에 넣어 `publish` |
| ⑤ 구독 등록 | [turtle.cpp:77-82](../reference/ros_tutorials/turtlesim/src/turtle.cpp#L77-L82) | `cmd_vel` 구독, `pose`/`color_sensor` 퍼블리셔 |
| ⑥ 명령 수신 | [turtle.cpp:120-137](../reference/ros_tutorials/turtlesim/src/turtle.cpp#L120-L137) | `velocityCallback`: 속도 저장, 진행 중인 회전 액션은 중단 |
| ⑦ 주기 실행 | [turtle_frame.cpp:67](../reference/ros_tutorials/turtlesim/src/turtle_frame.cpp#L67) | 16ms 타이머 → `onUpdate` → 각 거북이 `update()` |
| ⑧ 1초 타임아웃 | [turtle.cpp:268-272](../reference/ros_tutorials/turtlesim/src/turtle.cpp#L268-L272) | 마지막 명령 후 1초 지나면 속도 0 → **그래서 계속 보내야 계속 움직임** |
| ⑨ 위치 계산 | [turtle.cpp:276-282](../reference/ros_tutorials/turtlesim/src/turtle.cpp#L276-L282) | `θ += ω·dt`, `x += v·cosθ·dt`, `y += v·sinθ·dt` |
| ⑩ 벽 충돌 | [turtle.cpp:284-300](../reference/ros_tutorials/turtlesim/src/turtle.cpp#L284-L300) | "Oh no! I hit the wall!" 경고 + 좌표 잘라내기 |
| ⑪ pose 발행 | [turtle.cpp:302-309](../reference/ros_tutorials/turtlesim/src/turtle.cpp#L302-L309) | 계산된 위치를 `/turtle1/pose` 로 발행 |

### 그 밖의 파일

| 파일 | 내용 | 관련 튜토리얼 |
|---|---|---|
| [src/turtlesim.cpp](../reference/ros_tutorials/turtlesim/src/turtlesim.cpp) | `main()` — Qt 앱 + ROS 노드 시작 | 01 |
| [src/turtle_frame.cpp:86-98](../reference/ros_tutorials/turtlesim/src/turtle_frame.cpp#L86-L98) | 파라미터 선언 (`background_r/g/b`, `holonomic`) | 08 |
| [src/turtle_frame.cpp:126-140](../reference/ros_tutorials/turtlesim/src/turtle_frame.cpp#L126-L140) | 서비스 서버 `/clear /reset /spawn /kill` | 07 |
| [src/turtle.cpp:84-111](../reference/ros_tutorials/turtlesim/src/turtle.cpp#L84-L111) | 거북이별 서비스 `set_pen`, `teleport_*` + 액션 서버 `rotate_absolute` | 07, 09 |
| [src/turtle.cpp:230-265](../reference/ros_tutorials/turtlesim/src/turtle.cpp#L230-L265) | 회전 액션 실행 (feedback 발행, 성공 판정 0.02rad) | 09 |
| [msg/Pose.msg](../reference/ros_tutorials/turtlesim/msg/Pose.msg) | pose 메시지 정의 | 05 |
| [srv/](../reference/ros_tutorials/turtlesim/srv/) | `Spawn`, `SetPen`, `TeleportAbsolute` ... 서비스 정의 | 07 |
| [action/RotateAbsolute.action](../reference/ros_tutorials/turtlesim/action/RotateAbsolute.action) | goal / result / feedback 정의 | 09 |
| [tutorials/draw_square.cpp](../reference/ros_tutorials/turtlesim/tutorials/draw_square.cpp) | 공식 정사각형 예제 (C++) — 06 과 비교 | 06 |
| [tutorials/mimic.cpp](../reference/ros_tutorials/turtlesim/tutorials/mimic.cpp) | 한 거북이를 다른 거북이가 흉내 (pub+sub) | 06, 10 |
| [launch/multisim.launch.py](../reference/ros_tutorials/turtlesim/launch/multisim.launch.py) | turtlesim 두 개를 네임스페이스로 띄우는 launch | 10 |

## 알아두면 좋은 것
- **좌표계**: 창 왼쪽 아래가 (0, 0), 오른쪽 위가 (11.09, 11.09). θ=0 이 오른쪽(동쪽), 반시계방향이 +.
  (내부 Qt 좌표는 y 가 아래로 증가해서 [turtle.cpp:305](../reference/ros_tutorials/turtlesim/src/turtle.cpp#L305) 에서 뒤집어 발행한다)
- 이상하게 동작하면 `ros2 node list` 로 같은 노드가 두 개 떠 있지 않은지 확인. 정리: `pkill -f turtlesim_node`
