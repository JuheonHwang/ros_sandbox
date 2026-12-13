# 01. turtlesim 실행하고 키보드로 조종하기

## 목표
- ROS 2 프로그램(= **노드**)을 실행해 본다.
- 두 노드가 서로 통신해서 거북이가 움직인다는 걸 확인한다.

## 실행
```bash
# 터미널 1 — 거북이 창 (시뮬레이터 노드)
ros2 run turtlesim turtlesim_node

# 터미널 2 — 키보드 조종 노드 (이 터미널에 포커스가 있어야 키가 먹음)
ros2 run turtlesim turtle_teleop_key
```
`ros2 run <패키지> <실행파일>` 형식이다. (`pixi run turtlesim`, `pixi run teleop` 도 같은 명령)

| 키 | 동작 |
|---|---|
| ↑ / ↓ | 전진 / 후진 (2 m/s, 1초간) |
| ← / → | 반시계 / 시계 방향 회전 (2 rad/s, 1초간) |
| e r t / d g / c v b | 해당 방향으로 절대 회전 (r=위 90°, g=오른쪽 0°, d=왼쪽 180°, v=아래 -90° ...) |
| f | 회전 취소 |
| q | 종료 |

## 관찰할 것
1. 키를 한 번 누르면 거북이는 **약 1초 동안만** 움직이고 멈춘다. 왜일까? → 03 에서 확인
2. 거북이를 벽에 박으면 터미널 1 에 `Oh no! I hit the wall!` 경고가 뜬다.
3. teleop 을 끄고(q) 다시 켜도 거북이는 그대로다 → 두 노드는 **독립된 프로그램**이다.

## 봐야 할 코드
- [turtlesim.cpp:61-64](../../reference/ros_tutorials/turtlesim/src/turtlesim.cpp#L61-L64) — `turtlesim_node` 의 `main()`
- [teleop_turtle_key.cpp:205-209](../../reference/ros_tutorials/turtlesim/tutorials/teleop_turtle_key.cpp#L205-L209) — teleop 이 처음에 찍는 안내 문구
- [turtle.cpp:284-291](../../reference/ros_tutorials/turtlesim/src/turtle.cpp#L284-L291) — 벽 충돌 경고

지금은 "어디에 뭐가 있구나" 정도만 보고 넘어가도 된다. 03 에서 자세히 본다.

## 다음
[02. CLI 로 엿보기](../02_cli_explore/)
