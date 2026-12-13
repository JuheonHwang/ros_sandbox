# 03. 키를 누르면 거북이가 어떻게 움직이나 — 시각화

## 목표
공식 `turtle_teleop_key` 와 **키 매핑이 똑같은** 조종기를 쓰면서, 키 하나를 누를 때마다
그 키가 거북이 움직임으로 바뀌기까지의 과정을 화면으로 본다.

## 실행
```bash
# 터미널 1
ros2 run turtlesim turtlesim_node
# 터미널 2 (창을 넉넉히: 가로 135칸 x 세로 35줄 이상이면 오른쪽 미니맵까지 보임)
python tutorials/03_key_visualizer/key_visualizer.py      # 또는 pixi run viz
```
> VS Code 아래쪽 터미널 패널은 세로가 짧아서 잘릴 수 있다. 이때는 터미널을 에디터 영역으로 옮기거나
> macOS 터미널 앱 창을 크게 띄워 실행하면 된다.

키: `↑ ↓ ← →` 이동, `space` 정지, `e r t / d g / c v b` 절대 회전, `f` 회전 취소, `q` 종료

## 화면 읽는 법

```
 ① 키 입력          UP  ↑ 전진
                    원본 바이트: 1b 5b 41  (ESC [ A)
 ② 키 -> 속도       linear  = +1.0 × scale_linear  2.0 =  +2.0 m/s
                    angular = +0.0 × scale_angular 2.0 =  +0.0 rad/s
 ③ 발행 publish     /turtle1/cmd_vel  (geometry_msgs/msg/Twist)
                    {linear: {x: 2.0}, angular: {z: 0.0}}
 ④ turtlesim 계산   θ += ω·dt ;  x += v·cosθ·dt ;  y += v·sinθ·dt   (dt = 16ms)
                    명령 후 0.51s [##########..........] 움직이는 중
 ⑤ 구독 subscribe   /turtle1/pose
                    x =   6.57   y =   5.54   θ = +0.00 rad (  +0.0°)
                    키 누른 뒤 변화:  Δx = +1.02  Δy = +0.00  Δθ = +0.0°
                    1초 후 예측(*):   x = 7.54  y = 5.54  θ = +0.0°
```
오른쪽에는 turtlesim 창을 축소한 미니맵(`@` 거북이, `.` 지나온 길, `*` 1초 후 예측 위치)이 그려진다.
각 단계 아래의 흐린 글씨는 **그 단계를 처리하는 turtlesim 원본 코드의 줄 번호**다.

| 단계 | 무슨 일이 일어나나 | 원본 코드 | 이 예제 코드 |
|---|---|---|---|
| ① | 터미널이 키를 바이트로 전달. 화살표는 `ESC [ A~D` 3바이트 | [teleop_turtle_key.cpp:155](../../reference/ros_tutorials/turtlesim/tutorials/teleop_turtle_key.cpp#L155), [:49-62](../../reference/ros_tutorials/turtlesim/tutorials/teleop_turtle_key.cpp#L49-L62) | `read_key()` |
| ② | 키 → `linear`/`angular` ±1 → 파라미터 `scale_*`(2.0) 곱하기 | [teleop_turtle_key.cpp:226-241](../../reference/ros_tutorials/turtlesim/tutorials/teleop_turtle_key.cpp#L226-L241), [:188-189](../../reference/ros_tutorials/turtlesim/tutorials/teleop_turtle_key.cpp#L188-L189) | `ARROWS`, `send_move()` |
| ③ | Twist 메시지를 `/turtle1/cmd_vel` 로 발행 | [teleop_turtle_key.cpp:289-293](../../reference/ros_tutorials/turtlesim/tutorials/teleop_turtle_key.cpp#L289-L293) | `send_move()` |
| ④ | turtlesim 이 속도를 저장하고, 16ms 마다 위치를 적분. **1초간 새 명령이 없으면 정지** | [turtle.cpp:120-137](../../reference/ros_tutorials/turtlesim/src/turtle.cpp#L120-L137), [:268-282](../../reference/ros_tutorials/turtlesim/src/turtle.cpp#L268-L282) | (turtlesim 쪽) |
| ⑤ | 새 위치를 `/turtle1/pose` 로 발행 → 이 예제가 구독해서 표시 | [turtle.cpp:302-309](../../reference/ros_tutorials/turtlesim/src/turtle.cpp#L302-L309) | `on_pose()` |
| 액션 | `r` 등 → `RotateAbsolute` 목표 전송, feedback 으로 남은 각도 수신 | [teleop_turtle_key.cpp:242-277](../../reference/ros_tutorials/turtlesim/tutorials/teleop_turtle_key.cpp#L242-L277), [turtle.cpp:230-265](../../reference/ros_tutorials/turtlesim/src/turtle.cpp#L230-L265) | `send_rotate()`, `on_feedback()` |

## 코드 읽는 순서 ([key_visualizer.py](key_visualizer.py))
1. 맨 위 상수 `SCALE_*`, `ARROWS`, `ROTATE_KEYS` — 공식 teleop 의 값을 그대로 옮긴 것
2. `KeyVisualizer.__init__` — 퍼블리셔 1개, 구독 1개, 액션 클라이언트 1개를 만든다 (이게 ROS 부분의 전부)
3. `send_move` / `on_pose` / `send_rotate` — 발행, 구독 콜백, 액션 호출
4. `Screen` 클래스 — 화면 그리기(curses). ROS 와 무관하니 대충 봐도 됨
5. `main` — `rclpy.spin` 을 별도 스레드에서 돌리고, 메인 스레드는 키 입력 + 화면 갱신

## 해볼 것
- [ ] `↑` 를 한 번 누르고 진행 바가 1초를 넘으면 멈추는 것 확인 → `Δx` 가 약 2.0 (= 2 m/s × 1초)
- [ ] `←` 한 번 → Δθ 가 약 115° (= 2 rad/s × 1초 = 114.6°)
- [ ] `↑` 를 꾹 누르기(키 반복) → 1초 타이머가 계속 리셋되어 쭉 전진
- [ ] `↑` 다음 바로 `←` → 직진하던 속도가 회전 명령으로 **덮어써짐** (곡선이 아니라 꺾임). 이유: [turtle.cpp:123-129](../../reference/ros_tutorials/turtlesim/src/turtle.cpp#L123-L129)
- [ ] `r` 로 회전시키는 도중 `↑` → 액션이 "중단됨". 이유: [turtle.cpp:132-136](../../reference/ros_tutorials/turtlesim/src/turtle.cpp#L132-L136)
- [ ] 벽에 박았을 때 예측(`*`)과 실제 위치가 어떻게 다른가?
- [ ] 다른 터미널에서 `ros2 param set /turtlesim holonomic true` 후 `ros2 topic pub --once /turtle1/cmd_vel geometry_msgs/msg/Twist "{linear: {y: 2.0}}"` → 옆으로 게걸음

## 다음
[04. Publisher 직접 만들기](../04_publisher/)
