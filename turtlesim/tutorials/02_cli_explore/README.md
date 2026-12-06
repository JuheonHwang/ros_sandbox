# 02. `ros2` 명령으로 엿보기 — 노드 / 토픽 / 서비스 / 파라미터 / 액션

## 목표
코드를 짜기 전에, 01 에서 띄운 두 노드가 **무엇을 주고받는지** 명령줄로 확인한다.
ROS 2 의 통신 방식 4가지를 한눈에 본다.

| 방식 | 비유 | turtlesim 예 |
|---|---|---|
| **토픽** (topic) | 라디오 방송: 보내는 쪽은 계속 흘려보내고, 듣고 싶은 쪽이 구독 | `/turtle1/cmd_vel`, `/turtle1/pose` |
| **서비스** (service) | 전화: 요청 1번 → 응답 1번 | `/spawn`, `/clear`, `/turtle1/set_pen` |
| **파라미터** (parameter) | 노드의 설정값 | `background_r`, `scale_linear` |
| **액션** (action) | 배달 주문: 목표 → 진행상황 → 결과, 취소 가능 | `/turtle1/rotate_absolute` |

## 준비
터미널 1: `ros2 run turtlesim turtlesim_node` / 터미널 2: `ros2 run turtlesim turtle_teleop_key` / 터미널 3: 아래 명령들

## 1) 노드
```bash
ros2 node list                    # /turtlesim, /teleop_turtle
ros2 node info /turtlesim         # 이 노드가 구독/발행하는 토픽, 제공하는 서비스/액션 전부
```

## 2) 토픽
```bash
ros2 topic list -t                          # 토픽 + 메시지 타입
ros2 topic info /turtle1/cmd_vel -v         # 누가 발행(teleop)하고 누가 구독(turtlesim)하나
ros2 interface show geometry_msgs/msg/Twist # 메시지 구조
ros2 topic echo /turtle1/cmd_vel            # teleop 에서 키를 누르면 찍힘!
ros2 topic echo /turtle1/pose               # 거북이 위치 (계속 흘러나옴)
ros2 topic hz /turtle1/pose                 # 발행 주기 (약 62Hz = 16ms)
rqt_graph                                   # 노드-토픽 연결 그림 (창이 뜸)
```
직접 발행해 보기:
```bash
ros2 topic pub --once /turtle1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 2.0}, angular: {z: 1.8}}"
ros2 topic pub --rate 1 /turtle1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 2.0}, angular: {z: 1.8}}"  # Ctrl+C로 중지
```

## 3) 서비스
```bash
ros2 service list -t
ros2 interface show turtlesim/srv/Spawn
ros2 service call /spawn turtlesim/srv/Spawn "{x: 2, y: 2, theta: 0.0, name: 'turtle2'}"
ros2 service call /turtle1/set_pen turtlesim/srv/SetPen "{r: 255, g: 0, b: 0, width: 5, 'off': 0}"
ros2 service call /clear std_srvs/srv/Empty
ros2 service call /reset std_srvs/srv/Empty
```
turtle2 를 키보드로 조종 (토픽 이름 바꾸기 = **remapping**):
```bash
ros2 run turtlesim turtle_teleop_key --ros-args -r /turtle1/cmd_vel:=/turtle2/cmd_vel
```

## 4) 파라미터
```bash
ros2 param list
ros2 param get /turtlesim background_b
ros2 param set /turtlesim background_r 150     # 배경색 즉시 바뀜
ros2 param dump /turtlesim                     # 전체 값 YAML 로
```

## 5) 액션
```bash
ros2 action list -t
ros2 interface show turtlesim/action/RotateAbsolute   # goal --- result --- feedback
ros2 action send_goal /turtle1/rotate_absolute turtlesim/action/RotateAbsolute "{theta: 1.57}" --feedback
```

## 봐야 할 코드
`ros2 node info /turtlesim` 에 나온 목록이 코드의 어디서 만들어지는지 찾아보자.
- 토픽: [turtle.cpp:77-82](../../reference/ros_tutorials/turtlesim/src/turtle.cpp#L77-L82)
- 서비스: [turtle_frame.cpp:126-140](../../reference/ros_tutorials/turtlesim/src/turtle_frame.cpp#L126-L140) (전역), [turtle.cpp:84-96](../../reference/ros_tutorials/turtlesim/src/turtle.cpp#L84-L96) (거북이별)
- 파라미터: [turtle_frame.cpp:86-98](../../reference/ros_tutorials/turtlesim/src/turtle_frame.cpp#L86-L98)
- 액션: [turtle.cpp:97-111](../../reference/ros_tutorials/turtlesim/src/turtle.cpp#L97-L111)
- 메시지 정의: [Pose.msg](../../reference/ros_tutorials/turtlesim/msg/Pose.msg), [Spawn.srv](../../reference/ros_tutorials/turtlesim/srv/Spawn.srv), [RotateAbsolute.action](../../reference/ros_tutorials/turtlesim/action/RotateAbsolute.action)

## 실습 과제
- [ ] `ros2 topic echo /turtle1/cmd_vel` 를 켜고 teleop 키를 눌러, ↑ 와 ← 가 각각 어떤 값을 보내는지 적어보기
- [ ] turtle2 를 spawn 하고 `ros2 node info /turtlesim` 을 다시 보면 뭐가 늘었나?
- [ ] 회전 액션이 도는 중에 teleop 으로 ↑ 를 누르면? (힌트: [turtle.cpp:132-136](../../reference/ros_tutorials/turtlesim/src/turtle.cpp#L132-L136))

## 다음
[03. 키 입력 시각화](../03_key_visualizer/)
