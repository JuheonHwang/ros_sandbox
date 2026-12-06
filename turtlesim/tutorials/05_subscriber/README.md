# 05. Subscriber — 메시지를 받는 노드 만들기

## 목표
토픽을 **구독**해서 콜백으로 메시지를 받는다. 공식 teleop 으로 조종하면서 이 모니터를 켜 두면
"teleop 이 무엇을 보내고, 거북이가 어떻게 바뀌는지"를 내 코드로 엿볼 수 있다.

## 실행
```bash
# 터미널 1
ros2 run turtlesim turtlesim_node
# 터미널 2 — 공식 키보드 조종
ros2 run turtlesim turtle_teleop_key
# 터미널 3 — 이 예제
python tutorials/05_subscriber/pose_monitor.py
```
터미널 2 에서 ↑, → 를 누르면 터미널 3 에 이렇게 찍힌다:
```
[cmd_vel 수신] linear.x=+2.00  angular.z=+0.00  -> 전진 (teleop: ↑)
  [pose] x= 5.04 y= 9.51 θ= -175.7°  v=+2.00 ω=+0.00
  [pose] x= 4.73 y= 9.49 θ= -175.7°  v=+2.00 ω=+0.00
[cmd_vel 수신] linear.x=+0.00  angular.z=-2.00  -> 우회전 (teleop: →)
  [pose] x= 3.35 y= 9.39 θ= +165.9°  v=+0.00 ω=-2.00
```

## 봐야 할 코드 — [pose_monitor.py](pose_monitor.py)
- `create_subscription(Twist, '/turtle1/cmd_vel', self.on_cmd, 10)` — 타입, 토픽, **콜백**, 큐
- `on_cmd(msg)` / `on_pose(msg)` — 메시지가 올 때마다 `rclpy.spin` 이 불러줌
- pose 는 약 62Hz 로 오기 때문에, 변화가 있을 때만 출력하도록 걸러냄

같은 토픽을 turtlesim 도 구독하고 있다 → [turtle.cpp:77-80](../../reference/ros_tutorials/turtlesim/src/turtle.cpp#L77-L80).
**한 토픽을 여러 노드가 동시에 구독**할 수 있다는 게 핵심 (teleop 은 내 모니터의 존재를 모름).

메시지 정의: [Pose.msg](../../reference/ros_tutorials/turtlesim/msg/Pose.msg) — `x, y, theta, linear_velocity, angular_velocity`

## 실습 과제
- [ ] 거북이가 벽 근처(0.5m 이내)에 가면 경고를 출력하기
- [ ] `/turtle1/color_sensor` (turtlesim/msg/Color) 도 구독해서 거북이 발 밑 색 출력하기
- [ ] 총 이동거리를 누적해서 출력하기

## 다음
[06. 받으면서 보내기](../06_pub_sub/)
