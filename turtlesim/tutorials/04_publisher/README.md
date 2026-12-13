# 04. Publisher — 명령을 보내는 노드 만들기

## 목표
가장 단순한 ROS 2 노드를 Python 으로 작성한다. 타이머로 주기적으로 `/turtle1/cmd_vel` 에 발행해서 거북이를 원으로 돌린다.

## 실행
```bash
# 터미널 1
ros2 run turtlesim turtlesim_node
# 터미널 2  (Ctrl+C 로 종료)
python tutorials/04_publisher/move_circle.py
```

## 봐야 할 코드 — [move_circle.py](move_circle.py)
ROS 2 Python 노드의 기본 뼈대. 앞으로 모든 예제가 이 모양이다.

```python
rclpy.init()                 # 1. ROS 초기화
node = MoveCircle()          # 2. 노드 생성 (Node 상속)
rclpy.spin(node)             # 3. 콜백이 호출되도록 대기
node.destroy_node(); rclpy.try_shutdown()   # 4. 정리
```
노드 안에서:
- `create_publisher(Twist, '/turtle1/cmd_vel', 10)` — 메시지 타입, 토픽 이름, 큐 크기
- `create_timer(0.1, self.on_timer)` — 0.1초마다 콜백
- `self.pub.publish(msg)` — 발행

비교: 공식 teleop 의 같은 부분 → [teleop_turtle_key.cpp:191-192](../../reference/ros_tutorials/turtlesim/tutorials/teleop_turtle_key.cpp#L191-L192) (퍼블리셔 생성), [:289-293](../../reference/ros_tutorials/turtlesim/tutorials/teleop_turtle_key.cpp#L289-L293) (발행)

## 확인
실행 중 다른 터미널에서:
```bash
ros2 node list                         # /move_circle 이 보임
ros2 topic info /turtle1/cmd_vel -v    # Publisher: move_circle
ros2 topic hz /turtle1/cmd_vel         # 약 10Hz
```

## 실습 과제
- [ ] 타이머 주기를 `1.5` 초로 바꾸면? (힌트: turtlesim 1초 타임아웃 → 끊기며 움직임)
- [ ] `angular.z` 를 `0.0` 으로 → 직진하다 벽에 박음
- [ ] 반지름 = `linear.x / angular.z`. 반지름 1m 원을 그리게 바꿔보기
- [ ] 3초마다 회전 방향을 바꿔서 8자 그리기

## 다음
[05. Subscriber](../05_subscriber/)
