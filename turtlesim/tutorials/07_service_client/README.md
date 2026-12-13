# 07. Service Client — 요청하고 응답 받기

## 목표
토픽과 다른 통신 방식인 **서비스**(요청 1번 → 응답 1번)를 코드에서 호출한다.
거북이를 하나 더 만들고, 펜 색을 바꾸고, 순간이동으로 그림을 그린다.

## 실행
```bash
# 터미널 1
ros2 run turtlesim turtlesim_node
# 터미널 2
python tutorials/07_service_client/spawn_and_draw.py
```
화면이 초기화되고, 빨간 별(turtle1)과 파란 사각형(turtle2)이 그려진다.
다시 실행해도 처음에 `/reset` 을 부르므로 깨끗하게 다시 그려진다.

## 봐야 할 코드 — [spawn_and_draw.py](spawn_and_draw.py)
`call()` 함수에 서비스 호출 5단계가 있다:
```python
client = self.create_client(Spawn, '/spawn')         # ① 클라이언트
client.wait_for_service(timeout_sec=5.0)             # ② 서버 대기
future = client.call_async(request)                  # ③ 요청 (비동기)
rclpy.spin_until_future_complete(self, future)       # ④ 응답 올 때까지 spin
future.result()                                      # ⑤ 응답
```
서버 쪽(turtlesim):
- [turtle_frame.cpp:126-140](../../reference/ros_tutorials/turtlesim/src/turtle_frame.cpp#L126-L140) — `/clear /reset /spawn /kill` 서버 생성
- [turtle_frame.cpp:172-184](../../reference/ros_tutorials/turtlesim/src/turtle_frame.cpp#L172-L184) — spawn 요청 처리 → 응답에 이름 담기
- [turtle.cpp:139-171](../../reference/ros_tutorials/turtlesim/src/turtle.cpp#L139-L171) — `set_pen`, `teleport_*` 처리

서비스 정의(요청 `---` 응답): [srv/Spawn.srv](../../reference/ros_tutorials/turtlesim/srv/Spawn.srv), [srv/SetPen.srv](../../reference/ros_tutorials/turtlesim/srv/SetPen.srv)

## 토픽 vs 서비스, 언제 뭘 쓰나
- 계속 변하는 값(위치, 센서, 속도 명령) → **토픽**
- 가끔 하는 일회성 작업 + 결과 확인이 필요(생성, 초기화, 설정) → **서비스**

## 실습 과제
- [ ] `name=''` 으로 spawn 하면 응답 이름이 뭐가 오나? 같은 이름으로 두 번 spawn 하면?
- [ ] `/kill` 서비스(turtlesim/srv/Kill)로 turtle2 지우기
- [ ] `set_pen` 의 `off=1` 로 펜을 끄고 순간이동 → 선 없이 이동. 이걸로 점선 그리기

## 다음
[08. 파라미터](../08_parameters/)
