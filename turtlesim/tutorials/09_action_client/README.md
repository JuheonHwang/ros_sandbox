# 09. Action Client — 목표, 진행상황, 결과, 취소

## 목표
시간이 걸리는 작업을 위한 **액션**을 쓴다. 서비스와 달리 중간 진행상황(feedback)을 받고, 도중에 취소할 수 있다.
공식 teleop 의 `g b v c d e r t` 키가 바로 이 액션이다.

## 실행
```bash
# 터미널 1
ros2 run turtlesim turtlesim_node
# 터미널 2
python tutorials/09_action_client/rotate_client.py 180                       # 왼쪽(180°)을 보게 회전
python tutorials/09_action_client/rotate_client.py -90 --cancel-after 0.5    # 0.5초 후 취소
```
출력 예:
```
목표 전송: theta = 3.1416 rad (180.0°)
목표 수락됨
  feedback: 남은 각도  +75.22°
  ...
  feedback: 남은 각도   +0.96°
결과: 성공, result.delta = -74.26°
```

## 봐야 할 코드 — [rotate_client.py](rotate_client.py)
```
send_goal_async(goal, feedback_callback=...)  -> 수락/거절 응답 (goal handle)
   ↓ 진행 중 feedback 콜백 반복 호출
handle.get_result_async()                     -> 최종 결과
handle.cancel_goal_async()                    -> 취소 요청
```
액션 정의 [RotateAbsolute.action](../../reference/ros_tutorials/turtlesim/action/RotateAbsolute.action): `goal(theta) --- result(delta) --- feedback(remaining)`

turtlesim(서버) 쪽:
- [turtle.cpp:97-111](../../reference/ros_tutorials/turtlesim/src/turtle.cpp#L97-L111) — 액션 서버 생성
- [turtle.cpp:173-187](../../reference/ros_tutorials/turtlesim/src/turtle.cpp#L173-L187) — 새 목표 수락 (진행 중이던 목표는 abort)
- [turtle.cpp:230-265](../../reference/ros_tutorials/turtlesim/src/turtle.cpp#L230-L265) — 매 프레임 feedback 발행, 0.02rad 이내면 성공, ω=±1 rad/s 로 회전
- [turtle.cpp:132-136](../../reference/ros_tutorials/turtlesim/src/turtle.cpp#L132-L136) — 회전 중 cmd_vel 이 오면 abort

teleop(클라이언트) 쪽: [teleop_turtle_key.cpp:306-330](../../reference/ros_tutorials/turtlesim/tutorials/teleop_turtle_key.cpp#L306-L330) — `sendGoal`, `cancelGoal`

> 주의: turtlesim 의 `result.delta` 는 `시작각 - 끝각` ([turtle.cpp:244-245](../../reference/ros_tutorials/turtlesim/src/turtle.cpp#L244-L245)) 이라서 실제로 돈 방향과 부호가 반대다.

## 서비스 vs 액션
| | 서비스 | 액션 |
|---|---|---|
| 응답 | 1번 | 진행상황 여러 번 + 결과 1번 |
| 취소 | 불가 | 가능 |
| 예 | spawn, set_pen | 회전, 경로 이동, 로봇팔 동작 |

## 실습 과제
- [ ] 회전 중에 다른 터미널에서 `ros2 topic pub --once /turtle1/cmd_vel ...` → 결과가 "중단됨"(ABORTED)
- [ ] 회전 중에 다른 각도로 rotate_client 를 또 실행 → 첫 번째는? (힌트: turtle.cpp:177-182)
- [ ] 0° → 90° → 180° → -90° 를 차례로 실행하는 스크립트

## 다음
[10. Launch](../10_launch/)
