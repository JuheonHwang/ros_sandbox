# 06. Publisher + Subscriber — 위치를 보면서 움직이기 (정사각형)

## 목표
04(발행)와 05(구독)를 합친다. 현재 위치를 구독하면서 "목표까지 왔나?"를 판단하고 명령을 발행하는
**피드백 제어**의 기본형을 만든다.

## 실행
```bash
# 터미널 1
ros2 run turtlesim turtlesim_node
# 터미널 2
python tutorials/06_pub_sub/draw_square.py
```
"변 1/4 완료" ... "정사각형 완성!" 이 출력되고, 거북이가 3m 정사각형을 그린다.

## 봐야 할 코드 — [draw_square.py](draw_square.py)
- `on_pose` 는 최신 위치만 저장하고, 실제 판단은 20Hz 타이머 `step()` 에서 한다 (콜백은 짧게!)
- **상태 기계**: `forward` → `turn` → `forward` ... → `done`
- 시작 위치(`self.start`)를 기억해 두고 이동 거리 / 회전 각도를 계산

공식 C++ 버전과 비교해 보기: [tutorials/draw_square.cpp](../../reference/ros_tutorials/turtlesim/tutorials/draw_square.cpp)
(공식 버전은 시작할 때 `/reset` 서비스를 부르고, 목표 지점 기준으로 판단한다)

또 다른 pub+sub 예제: [tutorials/mimic.cpp](../../reference/ros_tutorials/turtlesim/tutorials/mimic.cpp) — 한 거북이의 pose 를 받아 다른 거북이에게 그대로 따라 하게 함

## 실습 과제
- [ ] 끝 위치가 시작점에서 0.2 정도 어긋난다. 왜? (목표를 **넘은 다음** 틱에야 멈춤)
  → 남은 거리/각도에 비례해 속도를 줄이는 **P 제어** (`speed = k × 남은거리`) 로 바꿔서 오차 줄이기
- [ ] `SIDE`, 꼭짓점 수를 바꿔서 정삼각형, 정육각형 그리기
- [ ] 시작 전에 `/reset` 서비스를 호출하도록 추가 (07 에서 배울 내용 미리보기)

## 다음
[07. 서비스](../07_service_client/)
