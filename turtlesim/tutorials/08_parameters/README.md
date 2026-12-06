# 08. Parameters — 실행 중에 바꿀 수 있는 설정값

## 목표
노드에 파라미터를 선언하고, 실행할 때 / 실행 중에 값을 바꾼다. 잘못된 값은 거부한다.

## 실행
```bash
# 터미널 1
ros2 run turtlesim turtlesim_node
# 터미널 2 — 시작할 때 값 지정
python tutorials/08_parameters/param_circle.py --ros-args -p linear_speed:=1.0
# 터미널 3 — 실행 중에 변경
ros2 param list /param_circle
ros2 param get  /param_circle linear_speed
ros2 param set  /param_circle linear_speed 4.0       # 원이 커짐
ros2 param set  /param_circle angular_speed -1.0     # 반대 방향
ros2 param set  /param_circle linear_speed 10.0      # 거부됨: -5 ~ 5 사이만 허용
```
turtlesim 의 파라미터도 바꿔 보기: `ros2 param set /turtlesim background_g 200`

## 봐야 할 코드 — [param_circle.py](param_circle.py)
- `declare_parameter('linear_speed', 2.0)` — 선언(이름, 기본값). **선언 안 한 파라미터는 못 씀**
- `get_parameter('linear_speed').value` — 타이머에서 매번 읽으므로 `param set` 이 즉시 반영
- `add_on_set_parameters_callback` — 바뀌기 직전에 검사, `SetParametersResult(successful=False)` 로 거부

turtlesim 쪽:
- [turtle_frame.cpp:86-98](../../reference/ros_tutorials/turtlesim/src/turtle_frame.cpp#L86-L98) — `background_r/g/b`(범위 0~255 descriptor 포함), `holonomic` 선언
- [turtle_frame.cpp:203-211](../../reference/ros_tutorials/turtlesim/src/turtle_frame.cpp#L203-L211) — 파라미터 변경 이벤트 받으면 다시 그리기
- [teleop_turtle_key.cpp:188-189](../../reference/ros_tutorials/turtlesim/tutorials/teleop_turtle_key.cpp#L188-L189) — teleop 의 `scale_linear`, `scale_angular`
  → `ros2 run turtlesim turtle_teleop_key --ros-args -p scale_linear:=5.0` 로 빠른 teleop

## 실습 과제
- [ ] 파라미터를 YAML 파일로 저장(`ros2 param dump /param_circle > p.yaml`)하고 `--ros-args --params-file p.yaml` 로 불러오기
- [ ] `turtle` 파라미터를 `turtle2` 로 시작해서 두 번째 거북이 돌리기 (07 로 spawn 먼저)
- [ ] `angular_speed` 에도 범위 검사 추가

## 다음
[09. 액션](../09_action_client/)
