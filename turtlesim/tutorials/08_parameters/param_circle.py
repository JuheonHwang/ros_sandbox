"""08. Parameters — 실행 중에 바꿀 수 있는 설정값

04번 move_circle 과 같지만, 속도와 대상 거북이를 '파라미터'로 뺐다.
- 실행할 때 지정:   --ros-args -p linear_speed:=3.0
- 실행 중에 변경:   ros2 param set /param_circle angular_speed -2.0
- 현재 값 보기:     ros2 param list /param_circle,  ros2 param get /param_circle linear_speed

실행:  터미널 1) pixi run turtlesim
       터미널 2) python tutorials/08_parameters/param_circle.py --ros-args -p linear_speed:=1.0
       터미널 3) ros2 param set /param_circle linear_speed 4.0
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from geometry_msgs.msg import Twist


class ParamCircle(Node):
    def __init__(self):
        super().__init__('param_circle')
        # ① 파라미터 선언 (이름, 기본값) — 선언하지 않은 파라미터는 set 할 수 없다
        self.declare_parameter('linear_speed', 2.0)
        self.declare_parameter('angular_speed', 1.0)
        self.declare_parameter('turtle', 'turtle1')

        # ② 값이 바뀌려 할 때 호출되는 콜백 — 여기서 검사해서 거부할 수도 있다
        self.add_on_set_parameters_callback(self.on_param_change)

        turtle = self.get_parameter('turtle').value
        self.pub = self.create_publisher(Twist, f'/{turtle}/cmd_vel', 10)
        self.create_timer(0.1, self.on_timer)
        self.get_logger().info(f'/{turtle}/cmd_vel 로 발행 시작')

    def on_param_change(self, params):
        for p in params:
            if p.name == 'linear_speed' and abs(p.value) > 5.0:
                return SetParametersResult(successful=False, reason='linear_speed 는 -5 ~ 5 사이만 허용')
            if p.name == 'turtle':
                return SetParametersResult(successful=False, reason='turtle 은 시작할 때만 지정 가능')
            self.get_logger().info(f'파라미터 변경: {p.name} = {p.value}')
        return SetParametersResult(successful=True)

    def on_timer(self):
        msg = Twist()
        # ③ 매번 현재 파라미터 값을 읽는다 -> ros2 param set 하면 즉시 반영
        msg.linear.x = float(self.get_parameter('linear_speed').value)
        msg.angular.z = float(self.get_parameter('angular_speed').value)
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ParamCircle()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
