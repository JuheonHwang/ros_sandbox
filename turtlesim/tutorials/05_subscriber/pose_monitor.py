"""05. Subscriber — 다른 노드가 보내는 명령과 거북이 위치를 엿보기

/turtle1/cmd_vel 과 /turtle1/pose 두 토픽을 구독해서 출력만 한다 (아무것도 발행하지 않음).
공식 turtle_teleop_key 로 조종하면서 이 모니터를 켜 두면,
"키를 누르면 어떤 메시지가 나가고, 거북이가 어떻게 바뀌는지"를 볼 수 있다.

실행:  터미널 1) pixi run turtlesim
       터미널 2) pixi run teleop          (방향키 조종)
       터미널 3) python tutorials/05_subscriber/pose_monitor.py
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose


def describe(lin, ang):
    if lin > 0 and ang == 0:
        return '전진 (teleop: ↑)'
    if lin < 0 and ang == 0:
        return '후진 (teleop: ↓)'
    if lin == 0 and ang > 0:
        return '좌회전 (teleop: ←)'
    if lin == 0 and ang < 0:
        return '우회전 (teleop: →)'
    if lin == 0 and ang == 0:
        return '정지'
    return '곡선 이동'


class PoseMonitor(Node):
    def __init__(self):
        super().__init__('pose_monitor')
        # create_subscription(메시지타입, 토픽, 콜백함수, 큐크기)
        self.create_subscription(Twist, '/turtle1/cmd_vel', self.on_cmd, 10)
        self.create_subscription(Pose, '/turtle1/pose', self.on_pose, 10)
        self.last_printed = None   # 마지막으로 출력한 pose (변화가 있을 때만 출력하려고)
        self.get_logger().info('구독 시작: /turtle1/cmd_vel, /turtle1/pose')

    def on_cmd(self, msg: Twist):
        # 누군가 /turtle1/cmd_vel 에 발행할 때마다 호출됨
        self.get_logger().info(
            f'[cmd_vel 수신] linear.x={msg.linear.x:+.2f}  angular.z={msg.angular.z:+.2f}'
            f'  -> {describe(msg.linear.x, msg.angular.z)}')

    def on_pose(self, msg: Pose):
        # turtlesim 은 약 60Hz 로 pose 를 보낸다 -> 다 찍으면 너무 많으니 변화가 클 때만 출력
        p = (msg.x, msg.y, msg.theta)
        if self.last_printed is not None:
            dx, dy = p[0] - self.last_printed[0], p[1] - self.last_printed[1]
            dth = abs(math.atan2(math.sin(p[2] - self.last_printed[2]), math.cos(p[2] - self.last_printed[2])))
            if math.hypot(dx, dy) < 0.3 and dth < 0.3:
                return
        self.last_printed = p
        self.get_logger().info(
            f'  [pose] x={msg.x:5.2f} y={msg.y:5.2f} θ={math.degrees(msg.theta):+7.1f}°'
            f'  v={msg.linear_velocity:+.2f} ω={msg.angular_velocity:+.2f}')


def main():
    rclpy.init()
    node = PoseMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
