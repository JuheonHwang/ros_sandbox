"""10. 종합 — turtle2 가 turtle1 을 따라가기 (서비스 + 구독 + 발행 + 파라미터)

1) /spawn 서비스로 turtle2 를 만든다
2) /turtle1/pose, /turtle2/pose 를 구독한다
3) 두 거북이 사이 거리/각도로 P 제어 속도를 계산해서 /turtle2/cmd_vel 로 발행한다

보통 launch 파일(follow.launch.py)로 turtlesim 과 함께 실행한다.
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose
from turtlesim.srv import Spawn


class Follower(Node):
    def __init__(self):
        super().__init__('follower')
        self.declare_parameter('k_linear', 1.0)     # 거리 오차에 곱하는 게인
        self.declare_parameter('k_angular', 4.0)    # 각도 오차에 곱하는 게인
        self.declare_parameter('stop_distance', 1.0)

        self.leader = None
        self.me = None
        self.spawn_turtle2()
        self.create_subscription(Pose, '/turtle1/pose', lambda m: setattr(self, 'leader', m), 10)
        self.create_subscription(Pose, '/turtle2/pose', lambda m: setattr(self, 'me', m), 10)
        self.pub = self.create_publisher(Twist, '/turtle2/cmd_vel', 10)
        self.create_timer(0.05, self.control)

    def spawn_turtle2(self):
        client = self.create_client(Spawn, '/spawn')
        client.wait_for_service()
        fut = client.call_async(Spawn.Request(x=1.0, y=1.0, theta=0.0, name='turtle2'))
        rclpy.spin_until_future_complete(self, fut)
        if fut.result() is None:
            self.get_logger().warn('turtle2 spawn 실패 (이미 있을 수 있음) - 그대로 진행')
        else:
            self.get_logger().info('turtle2 생성 완료. turtle1 을 움직여 보세요!')

    def control(self):
        if self.leader is None or self.me is None:
            return
        dx, dy = self.leader.x - self.me.x, self.leader.y - self.me.y
        dist = math.hypot(dx, dy)
        heading_err = math.atan2(dy, dx) - self.me.theta
        heading_err = math.atan2(math.sin(heading_err), math.cos(heading_err))

        cmd = Twist()
        if dist > self.get_parameter('stop_distance').value:
            # P 제어: 오차가 클수록 빠르게, 가까워질수록 천천히
            cmd.linear.x = self.get_parameter('k_linear').value * dist
            cmd.angular.z = self.get_parameter('k_angular').value * heading_err
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = Follower()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
