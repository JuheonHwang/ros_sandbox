"""06. Publisher + Subscriber — 위치를 보면서(구독) 명령을 보내기(발행): 정사각형 그리기

- /turtle1/pose 를 구독(subscribe)해서 거북이의 현재 위치/방향을 받고
- /turtle1/cmd_vel 로 속도 명령을 발행(publish)한다.
"직진 -> 90도 회전"을 4번 반복하면 정사각형이 된다.
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose

SIDE = 3.0          # 한 변 길이
LINEAR_SPEED = 1.5
ANGULAR_SPEED = 1.0


def angle_diff(a, b):
    """a - b 를 -pi ~ pi 범위로 정규화"""
    return math.atan2(math.sin(a - b), math.cos(a - b))


class SquareDrawer(Node):
    def __init__(self):
        super().__init__('square_drawer')
        self.pub = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        self.create_subscription(Pose, '/turtle1/pose', self.on_pose, 10)
        self.timer = self.create_timer(0.05, self.step)  # 20Hz 제어 루프

        self.pose = None
        self.state = 'forward'   # 'forward' | 'turn' | 'done'
        self.start = None        # 현재 동작 시작 시점의 pose
        self.sides_done = 0

    def on_pose(self, msg: Pose):
        self.pose = msg

    def step(self):
        if self.pose is None:
            return  # 아직 위치 정보를 못 받음
        if self.start is None:
            self.start = self.pose

        cmd = Twist()
        if self.state == 'forward':
            dist = math.hypot(self.pose.x - self.start.x, self.pose.y - self.start.y)
            if dist < SIDE:
                cmd.linear.x = LINEAR_SPEED
            else:
                self.state, self.start = 'turn', self.pose
        elif self.state == 'turn':
            turned = abs(angle_diff(self.pose.theta, self.start.theta))
            if turned < math.pi / 2:
                cmd.angular.z = ANGULAR_SPEED
            else:
                self.sides_done += 1
                self.get_logger().info(f'변 {self.sides_done}/4 완료')
                if self.sides_done == 4:
                    self.state = 'done'
                else:
                    self.state, self.start = 'forward', self.pose
        else:
            self.pub.publish(Twist())  # 정지
            self.get_logger().info('정사각형 완성!')
            self.timer.cancel()
            raise SystemExit

        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = SquareDrawer()
    try:
        rclpy.spin(node)
    except (SystemExit, KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
