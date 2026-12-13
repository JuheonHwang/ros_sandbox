"""04. Publisher — 거북이를 원으로 계속 돌게 하기

가장 단순한 ROS 2 노드: 타이머로 주기적으로 /turtle1/cmd_vel 에 Twist 를 발행한다.
`ros2 topic pub --rate 10 /turtle1/cmd_vel ...` 를 코드로 짠 것과 같다.

실행:  터미널 1) pixi run turtlesim
       터미널 2) python tutorials/04_publisher/move_circle.py   (Ctrl+C 로 종료)
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist


class MoveCircle(Node):
    def __init__(self):
        super().__init__('move_circle')                     # ① 노드 이름 (ros2 node list 에 보임)
        self.pub = self.create_publisher(                    # ② 퍼블리셔 생성
            Twist,                                           #    메시지 타입
            '/turtle1/cmd_vel',                              #    토픽 이름
            10)                                              #    QoS 큐 크기
        self.timer = self.create_timer(0.1, self.on_timer)   # ③ 0.1초(10Hz)마다 on_timer 호출
        self.count = 0

    def on_timer(self):
        msg = Twist()
        msg.linear.x = 2.0     # 앞으로 2 m/s
        msg.angular.z = 1.0    # 반시계방향 1 rad/s  -> 반지름 2m 원
        self.pub.publish(msg)  # ④ 발행
        self.count += 1
        if self.count % 10 == 0:
            self.get_logger().info(f'{self.count}번째 발행: linear.x={msg.linear.x}, angular.z={msg.angular.z}')


def main():
    rclpy.init()               # ROS 2 통신 초기화
    node = MoveCircle()
    try:
        rclpy.spin(node)       # 콜백(타이머)이 계속 돌도록 대기
    except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
