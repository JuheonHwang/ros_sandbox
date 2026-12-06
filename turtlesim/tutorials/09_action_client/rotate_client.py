"""09. Action Client — 오래 걸리는 작업: 목표 -> 진행상황(feedback) -> 결과(result)

turtlesim 의 /turtle1/rotate_absolute 액션으로 거북이를 지정한 각도로 돌린다.
서비스와 달리 중간 진행상황을 계속 받고, 도중에 취소할 수도 있다.
(공식 teleop 의 g/b/v/c/d/e/r/t 키가 바로 이 액션을 쓴다)

실행:  터미널 1) pixi run turtlesim
       터미널 2) python tutorials/09_action_client/rotate_client.py 180          # 180도로 회전
                 python tutorials/09_action_client/rotate_client.py -90 --cancel-after 1.0   # 1초 후 취소
"""
import argparse
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.action import ActionClient
from rclpy.node import Node
from action_msgs.msg import GoalStatus
from turtlesim.action import RotateAbsolute


class RotateClient(Node):
    def __init__(self):
        super().__init__('rotate_client')
        self.client = ActionClient(self, RotateAbsolute, '/turtle1/rotate_absolute')   # ① 액션 클라이언트

    def on_feedback(self, msg):
        # ③ 서버가 보내는 진행상황 (turtle.cpp: 매 update 마다 남은 각도를 보냄)
        print(f'  feedback: 남은 각도 {math.degrees(msg.feedback.remaining):+7.2f}°')

    def rotate(self, degrees, cancel_after=None):
        if not self.client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('rotate_absolute 액션 서버가 없습니다. turtlesim 이 켜져 있나요?')

        goal = RotateAbsolute.Goal()
        goal.theta = math.radians(degrees)
        self.get_logger().info(f'목표 전송: theta = {goal.theta:.4f} rad ({degrees}°)')

        # ② 목표 전송 (+ feedback 콜백 등록) -> 서버가 수락/거절 응답
        send_future = self.client.send_goal_async(goal, feedback_callback=self.on_feedback)
        rclpy.spin_until_future_complete(self, send_future)
        handle = send_future.result()
        if not handle.accepted:
            self.get_logger().error('목표가 거절됨')
            return
        self.get_logger().info('목표 수락됨')

        result_future = handle.get_result_async()
        if cancel_after is not None:
            end = time.time() + cancel_after
            while time.time() < end and not result_future.done():
                rclpy.spin_once(self, timeout_sec=0.05)
            if not result_future.done():
                self.get_logger().info(f'{cancel_after}초 지남 -> 취소 요청')
                rclpy.spin_until_future_complete(self, handle.cancel_goal_async())

        # ④ 최종 결과 대기
        rclpy.spin_until_future_complete(self, result_future)
        res = result_future.result()
        status = {GoalStatus.STATUS_SUCCEEDED: '성공', GoalStatus.STATUS_CANCELED: '취소됨',
                  GoalStatus.STATUS_ABORTED: '중단됨'}.get(res.status, str(res.status))
        # 주의: turtlesim 의 delta 는 (시작각 - 끝각) 이라 실제 회전 방향과 부호가 반대 (turtle.cpp L244)
        self.get_logger().info(f'결과: {status}, result.delta = {math.degrees(res.result.delta):+.2f}°')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('degrees', type=float, help='목표 절대 각도 (0=오른쪽, 90=위쪽)')
    ap.add_argument('--cancel-after', type=float, default=None, help='N초 후 취소')
    args, ros_args = ap.parse_known_args()

    rclpy.init(args=ros_args)
    node = RotateClient()
    try:
        node.rotate(args.degrees, args.cancel_after)
    except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
