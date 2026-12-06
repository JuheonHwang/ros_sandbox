"""07. Service Client — 요청을 보내고 응답을 기다리기

토픽은 "계속 흘려보내는" 통신이고, 서비스는 "요청 1번 -> 응답 1번" 통신이다.
turtlesim 이 제공하는 서비스를 차례로 호출한다.
  /reset                      -> 처음 상태로 (std_srvs/srv/Empty)
  /spawn                      -> 거북이 추가, 응답으로 이름을 돌려받음
  /turtle1/set_pen            -> 펜 색/굵기 바꾸기
  /turtle1/teleport_absolute  -> 순간이동 (펜이 켜져 있으면 선이 그어짐)

실행:  터미널 1) pixi run turtlesim
       터미널 2) python tutorials/07_service_client/spawn_and_draw.py
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import Empty
from turtlesim.srv import SetPen, Spawn, TeleportAbsolute


class SpawnAndDraw(Node):
    def __init__(self):
        super().__init__('spawn_and_draw')

    def call(self, srv_type, name, request):
        """서비스를 동기식으로 호출하는 도우미 함수"""
        client = self.create_client(srv_type, name)               # ① 클라이언트 생성
        if not client.wait_for_service(timeout_sec=5.0):          # ② 서버가 뜰 때까지 대기
            raise RuntimeError(f'{name} 서비스가 없습니다. turtlesim 이 켜져 있나요?')
        future = client.call_async(request)                       # ③ 비동기 요청
        rclpy.spin_until_future_complete(self, future)            # ④ 응답이 올 때까지 spin
        self.destroy_client(client)
        return future.result()                                    # ⑤ 응답 메시지

    def run(self):
        self.call(Empty, '/reset', Empty.Request())
        self.get_logger().info('/reset 완료')

        # 거북이 추가: 응답(Spawn.Response)에 실제 이름이 들어 있다
        res = self.call(Spawn, '/spawn', Spawn.Request(x=2.0, y=2.0, theta=0.0, name='turtle2'))
        self.get_logger().info(f'/spawn 완료 -> 응답 name="{res.name}"')

        # turtle1: 빨간 굵은 펜 / turtle2: 파란 펜
        self.call(SetPen, '/turtle1/set_pen', SetPen.Request(r=255, g=0, b=0, width=6, off=0))
        self.call(SetPen, '/turtle2/set_pen', SetPen.Request(r=0, g=120, b=255, width=3, off=0))
        self.get_logger().info('set_pen 완료')

        # turtle1 을 순간이동시켜 오각별 그리기
        cx, cy, r = 5.5, 6.0, 3.0
        for i in range(6):
            a = math.pi / 2 + i * 4 * math.pi / 5
            self.call(TeleportAbsolute, '/turtle1/teleport_absolute',
                      TeleportAbsolute.Request(x=cx + r * math.cos(a), y=cy + r * math.sin(a), theta=a))
        # turtle2 는 사각형
        for x, y in [(4.0, 2.0), (4.0, 0.5), (2.0, 0.5), (2.0, 2.0)]:
            self.call(TeleportAbsolute, '/turtle2/teleport_absolute', TeleportAbsolute.Request(x=x, y=y, theta=0.0))
        self.get_logger().info('그리기 완료! (다시 하려면 /reset 이 turtle2 도 지워줌)')


def main():
    rclpy.init()
    node = SpawnAndDraw()
    try:
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
