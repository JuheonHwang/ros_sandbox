"""03. 키 입력 -> 거북이 움직임 시각화

공식 turtle_teleop_key 와 같은 키 매핑으로 거북이를 조종하면서,
키 하나를 눌렀을 때 일어나는 일을 단계별로 화면에 보여준다.

  ① 키보드에서 어떤 바이트가 들어왔나        (teleop_turtle_key.cpp  read())
  ② 그 키가 어떤 속도 값으로 바뀌나          (teleop_turtle_key.cpp  switch(c))
  ③ /turtle1/cmd_vel 로 어떤 Twist 가 나가나  (Publisher)
  ④ turtlesim 이 그 속도로 위치를 어떻게 계산하나 (turtle.cpp  Turtle::update())
  ⑤ /turtle1/pose 로 돌아온 결과               (Subscriber)
  + g/b/v/c/d/e/r/t 는 RotateAbsolute 액션 (Action Client)

실행:  터미널 1) pixi run turtlesim
       터미널 2) pixi run viz
"""
import curses
import locale
import math
import threading
import time
from collections import deque

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from turtlesim.action import RotateAbsolute
from turtlesim.msg import Pose

# ---- 공식 teleop 과 같은 값 (reference/ros_tutorials/turtlesim/tutorials/teleop_turtle_key.cpp) ----
SCALE_LINEAR = 2.0    # L189: declare_parameter("scale_linear", 2.0)
SCALE_ANGULAR = 2.0   # L188: declare_parameter("scale_angular", 2.0)

# 화살표 키는 3바이트 ESC [ A/B/C/D 로 들어온다 (L49-52: KEYCODE_UP = 0x41 ...)
ARROWS = {
    0x41: ('UP', '↑ 전진', 1.0, 0.0),
    0x42: ('DOWN', '↓ 후진', -1.0, 0.0),
    0x43: ('RIGHT', '→ 우회전(시계방향)', 0.0, -1.0),
    0x44: ('LEFT', '← 좌회전(반시계방향)', 0.0, 1.0),
}
# 절대 방향 회전 키 (L242-273) -> RotateAbsolute 액션 목표 각도(rad)
ROTATE_KEYS = {
    'g': 0.0, 't': 0.7854, 'r': 1.5708, 'e': 2.3562,
    'd': 3.1416, 'c': -2.3562, 'v': -1.5708, 'b': -0.7854,
}

WORLD = 11.088889          # turtlesim 창 한 변 길이(m). 시작 위치 5.544445 의 2배
TIMEOUT = 1.0              # turtle.cpp L268: 마지막 명령 후 1초 지나면 속도 0
DT = 0.016                 # turtle_frame.cpp L67: 16ms 마다 update()


def predict(x, y, th, v, w, t=TIMEOUT):
    """(v, w) 로 t초 동안 움직였을 때 도착 위치 (벽에 닿으면 잘림)"""
    if abs(w) < 1e-6:
        nx, ny = x + v * math.cos(th) * t, y + v * math.sin(th) * t
    else:
        nx = x + v / w * (math.sin(th + w * t) - math.sin(th))
        ny = y - v / w * (math.cos(th + w * t) - math.cos(th))
    nth = math.atan2(math.sin(th + w * t), math.cos(th + w * t))
    clamp = lambda a: min(max(a, 0.0), WORLD)  # noqa: E731
    return clamp(nx), clamp(ny), nth


def deg(rad):
    return math.degrees(rad)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class KeyVisualizer(Node):
    def __init__(self):
        super().__init__('key_visualizer')
        self.cmd_pub = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        self.create_subscription(Pose, '/turtle1/pose', self.on_pose, 10)
        self.rotate_client = ActionClient(self, RotateAbsolute, '/turtle1/rotate_absolute')

        self.pose = None
        self.pose_count = 0
        self.trail = deque(maxlen=3000)
        self.event = None          # 마지막 키 이벤트 정보
        self.action_text = '-'
        self.goal_handle = None
        self.log = deque(maxlen=5)

    # ---------- Subscriber ----------
    def on_pose(self, msg: Pose):
        self.pose = msg
        self.pose_count += 1
        if not self.trail or math.hypot(msg.x - self.trail[-1][0], msg.y - self.trail[-1][1]) > 0.08:
            self.trail.append((msg.x, msg.y))

    def add_log(self, text):
        self.log.appendleft(f'{time.strftime("%H:%M:%S")}  {text}')

    def snapshot(self):
        p = self.pose
        return (p.x, p.y, p.theta) if p else None

    # ---------- Publisher ----------
    def send_move(self, raw, name, label, lin, ang):
        twist = Twist()
        twist.linear.x = SCALE_LINEAR * lin
        twist.angular.z = SCALE_ANGULAR * ang
        self.cmd_pub.publish(twist)
        start = self.snapshot()
        self.event = dict(kind='move', raw=raw, name=name, label=label, lin=lin, ang=ang,
                          v=twist.linear.x, w=twist.angular.z, t=time.time(), start=start,
                          goal=predict(*start, twist.linear.x, twist.angular.z) if start else None)
        self.add_log(f'{name:5s} -> cmd_vel  linear.x={twist.linear.x:+.1f}  angular.z={twist.angular.z:+.1f}')

    def send_stop(self, raw):
        self.cmd_pub.publish(Twist())
        self.event = dict(kind='stop', raw=raw, name='SPACE', label='정지 (공식 teleop 에는 없는 키)',
                          lin=0.0, ang=0.0, v=0.0, w=0.0, t=time.time(), start=self.snapshot(), goal=None)
        self.add_log('SPACE -> cmd_vel  0 (정지)')

    # ---------- Action Client ----------
    def send_rotate(self, raw, key, theta):
        self.event = dict(kind='rotate', raw=raw, name=key.upper(), label=f'절대 방향 {deg(theta):.0f}° 로 회전',
                          theta=theta, t=time.time(), start=self.snapshot())
        if not self.rotate_client.server_is_ready():
            self.action_text = '액션 서버 없음 (turtlesim 실행 중인지 확인)'
            return
        goal = RotateAbsolute.Goal()
        goal.theta = theta
        self.action_text = f'목표 {deg(theta):.0f}° 전송...'
        self.add_log(f'{key.upper():5s} -> rotate_absolute 목표 theta={theta:+.4f} rad')
        fut = self.rotate_client.send_goal_async(goal, feedback_callback=self.on_feedback)
        fut.add_done_callback(lambda f: self.on_goal_response(f, theta))

    def on_goal_response(self, fut, theta):
        handle = fut.result()
        if not handle.accepted:
            self.action_text = '목표 거절됨'
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f: self.on_result(f, theta))

    def on_feedback(self, fb):
        self.action_text = f'진행 중  남은 각도 {deg(fb.feedback.remaining):+6.1f}°  (feedback)'

    def on_result(self, fut, theta):
        res = fut.result()
        status = {GoalStatus.STATUS_SUCCEEDED: '완료',
                  GoalStatus.STATUS_CANCELED: '취소됨',
                  GoalStatus.STATUS_ABORTED: '중단됨 (회전 중 cmd_vel 이 들어오면 중단: turtle.cpp L132)'}
        self.action_text = (f'{status.get(res.status, res.status)}  목표 {deg(theta):.0f}°  '
                            f'result.delta={deg(res.result.delta):+.1f}°')
        self.add_log(f'rotate_absolute {status.get(res.status, res.status).split(" ")[0]}')
        self.goal_handle = None

    def cancel_rotate(self, raw):
        self.event = dict(kind='cancel', raw=raw, name='F', label='회전 취소', t=time.time(), start=self.snapshot())
        if self.goal_handle:
            self.goal_handle.cancel_goal_async()
            self.action_text = '취소 요청 보냄'
            self.add_log('F     -> rotate_absolute 취소 요청')
        else:
            self.action_text = '취소할 회전이 없음'


# ======================= 화면(curses) =======================

def read_key(scr):
    """키 하나를 바이트 단위로 읽는다. 화살표는 ESC [ X 세 바이트."""
    c = scr.getch()
    if c == -1:
        return None
    raw = [c]
    if c == 27:
        end = time.time() + 0.03
        while len(raw) < 3 and time.time() < end:
            n = scr.getch()
            if n != -1:
                raw.append(n)
    return raw


class Screen:
    def __init__(self, scr):
        self.scr = scr
        curses.curs_set(0)
        scr.nodelay(True)
        scr.keypad(False)           # 화살표를 curses 가 해석하지 않게 -> 원본 바이트 확인용
        curses.start_color()
        curses.use_default_colors()
        curses.init_pair(1, curses.COLOR_CYAN, -1)     # 제목
        curses.init_pair(2, curses.COLOR_YELLOW, -1)   # 강조 값
        curses.init_pair(3, curses.COLOR_GREEN, -1)    # 거북이
        curses.init_pair(4, curses.COLOR_MAGENTA, -1)  # 예측
        self.TITLE = curses.color_pair(1) | curses.A_BOLD
        self.VAL = curses.color_pair(2) | curses.A_BOLD
        self.TURTLE = curses.color_pair(3) | curses.A_BOLD
        self.PRED = curses.color_pair(4)
        self.DIM = curses.A_DIM
        self.last_event = None

    def put(self, y, x, text, attr=0):
        h, w = self.scr.getmaxyx()
        if 0 <= y < h and x < w:
            try:
                self.scr.addstr(y, x, text[: max(0, w - x - 1)], attr)
            except curses.error:
                pass

    def draw(self, node: KeyVisualizer):
        s = self.scr
        if node.event is not self.last_event:
            # 키를 누르면 화면 구성이 바뀌므로 한 번 전체를 다시 그린다 (잔상 방지)
            self.last_event = node.event
            s.clear()
        else:
            s.erase()
        h, w = s.getmaxyx()
        P = self.put
        y = 0
        P(y, 0, ' 03. 키 입력 -> 거북이 움직임 시각화', self.TITLE)
        P(y, 46, '[q] 종료', self.DIM)
        y += 2
        P(y, 1, '이동   ↑ 전진  ↓ 후진  ← 좌회전  → 우회전   [space] 정지')
        y += 1
        P(y, 1, '회전   e(135°) r(90°) t(45°) / d(180°) [f 취소] g(0°) / c(-135°) v(-90°) b(-45°)')
        y += 2

        p = node.pose
        if p is None:
            P(y, 1, 'turtlesim 의 /turtle1/pose 를 기다리는 중...', self.VAL)
            P(y + 1, 1, '다른 터미널에서  pixi run turtlesim  을 먼저 실행하세요.')
            s.refresh()
            return

        ev = node.event
        if ev is None:
            P(y, 1, '아무 키나 눌러 보세요. (이 터미널에 포커스가 있어야 합니다)', self.VAL)
            y += 2
        else:
            raw_hex = ' '.join(f'{b:02x}' for b in ev['raw'])
            raw_txt = ' '.join('ESC' if b == 27 else chr(b) if 32 <= b < 127 else '?' for b in ev['raw'])
            P(y, 1, '① 키 입력', self.TITLE)
            P(y, 20, f'{ev["name"]}  {ev["label"]}', self.VAL)
            y += 1
            P(y, 20, f'원본 바이트: {raw_hex}  ({raw_txt})')
            P(y + 1, 20, 'teleop_turtle_key.cpp L155 read(), L49-62 KEYCODE_*', self.DIM)
            y += 3

            if ev['kind'] in ('move', 'stop'):
                P(y, 1, '② 키 -> 속도', self.TITLE)
                P(y, 20, f'linear  = {ev["lin"]:+.1f} × scale_linear  {SCALE_LINEAR} = ')
                P(y, 58, f'{ev["v"]:+.1f} m/s', self.VAL)
                P(y + 1, 20, f'angular = {ev["ang"]:+.1f} × scale_angular {SCALE_ANGULAR} = ')
                P(y + 1, 58, f'{ev["w"]:+.1f} rad/s', self.VAL)
                P(y + 2, 20, 'teleop_turtle_key.cpp L226-241, L289-293', self.DIM)
                y += 4
                P(y, 1, '③ 발행 publish', self.TITLE)
                P(y, 20, '/turtle1/cmd_vel  (geometry_msgs/msg/Twist)')
                P(y + 1, 20, f'{{linear: {{x: {ev["v"]:.1f}}}, angular: {{z: {ev["w"]:.1f}}}}}', self.VAL)
                y += 3
                elapsed = time.time() - ev['t']
                P(y, 1, '④ turtlesim 계산', self.TITLE)
                P(y, 20, 'θ += ω·dt ;  x += v·cosθ·dt ;  y += v·sinθ·dt   (dt = 16ms)')
                bar_n = 20
                filled = min(bar_n, int(elapsed / TIMEOUT * bar_n))
                state = '움직이는 중' if elapsed < TIMEOUT and ev['kind'] == 'move' else '정지 (1초 타임아웃)'
                P(y + 1, 20, f'명령 후 {min(elapsed, 9.99):4.2f}s [{"#" * filled}{"." * (bar_n - filled)}] {state}')
                P(y + 2, 20, 'turtle.cpp L120 velocityCallback, L268 타임아웃, L276-282 적분', self.DIM)
                y += 4
            elif ev['kind'] == 'rotate':
                P(y, 1, '② 키 -> 액션', self.TITLE)
                P(y, 20, f'RotateAbsolute.Goal(theta = {ev["theta"]:+.4f} rad = {deg(ev["theta"]):.0f}°)', self.VAL)
                P(y + 1, 20, 'teleop_turtle_key.cpp L242-273, L318 async_send_goal', self.DIM)
                y += 3
                P(y, 1, '③ 액션 서버', self.TITLE)
                P(y, 20, '/turtle1/rotate_absolute  -> turtle.cpp L230-265 (ω = ±1 rad/s 로 회전)')
                y += 2
            else:
                y += 1

        # ⑤ 결과
        P(y, 1, '⑤ 구독 subscribe', self.TITLE)
        P(y, 20, f'/turtle1/pose  (turtlesim/msg/Pose, 수신 {node.pose_count}회)')
        P(y + 1, 20, f'x = {p.x:6.2f}   y = {p.y:6.2f}   θ = {p.theta:+5.2f} rad ({deg(p.theta):+6.1f}°)', self.VAL)
        P(y + 2, 20, f'linear_velocity = {p.linear_velocity:+.2f}   angular_velocity = {p.angular_velocity:+.2f}')
        y += 3
        if ev and ev.get('start'):
            sx, sy, sth = ev['start']
            P(y, 20, f'키 누른 뒤 변화:  Δx = {p.x - sx:+.2f}  Δy = {p.y - sy:+.2f}  Δθ = {deg(wrap(p.theta - sth)):+.1f}°')
            y += 1
            if ev.get('goal'):
                gx, gy, gth = ev['goal']
                P(y, 20, f'1초 후 예측(*):   x = {gx:.2f}  y = {gy:.2f}  θ = {deg(gth):+.1f}°', self.PRED)
                y += 1
        P(y, 20, 'turtle.cpp L302-309 pose_pub_->publish', self.DIM)
        y += 2

        P(y, 1, '액션', self.TITLE)
        P(y, 20, node.action_text)
        y += 2
        P(y, 1, '로그', self.TITLE)
        for i, line in enumerate(node.log):
            P(y + i, 20, line, self.DIM)

        self.draw_map(node, h, w)
        s.refresh()

    def draw_map(self, node, h, w):
        """오른쪽에 turtlesim 창을 ASCII 로 축소해서 그린다 (y 는 위쪽이 +)."""
        left = 88
        mw = min(44, w - left - 3)
        mh = min(mw // 2, h - 4)
        if mw < 16 or mh < 8:
            return
        P = self.put
        to_cell = lambda x, y: (int(round(x / WORLD * (mw - 1))), int(round((1 - y / WORLD) * (mh - 1))))  # noqa: E731
        P(0, left, f'turtlesim 창 ({WORLD:.1f} m x {WORLD:.1f} m)', self.TITLE)
        P(1, left, '+' + '-' * mw + '+')
        for r in range(mh):
            P(2 + r, left, '|' + ' ' * mw + '|')
        P(2 + mh, left, '+' + '-' * mw + '+')
        P(3 + mh, left, '(0,0)', self.DIM)
        P(3 + mh, left + mw - 8, f'x -> {WORLD:.1f}', self.DIM)
        for tx, ty in list(node.trail):
            c, r = to_cell(tx, ty)
            P(2 + r, left + 1 + c, '.', self.DIM)
        ev = node.event
        if ev and ev.get('goal'):
            c, r = to_cell(ev['goal'][0], ev['goal'][1])
            P(2 + r, left + 1 + c, '*', self.PRED)
        p = node.pose
        c, r = to_cell(p.x, p.y)
        # 머리 방향 표시: 한 칸 앞에 방향 문자
        octant = int(round(p.theta / (math.pi / 4))) % 8
        head = '>/^\\</v\\'[octant]
        dc, dr = [(1, 0), (1, -1), (0, -1), (-1, -1), (-1, 0), (-1, 1), (0, 1), (1, 1)][octant]
        if 0 <= c + dc < mw and 0 <= r + dr < mh:
            P(2 + r + dr, left + 1 + c + dc, head, self.TURTLE)
        P(2 + r, left + 1 + c, '@', self.TURTLE)
        P(4 + mh, left, '@ 거북이  > 머리방향  . 지나온 길  * 1초 후 예측', self.DIM)


def main():
    locale.setlocale(locale.LC_ALL, '')
    rclpy.init()
    node = KeyVisualizer()
    def spin():
        try:
            rclpy.spin(node)                   # 콜백(구독/액션 응답)은 별도 스레드에서 처리
        except ExternalShutdownException:      # Ctrl+C 로 종료될 때
            pass

    spin = threading.Thread(target=spin, daemon=True)
    spin.start()

    def loop(scr):
        screen = Screen(scr)
        while rclpy.ok():
            raw = read_key(scr)
            if raw:
                c = raw[0]
                if c == 27 and len(raw) == 3 and raw[1] in (ord('['), ord('O')) and raw[2] in ARROWS:
                    name, label, lin, ang = ARROWS[raw[2]]
                    node.send_move(raw, name, label, lin, ang)
                elif c == ord(' '):
                    node.send_stop(raw)
                elif c < 128 and chr(c).lower() in ROTATE_KEYS:
                    node.send_rotate(raw, chr(c).lower(), ROTATE_KEYS[chr(c).lower()])
                elif c < 128 and chr(c).lower() == 'f':
                    node.cancel_rotate(raw)
                elif c < 128 and chr(c).lower() == 'q':
                    break
            screen.draw(node)
            time.sleep(0.03)

    try:
        curses.wrapper(loop)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
