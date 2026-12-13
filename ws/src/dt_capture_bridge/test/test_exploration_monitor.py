"""exploration_monitor.py 의 정체(stall) 완료 판정 단위 테스트 (REVIEW_REPORT A-7).

노드를 spin 하지 않고, 가짜 시계를 끼운 뒤 상태를 직접 넣고 `_check()` 를 호출한다.
"""
import importlib.util

import pytest

from dtcb_helpers import SRC_ROOT

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("nav_msgs.msg")
pytest.importorskip("action_msgs.msg")

from rclpy.parameter import Parameter  # noqa: E402
from rclpy.time import Time  # noqa: E402

TEST_DOMAIN_ID = 97
SCRIPT = SRC_ROOT / "dt_navigation" / "scripts" / "exploration_monitor.py"


@pytest.fixture(scope="module")
def em():
    spec = importlib.util.spec_from_file_location("dt_exploration_monitor", SCRIPT)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def ros_context():
    try:
        rclpy.init(domain_id=TEST_DOMAIN_ID)
    except Exception as e:  # noqa: BLE001
        pytest.skip(f"rclpy.init 실패 (DDS 를 쓸 수 없는 환경): {e!r}")
    yield
    rclpy.try_shutdown()


class _FakeClock:
    def __init__(self):
        self.t = 100.0

    def now(self):
        return Time(nanoseconds=int(round(self.t * 1e9)))


@pytest.fixture
def monitor(em, ros_context):
    try:
        node = _make(em)
    except Exception as e:  # noqa: BLE001
        if "rmw" in repr(e).lower() or "dds" in repr(e).lower():
            pytest.skip(f"노드를 만들 수 없는 환경: {e!r}")
        raise
    clock = _FakeClock()
    node.get_clock = lambda: clock
    node._last_log = clock.now()
    published = []
    node.pub.publish = lambda m: published.append(("complete", m.data))
    node.resume_pub.publish = lambda m: published.append(("resume", m.data))
    # 실제 시뮬레이션에서 본 라이브락 상태: 지도는 있고, 목표는 계속 활성, 로봇은 정지
    node.first_map_time = clock.now()
    node.odom_seen = True
    node.stationary = True
    node.goal_seen = True
    node.nav_active = True
    node.map_area = 50.0
    yield node, clock, published
    node.destroy_node()


def _make(em):
    """call_finalize=False 로 만든다 (ExplorationMonitor.__init__ 은 인자를 받지 않는다)."""
    real_init = em.Node.__init__

    def patched(self, name, **kw):
        kw.setdefault("parameter_overrides", [Parameter("call_finalize", value=False)])
        real_init(self, name, **kw)

    em.Node.__init__ = patched
    try:
        return em.ExplorationMonitor()
    finally:
        em.Node.__init__ = real_init


def _run(node, clock, seconds, step=1.0):
    for _ in range(int(seconds / step)):
        clock.t += step
        node._check()
        if node.completed:
            return True
    return False


def test_known_area(em):
    from nav_msgs.msg import OccupancyGrid

    msg = OccupancyGrid()
    msg.info.resolution = 0.05
    msg.data = [-1] * 10 + [0] * 30 + [100] * 10
    assert em._known_area_m2(msg) == pytest.approx(40 * 0.05 * 0.05)


def test_stall_completes_despite_active_goal(monitor):
    node, clock, published = monitor
    node._check()                                   # 정체 구간 시작
    assert not _run(node, clock, 59.0)
    assert _run(node, clock, 2.0)
    assert ("complete", True) in published
    assert ("resume", False) in published           # explore_lite 정지 요청


def test_map_growth_resets_the_stall_timer(monitor):
    node, clock, _ = monitor
    node._check()
    for _ in range(5):                              # 40 s 마다 0.6 m^2 씩 커진다
        assert not _run(node, clock, 40.0)
        node.map_area += 0.6
    node._check()
    assert not _run(node, clock, 59.0)              # 성장이 멈추면 그때부터 60 s
    assert _run(node, clock, 2.0)


def test_small_growth_does_not_reset(monitor):
    node, clock, _ = monitor
    node._check()
    assert not _run(node, clock, 30.0)
    node.map_area += 0.2                            # stall_min_growth_m2(0.5) 미만
    assert _run(node, clock, 31.0)


def test_motion_resets_the_stall_timer(monitor):
    node, clock, _ = monitor
    node._check()
    assert not _run(node, clock, 50.0)
    node.stationary = False
    assert not _run(node, clock, 30.0)
    node.stationary = True
    assert not _run(node, clock, 59.0)
    assert _run(node, clock, 2.0)


def test_no_stall_before_any_goal(monitor):
    node, clock, _ = monitor
    node.goal_seen = False
    assert not _run(node, clock, 300.0)


def test_stall_disabled_with_zero_timeout(monitor):
    node, clock, _ = monitor
    node.stall_timeout = rclpy.duration.Duration(seconds=0.0)
    assert not _run(node, clock, 300.0)
