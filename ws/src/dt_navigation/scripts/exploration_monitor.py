#!/usr/bin/env python3
"""Exploration completion monitor (+ Nav2 readiness gate) — IMPLEMENTATION_PLAN.md [O-1].

Two modes, both installed as ``ros2 run dt_navigation exploration_monitor.py``:

``--wait-for-nav2`` (readiness gate, used by exploration.launch.py)
    Blocks until (1) ``/<lifecycle_manager>/is_active`` (std_srvs/Trigger, Nav2's
    lifecycle manager) reports success, (2) TF ``map -> base_footprint`` is
    available (slam_toolbox active and publishing ``map -> odom``) and (3) a
    ``/map`` message has been received, then exits 0.  Exits 1 on
    ``--timeout`` (0 = wait forever) or shutdown.  The launch file starts
    explore_lite and the monitor only after this process exits with 0, so no
    fixed sleep is needed.

default (monitor)
    Declares exploration complete and publishes ``/exploration/complete``
    (std_msgs/Bool, RELIABLE + TRANSIENT_LOCAL so late subscribers see it; False
    at start-up, True once) and, if ``call_finalize`` is true, calls
    ``/keyframe_capture/finalize`` (std_srvs/Trigger).

Completion criterion (all durations on the node clock = sim time):

    map received
    AND no NavigateToPose goal ACCEPTED/EXECUTING/CANCELING
        (from ``/navigate_to_pose/_action/status``, transient local)
    AND robot stationary (|v| < stationary_lin_vel, |w| < stationary_ang_vel on /odom)
    AND one of
      (a) explore_lite published ExploreStatus "exploration_complete"
          (``/explore/status``, if explore_lite_msgs is installed) and the
          conditions above held for ``complete_settle_sec``; or
      (b) fallback (older explore_lite without the status topic, or a stuck
          explorer): the conditions above held for ``idle_timeout_sec``, and
          either a navigation goal was seen before or ``startup_grace_sec``
          elapsed since the first map.

    OR (c) stall: a goal was seen, and for ``stall_timeout_sec`` the robot stayed
    stationary while the known map area grew by less than ``stall_min_growth_m2``
    -- *regardless of goal activity*.  This catches the live-lock seen in the
    real simulation: explore_lite keeps re-sending a frontier goal that lies
    within the goal tolerance of the robot (or cannot be reached), every goal
    "succeeds"/aborts immediately, so the action is never idle for
    ``idle_timeout_sec`` although nothing is being explored any more.

On completion the monitor also publishes ``False`` on ``/explore/resume``
(``stop_explore_on_complete``) so explore_lite stops sending goals.

explore_lite sends a new goal every 1 / planner_frequency (2 s) while frontiers
remain, so 20 s of "no goal + not moving" means it has stopped.  The monitor is
safe to start before Nav2/explore: nothing is declared before the map arrives
and the start-up grace period has passed.
"""

from __future__ import annotations

import argparse
import math
import sys
from typing import Optional

import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time

from action_msgs.msg import GoalStatus, GoalStatusArray
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

try:  # newer m-explore-ros2 only
    from explore_lite_msgs.msg import ExploreStatus  # type: ignore
except Exception:  # pragma: no cover - depends on the installed explore_lite
    ExploreStatus = None

ACTIVE_STATES = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
                 GoalStatus.STATUS_CANCELING)

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


def _known_area_m2(msg: OccupancyGrid) -> float:
    import numpy as np

    known = int(np.count_nonzero(np.asarray(msg.data, dtype=np.int8) >= 0))
    return known * msg.info.resolution * msg.info.resolution


class ExplorationMonitor(Node):
    def __init__(self) -> None:
        super().__init__("exploration_monitor")
        p = self.declare_parameter
        p("idle_timeout_sec", 20.0)
        p("complete_settle_sec", 3.0)
        p("startup_grace_sec", 60.0)
        p("stall_timeout_sec", 60.0)
        p("stall_min_growth_m2", 0.5)
        p("stop_explore_on_complete", True)
        p("explore_resume_topic", "/explore/resume")
        p("stationary_lin_vel", 0.02)
        p("stationary_ang_vel", 0.05)
        p("call_finalize", True)
        p("finalize_service", "/keyframe_capture/finalize")
        p("finalize_wait_sec", 30.0)
        p("action_status_topic", "/navigate_to_pose/_action/status")
        p("explore_status_topic", "/explore/status")
        p("odom_topic", "/odom")
        p("map_topic", "/map")
        p("check_period_sec", 1.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.idle_timeout = Duration(seconds=float(g("idle_timeout_sec")))
        self.settle = Duration(seconds=float(g("complete_settle_sec")))
        self.grace = Duration(seconds=float(g("startup_grace_sec")))
        self.stall_timeout = Duration(seconds=float(g("stall_timeout_sec")))
        self.stall_min_growth = float(g("stall_min_growth_m2"))
        self.stop_explore = bool(g("stop_explore_on_complete"))
        self.resume_pub = self.create_publisher(Bool, str(g("explore_resume_topic")), 10)
        self.lin_tol = float(g("stationary_lin_vel"))
        self.ang_tol = float(g("stationary_ang_vel"))
        self.call_finalize = bool(g("call_finalize"))
        self.finalize_wait = float(g("finalize_wait_sec"))

        self.pub = self.create_publisher(Bool, "/exploration/complete", LATCHED)
        self.pub.publish(Bool(data=False))

        self.nav_active = False
        self.goal_seen = False
        self.stationary = False
        self.odom_seen = False
        self.first_map_time: Optional[Time] = None
        self.map_area = 0.0
        self.explore_done_time: Optional[Time] = None
        self.idle_since: Optional[Time] = None
        self.stall_since: Optional[Time] = None   # stationary + no map growth since
        self.stall_ref_area = 0.0
        self.completed = False
        self._finalize_client = None
        self._finalize_future = None
        self._finalize_deadline: Optional[float] = None

        self.create_subscription(GoalStatusArray, str(g("action_status_topic")),
                                 self._on_status, LATCHED)
        self.create_subscription(Odometry, str(g("odom_topic")), self._on_odom, 10)
        self.create_subscription(OccupancyGrid, str(g("map_topic")), self._on_map, LATCHED)
        if ExploreStatus is not None:
            self.create_subscription(ExploreStatus, str(g("explore_status_topic")),
                                     self._on_explore_status, LATCHED)
            src = "explore/status + idle fallback"
        else:
            src = "idle fallback only (explore_lite_msgs not installed)"
        self.timer = self.create_timer(float(g("check_period_sec")), self._check)
        self._last_log = self.get_clock().now()
        self.get_logger().info(
            f"exploration monitor started ({src}); idle_timeout={g('idle_timeout_sec')} s, "
            f"startup_grace={g('startup_grace_sec')} s, call_finalize={self.call_finalize}")

    # ------------------------------------------------------------- callbacks
    def _on_status(self, msg: GoalStatusArray) -> None:
        active = any(s.status in ACTIVE_STATES for s in msg.status_list)
        if active:
            self.goal_seen = True
        self.nav_active = active

    def _on_odom(self, msg: Odometry) -> None:
        t = msg.twist.twist
        v = math.hypot(t.linear.x, t.linear.y)
        self.stationary = v < self.lin_tol and abs(t.angular.z) < self.ang_tol
        self.odom_seen = True

    def _on_map(self, msg: OccupancyGrid) -> None:
        if self.first_map_time is None:
            self.first_map_time = self.get_clock().now()
        self.map_area = _known_area_m2(msg)

    def _on_explore_status(self, msg) -> None:
        status = getattr(msg, "status", "")
        if status == getattr(ExploreStatus, "EXPLORATION_COMPLETE", "exploration_complete"):
            if self.explore_done_time is None:
                self.get_logger().info("explore_lite reports exploration_complete")
            self.explore_done_time = self.get_clock().now()
        elif status in (getattr(ExploreStatus, "EXPLORATION_STARTED", "exploration_started"),
                        getattr(ExploreStatus, "EXPLORATION_IN_PROGRESS",
                                "exploration_in_progress")):
            self.explore_done_time = None

    # ----------------------------------------------------------------- logic
    def _check(self) -> None:
        if self.completed:
            self._poll_finalize()
            return
        now = self.get_clock().now()
        idle = (self.first_map_time is not None and not self.nav_active
                and (self.stationary or not self.odom_seen))
        if idle:
            if self.idle_since is None:
                self.idle_since = now
        else:
            self.idle_since = None
        idle_for = (now - self.idle_since) if self.idle_since is not None else Duration()

        reason = None
        if idle and self.explore_done_time is not None and idle_for >= self.settle:
            reason = "explore_lite reported exploration_complete and the robot is idle"
        elif idle and idle_for >= self.idle_timeout and (
                self.goal_seen or (now - self.first_map_time) >= self.grace):
            reason = (f"no navigation goal and robot stationary for "
                      f"{idle_for.nanoseconds * 1e-9:.0f} s")

        # (c) stall: stationary and the map is not growing, whatever the goal status.
        still = (self.first_map_time is not None and self.odom_seen and self.stationary)
        if not still or (self.map_area - self.stall_ref_area) >= self.stall_min_growth:
            self.stall_since = now if still else None
            self.stall_ref_area = self.map_area
        elif self.stall_since is None:
            self.stall_since = now
        stalled_for = (now - self.stall_since) if self.stall_since is not None else Duration()
        if (reason is None and self.goal_seen and self.stall_timeout.nanoseconds > 0
                and stalled_for >= self.stall_timeout):
            reason = (f"robot stationary and map not growing for "
                      f"{stalled_for.nanoseconds * 1e-9:.0f} s (stalled explorer)")

        if (now - self._last_log) >= Duration(seconds=10.0):
            self._last_log = now
            self.get_logger().info(
                f"map={'yes' if self.first_map_time else 'no'} known={self.map_area:.1f} m2 "
                f"nav_active={self.nav_active} stationary={self.stationary} "
                f"idle_for={idle_for.nanoseconds * 1e-9:.0f} s "
                f"stalled_for={stalled_for.nanoseconds * 1e-9:.0f} s goal_seen={self.goal_seen} "
                f"explore_done={self.explore_done_time is not None}")
        if reason:
            self._complete(reason)

    def _complete(self, reason: str) -> None:
        self.completed = True
        self.pub.publish(Bool(data=True))
        if self.stop_explore:
            self.resume_pub.publish(Bool(data=False))  # explore_lite: stop sending goals
        self.get_logger().info(
            f"EXPLORATION COMPLETE: {reason}; known map area {self.map_area:.1f} m2. "
            "Published /exploration/complete = true")
        if self.call_finalize:
            name = str(self.get_parameter("finalize_service").value)
            self._finalize_client = self.create_client(Trigger, name)
            self._finalize_deadline = self._wall() + self.finalize_wait
            self._poll_finalize()

    @staticmethod
    def _wall() -> float:
        import time

        return time.monotonic()

    def _poll_finalize(self) -> None:
        """Non-blocking: wait for the service, call it once, log the result."""
        c = self._finalize_client
        if c is None:
            return
        if self._finalize_future is None:
            if c.service_is_ready():
                self._finalize_future = c.call_async(Trigger.Request())
            elif self._wall() > self._finalize_deadline:
                self.get_logger().warn(
                    f"{c.srv_name} not available after {self.finalize_wait:.0f} s; "
                    "keyframe capture is finalized by /exploration/complete instead")
                self._finalize_client = None
            return
        if self._finalize_future.done():
            res = self._finalize_future.result()
            if res is not None:
                self.get_logger().info(f"finalize: success={res.success} '{res.message}'")
            self._finalize_client = None


class Nav2ReadyGate(Node):
    """Polls Nav2's lifecycle manager, the map->base TF and /map until all are ready."""

    def __init__(self, lifecycle_manager: str, map_frame: str, base_frame: str) -> None:
        super().__init__("nav2_ready_gate")
        import tf2_ros

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.map_frame, self.base_frame = map_frame, base_frame
        self.client = self.create_client(Trigger, f"/{lifecycle_manager.strip('/')}/is_active")
        self.nav2_active = False
        self.map_ok = False
        self.tf_ok = False
        self._future = None
        self.create_subscription(OccupancyGrid, "/map", self._on_map, LATCHED)
        self.create_timer(1.0, self._tick)
        self._ticks = 0

    def _on_map(self, _msg) -> None:
        self.map_ok = True

    @property
    def ready(self) -> bool:
        return self.nav2_active and self.map_ok and self.tf_ok

    def _tick(self) -> None:
        self._ticks += 1
        self.tf_ok = self.tf_buffer.can_transform(self.map_frame, self.base_frame, Time())
        if self._future is not None and self._future.done():
            res = self._future.result()
            self.nav2_active = bool(res is not None and res.success)
            self._future = None
        if not self.nav2_active and self._future is None and self.client.service_is_ready():
            self._future = self.client.call_async(Trigger.Request())
        if self._ticks % 10 == 0 and not self.ready:
            self.get_logger().info(
                f"waiting: nav2_active={self.nav2_active} map={self.map_ok} "
                f"tf {self.map_frame}->{self.base_frame}={self.tf_ok}")


def _run_gate(args) -> int:
    node = Nav2ReadyGate(args.lifecycle_manager, args.map_frame, args.base_frame)
    import time

    t0 = time.monotonic()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
            if node.ready:
                node.get_logger().info("Nav2 active, map and TF available: starting exploration")
                return 0
            if args.timeout > 0 and time.monotonic() - t0 > args.timeout:
                node.get_logger().error(
                    f"Nav2 not ready after {args.timeout:.0f} s (nav2_active={node.nav2_active} "
                    f"map={node.map_ok} tf={node.tf_ok})")
                return 1
    except (KeyboardInterrupt, ExternalShutdownException):
        return 1
    finally:
        node.destroy_node()
    return 1


def main(argv=None) -> int:
    argv = sys.argv if argv is None else argv
    rclpy.init(args=argv)
    from rclpy.utilities import remove_ros_args

    ap = argparse.ArgumentParser(prog="exploration_monitor.py")
    ap.add_argument("--wait-for-nav2", action="store_true",
                    help="readiness gate: exit 0 once Nav2 is active and map/TF exist")
    ap.add_argument("--lifecycle-manager", default="lifecycle_manager_navigation")
    ap.add_argument("--map-frame", default="map")
    ap.add_argument("--base-frame", default="base_footprint")
    ap.add_argument("--timeout", type=float, default=0.0,
                    help="gate timeout in wall seconds (0 = forever)")
    args = ap.parse_args(remove_ros_args(argv)[1:])
    rc = 0
    try:
        if args.wait_for_nav2:
            rc = _run_gate(args)
        else:
            node = ExplorationMonitor()
            try:
                rclpy.spin(node)
            except (KeyboardInterrupt, ExternalShutdownException):
                pass
            finally:
                node.destroy_node()
    finally:
        rclpy.try_shutdown()
    return rc


if __name__ == "__main__":
    sys.exit(main())
