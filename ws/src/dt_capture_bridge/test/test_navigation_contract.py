"""dt_navigation 설정 파일의 계약 검증 (Section 2.2 / 2.3, [O-1]).

dt_navigation 의 CMakeLists.txt 에는 테스트 등록이 없어서 이 계약 테스트를 dt_capture_bridge
쪽에 둔다 (full_pipeline.launch.py 가 이 설정들에 직접 의존한다). 파일은 소스 트리에서 읽는다.
"""

import ast
import re

import pytest

from dtcb_helpers import SRC_ROOT

yaml = pytest.importorskip("yaml")

NAV = SRC_ROOT / "dt_navigation"
pytestmark = pytest.mark.skipif(not NAV.is_dir(), reason="dt_navigation 소스가 없음")

# Section 2.3
FOOTPRINT = [[0.21, 0.19], [0.21, -0.19], [-0.21, -0.19], [-0.21, 0.19]]
ROBOT_RADIUS = 0.24


def _load(name):
    with open(NAV / "config" / name, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def _ros_params(node_cfg):
    """`node: {ros__parameters: {...}}` 또는 costmap 의 `ns: {node: {ros__parameters}}`."""
    if "ros__parameters" in node_cfg:
        return node_cfg["ros__parameters"]
    (inner,) = node_cfg.values()
    return inner["ros__parameters"]


def _walk(obj, path=()):
    if isinstance(obj, dict):
        for k, v in obj.items():
            yield path + (k,), v
            yield from _walk(v, path + (k,))


@pytest.fixture(scope="module")
def nav2():
    return _load("nav2_params.yaml")


# --------------------------------------------------------------------------- #
# nav2_params.yaml
# --------------------------------------------------------------------------- #
def test_nav2_has_the_jazzy_node_set_and_no_localization(nav2):
    for node in ("bt_navigator", "controller_server", "planner_server", "behavior_server",
                 "velocity_smoother", "collision_monitor", "local_costmap", "global_costmap"):
        assert node in nav2, node
    # SLAM 이 map -> odom 을 낸다: AMCL / map_server 는 없어야 한다
    assert "amcl" not in nav2 and "map_server" not in nav2
    # Humble 의 recoveries_server 가 아니라 behavior_server
    assert "recoveries_server" not in nav2


def test_every_node_uses_sim_time(nav2):
    for node, cfg in nav2.items():
        assert _ros_params(cfg).get("use_sim_time") is True, f"{node}: use_sim_time"
    # 어디에도 false 로 뒤집힌 곳이 없다
    for path, value in _walk(nav2):
        if path[-1] == "use_sim_time":
            assert value is True, ".".join(path)


def test_stamped_cmd_vel_everywhere_it_applies(nav2):
    """Jazzy 의 enable_stamped_cmd_vel 기본값은 false 다. cmd_vel 을 내거나 받는 모든 노드에
    true 가 있어야 diff_drive_controller(TwistStamped) 까지 타입이 이어진다."""
    velocity_nodes = ["controller_server", "behavior_server", "velocity_smoother",
                      "collision_monitor"]
    if "docking_server" in nav2:
        velocity_nodes.append("docking_server")
    for node in velocity_nodes:
        assert _ros_params(nav2[node]).get("enable_stamped_cmd_vel") is True, node
    for path, value in _walk(nav2):
        if path[-1] == "enable_stamped_cmd_vel":
            assert value is True, ".".join(path)


def test_cmd_vel_chain_ends_on_cmd_vel(nav2):
    # controller/behavior --cmd_vel_nav--> velocity_smoother --cmd_vel_smoothed-->
    # collision_monitor --cmd_vel--> diff_drive_controller (/cmd_vel)
    cm = _ros_params(nav2["collision_monitor"])
    assert cm["cmd_vel_in_topic"] == "cmd_vel_smoothed"
    assert cm["cmd_vel_out_topic"].lstrip("/") == "cmd_vel"


def test_base_frame_is_base_footprint(nav2):
    assert _ros_params(nav2["bt_navigator"])["robot_base_frame"] == "base_footprint"
    assert _ros_params(nav2["local_costmap"])["robot_base_frame"] == "base_footprint"
    assert _ros_params(nav2["global_costmap"])["robot_base_frame"] == "base_footprint"
    assert _ros_params(nav2["behavior_server"])["robot_base_frame"] == "base_footprint"
    assert _ros_params(nav2["collision_monitor"])["base_frame_id"] == "base_footprint"
    # 이름이 무엇이든 "로봇 베이스 프레임" 역할의 파라미터는 전부 base_footprint
    for path, value in _walk(nav2):
        if path[-1] in ("robot_base_frame", "base_frame_id", "base_frame"):
            assert value == "base_footprint", ".".join(path)
    assert _ros_params(nav2["bt_navigator"])["global_frame"] == "map"
    assert _ros_params(nav2["global_costmap"])["global_frame"] == "map"
    assert _ros_params(nav2["local_costmap"])["global_frame"] == "odom"
    assert _ros_params(nav2["collision_monitor"])["odom_frame_id"] == "odom"


def test_footprint_matches_robot(nav2):
    for name in ("local_costmap", "global_costmap"):
        p = _ros_params(nav2[name])
        if "footprint" in p:
            fp = p["footprint"]
            fp = ast.literal_eval(fp) if isinstance(fp, str) else fp
            assert fp == FOOTPRINT, name
            assert "robot_radius" not in p, f"{name}: footprint 와 robot_radius 를 함께 쓰지 않는다"
        else:
            assert p["robot_radius"] == pytest.approx(ROBOT_RADIUS), name


def test_footprint_covers_the_urdf_chassis(nav2):
    """풋프린트는 섀시(0.38 x 0.30)와 바퀴 바깥면(y = 0.17 + 0.02)을 덮어야 한다."""
    src = (SRC_ROOT / "dt_robot_description" / "urdf" / "chassis.xacro").read_text("utf-8")

    def prop(name):
        return float(re.search(rf'<xacro:property name="{name}" value="([-0-9.]+)"', src).group(1))
    half_len = prop("chassis_length") / 2
    half_wid = max(prop("chassis_width") / 2,
                   prop("wheel_separation") / 2 + prop("wheel_width") / 2)
    assert (prop("chassis_length"), prop("chassis_width")) == (0.38, 0.30)
    xs = [abs(p[0]) for p in FOOTPRINT]
    ys = [abs(p[1]) for p in FOOTPRINT]
    assert min(xs) >= half_len and min(ys) >= half_wid
    assert max(xs) <= half_len + 0.05 and max(ys) <= half_wid + 0.05   # 과하게 부풀리지 않음


def test_costmaps_use_the_lidar(nav2):
    for name in ("local_costmap", "global_costmap"):
        p = _ros_params(nav2[name])
        layer = p["obstacle_layer"]
        assert layer["scan"]["topic"] == "/scan"
        assert layer["scan"]["data_type"] == "LaserScan"
        assert "inflation_layer" in p["plugins"]
    g = _ros_params(nav2["global_costmap"])
    assert "static_layer" in g["plugins"] and g["static_layer"]["map_topic"] == "/map"
    assert g["resolution"] == 0.05


def test_doors_are_passable_with_inflation(nav2):
    """문 폭 >= 1.1 m: 문 한가운데(문설주에서 0.55 m)는 내접 반경 밖이어야 하고,
    팽창 비용이 '통과 불가' 수준이면 안 된다."""
    import math
    half_door = 1.1 / 2
    inscribed = min(abs(p[1]) for p in FOOTPRINT)
    assert inscribed < half_door
    for name in ("local_costmap", "global_costmap"):
        infl = _ros_params(nav2[name])["inflation_layer"]
        cost = 252 * math.exp(-infl["cost_scaling_factor"] * (half_door - inscribed))
        if half_door >= infl["inflation_radius"]:
            cost = 0.0
        assert cost < 128, f"{name}: 문 중앙 비용 {cost:.0f}"


def test_planner_allows_unknown_for_frontier_goals(nav2):
    planner = _ros_params(nav2["planner_server"])
    plugin = planner[planner["planner_plugins"][0]]
    assert plugin.get("allow_unknown", True) is True
    assert _ros_params(nav2["global_costmap"]).get("track_unknown_space") is True


def test_velocity_limits_within_controller_limits(nav2):
    ctrl = yaml.safe_load((SRC_ROOT / "dt_robot_description" / "config" /
                           "controllers.yaml").read_text("utf-8"))
    dd = ctrl["/**/diff_drive_controller"]["ros__parameters"]
    vs = _ros_params(nav2["velocity_smoother"])
    assert vs["max_velocity"][0] <= dd["linear.x.max_velocity"]
    assert vs["max_velocity"][2] <= dd["angular.z.max_velocity"]
    assert vs["min_velocity"][0] >= dd["linear.x.min_velocity"]
    follow = _ros_params(nav2["controller_server"])["FollowPath"]
    assert follow["desired_linear_vel"] <= vs["max_velocity"][0]


def test_velocity_smoother_restamps_its_output(nav2):
    # false 면 마지막 입력의 stamp 가 재발행되어 diff_drive_controller 의 cmd_vel_timeout 에
    # 걸린다 (REVIEW_REPORT A-2: "오래된 메시지 무시" 경고의 원인).
    vs = _ros_params(nav2["velocity_smoother"])
    assert vs["stamp_smoothed_velocity_with_smoothing_time"] is True


# --------------------------------------------------------------------------- #
# slam_toolbox_params.yaml
# --------------------------------------------------------------------------- #
def test_slam_toolbox_params():
    p = _load("slam_toolbox_params.yaml")["slam_toolbox"]["ros__parameters"]
    assert p["use_sim_time"] is True
    assert p["map_frame"] == "map"
    assert p["odom_frame"] == "odom"
    assert p["base_frame"] == "base_footprint"
    assert p["scan_topic"] == "/scan"
    assert p["mode"] == "mapping"
    assert p["resolution"] == 0.05
    assert p["do_loop_closing"] is True
    assert p["scan_queue_size"] >= 1
    # LiDAR 사양(0.12 ~ 12.0 m) 안쪽
    assert p["min_laser_range"] >= 0.12 and p["max_laser_range"] <= 12.0
    # map -> odom 을 미래 시각으로 찍어 영상 stamp 의 TF 조회가 외삽되지 않게 한다
    assert p["transform_timeout"] > 0.0


def test_navigation_launch_uses_online_async_and_no_amcl():
    src = (NAV / "launch" / "navigation.launch.py").read_text("utf-8")
    assert "online_async_launch.py" in src
    assert "navigation_launch.py" in src            # nav2_bringup (AMCL/map_server 없는 쪽)
    assert "bringup_launch.py" not in src and "localization_launch.py" not in src
    for arg in ("use_sim_time", "params_file", "slam_params_file"):
        assert f'DeclareLaunchArgument("{arg}"' in src


# --------------------------------------------------------------------------- #
# explore_params.yaml
# --------------------------------------------------------------------------- #
def test_explore_params():
    cfg = _load("explore_params.yaml")
    (params,) = [v["ros__parameters"] for v in cfg.values()]
    assert params["use_sim_time"] is True
    assert params["robot_base_frame"] == "base_footprint"
    assert params["costmap_topic"] == "/map"
    assert params["costmap_updates_topic"] == "/map_updates"
    assert params["visualize"] is True
    assert params["planner_frequency"] == 0.5
    assert params["progress_timeout"] == 30.0
    assert params["min_frontier_size"] == 0.5


def test_exploration_launch_contract():
    src = (NAV / "launch" / "exploration.launch.py").read_text("utf-8")
    declared = set(re.findall(r'DeclareLaunchArgument\(\s*"(\w+)"', src))
    # full_pipeline.launch.py 가 넘기는 인자
    assert {"use_sim_time", "explore", "monitor", "finalize_on_complete"} <= declared
    assert 'package="explore_lite"' in src and 'executable="explore"' in src
    assert "navigation.launch.py" in src
    assert "exploration_monitor.py" in src


def test_exploration_monitor_contract():
    src = (NAV / "scripts" / "exploration_monitor.py").read_text("utf-8")
    assert '"/exploration/complete"' in src
    assert '"/keyframe_capture/finalize"' in src
    assert "from std_msgs.msg import Bool" in src
    assert "from std_srvs.srv import Trigger" in src
    assert '"base_footprint"' in src
    # CMakeLists 가 lib/dt_navigation 에 설치하고, 런치가 그 이름으로 실행한다
    cmake = (NAV / "CMakeLists.txt").read_text("utf-8")
    assert "scripts/exploration_monitor.py" in cmake
    assert src.startswith("#!/usr/bin/env python3")
    import os
    assert os.access(NAV / "scripts" / "exploration_monitor.py", os.X_OK), \
        "install(PROGRAMS) 는 실행 권한을 주지만 소스 트리에서도 실행 가능해야 한다"
