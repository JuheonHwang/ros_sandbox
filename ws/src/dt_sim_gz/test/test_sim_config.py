"""dt_sim_gz 설정 계약 검증: bridge.yaml (Section 2.2), 월드, sim.launch.py.

Gazebo 를 띄우지 않는다. 파일은 소스 트리에서 읽는다.
CMakeLists.txt 가 test/test_*.py 를 자동 등록한다 (새 테스트 파일을 추가한 뒤에는
`colcon build --cmake-force-configure` 로 다시 configure 해야 등록된다).
"""

import importlib.util
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

yaml = pytest.importorskip("yaml")

PKG = Path(__file__).resolve().parents[1]
SRC_ROOT = PKG.parent
SIM_LAUNCH = PKG / "launch" / "sim.launch.py"
WORLD = PKG / "worlds" / "indoor_apartment.sdf"

# Section 2.2 + [S-4]: ROS 토픽 -> (ROS 타입, Gazebo 타입). 모두 Gazebo -> ROS.
BRIDGE_TABLE = {
    "/clock": ("rosgraph_msgs/msg/Clock", "gz.msgs.Clock"),
    "/scan": ("sensor_msgs/msg/LaserScan", "gz.msgs.LaserScan"),
    "/imu": ("sensor_msgs/msg/Imu", "gz.msgs.IMU"),
    "/fisheye_front/image_raw": ("sensor_msgs/msg/Image", "gz.msgs.Image"),
    "/fisheye_front/camera_info": ("sensor_msgs/msg/CameraInfo", "gz.msgs.CameraInfo"),
    "/fisheye_rear/image_raw": ("sensor_msgs/msg/Image", "gz.msgs.Image"),
    "/fisheye_rear/camera_info": ("sensor_msgs/msg/CameraInfo", "gz.msgs.CameraInfo"),
}


# --------------------------------------------------------------------------- #
# bridge.yaml
# --------------------------------------------------------------------------- #
@pytest.fixture(scope="module")
def bridge():
    with open(PKG / "config" / "bridge.yaml", "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def test_bridge_table_equals_section_2_2(bridge):
    assert isinstance(bridge, list)
    table = {e["ros_topic_name"]: (e["ros_type_name"], e["gz_type_name"]) for e in bridge}
    assert len(table) == len(bridge), "ros_topic_name 중복"
    assert table == BRIDGE_TABLE


def test_bridge_entries_are_well_formed(bridge):
    for e in bridge:
        assert set(e) == {"ros_topic_name", "gz_topic_name", "ros_type_name", "gz_type_name",
                          "direction"}, e
        assert e["direction"] == "GZ_TO_ROS", e["ros_topic_name"]
        assert e["ros_topic_name"].startswith("/") and e["gz_topic_name"].startswith("/")
        # URDF 의 <topic> 과 이름을 맞춰 두었으므로 양쪽 이름이 같다
        assert e["gz_topic_name"] == e["ros_topic_name"]


def test_bridge_must_carry_clock(bridge):
    clock = [e for e in bridge if e["ros_topic_name"] == "/clock"]
    assert len(clock) == 1
    assert clock[0]["ros_type_name"] == "rosgraph_msgs/msg/Clock"
    assert clock[0]["gz_type_name"] == "gz.msgs.Clock"


def test_bridge_does_not_duplicate_ros2_control_topics(bridge):
    # /cmd_vel, /odom, /joint_states, /tf 는 ros2_control 이 ROS 쪽에서 직접 낸다.
    # 브릿지에도 있으면 발행자가 둘이 된다 (odom TF 가 두 벌).
    names = {e["ros_topic_name"] for e in bridge}
    assert not names & {"/cmd_vel", "/odom", "/joint_states", "/tf", "/tf_static"}


def test_bridge_topics_exist_in_urdf(bridge):
    sensors = SRC_ROOT / "dt_robot_description" / "urdf" / "sensors.xacro"
    if not sensors.is_file():
        pytest.skip("dt_robot_description 소스가 없음")
    src = sensors.read_text("utf-8")
    topics = set(re.findall(r"<(?:topic|camera_info_topic)>([^<]+)</", src))
    expanded = set()
    for t in topics:
        for name in (("front", "rear") if "${name}" in t else ("",)):
            expanded.add("/" + t.replace("${name}", name).lstrip("/"))
    assert expanded == {e["gz_topic_name"] for e in bridge} - {"/clock"}


# --------------------------------------------------------------------------- #
# controller_manager.yaml
# --------------------------------------------------------------------------- #
def test_controller_manager_yaml():
    with open(PKG / "config" / "controller_manager.yaml", "r", encoding="utf-8") as f:
        raw = yaml.safe_load(f)
    (key,) = raw
    assert key.strip("/").split("/")[-1] == "controller_manager"
    params = raw[key]["ros__parameters"]
    assert params["use_sim_time"] is True
    assert params["update_rate"] >= 50
    # diff_drive publish_rate(50 Hz) 보다 느리면 odom 이 그 속도로 나오지 못한다
    ctrl = SRC_ROOT / "dt_robot_description" / "config" / "controllers.yaml"
    if ctrl.is_file():
        with open(ctrl, "r", encoding="utf-8") as f:
            dd = yaml.safe_load(f)["/**/diff_drive_controller"]["ros__parameters"]
        assert params["update_rate"] >= dd["publish_rate"]


# --------------------------------------------------------------------------- #
# world
# --------------------------------------------------------------------------- #
@pytest.fixture(scope="module")
def world():
    return ET.parse(WORLD).getroot().find("world")


def test_world_has_required_system_plugins(world):
    plugins = {p.get("name"): p for p in world.findall("plugin")}
    for name in ("gz::sim::systems::Physics", "gz::sim::systems::UserCommands",
                 "gz::sim::systems::SceneBroadcaster", "gz::sim::systems::Sensors",
                 "gz::sim::systems::Imu"):
        assert name in plugins, name
    assert plugins["gz::sim::systems::Sensors"].find("render_engine").text.strip() == "ogre2"
    # Harmonic 의 플러그인 파일 이름 (Fortress 의 ignition-gazebo-* 가 아님)
    for p in plugins.values():
        assert p.get("filename").startswith("gz-sim-"), p.get("filename")


def test_world_is_lit_and_furnished(world):
    assert len(world.findall("light")) >= 2             # 어두운 방이 없도록 다중 조명
    models = {m.get("name") for m in world.findall("model")}
    assert len(models) >= 4
    visuals = world.findall(".//visual")
    assert len(visuals) >= 30                            # 벽 + 가구 + 장식
    # 단색 회색 벽만 있는 월드가 아니다: 재질 색이 여러 가지
    colours = {v.find("material/diffuse").text.strip() for v in visuals
               if v.find("material/diffuse") is not None}
    assert len(colours) >= 8


def test_world_models_are_static_and_have_collisions(world):
    for m in world.findall("model"):
        static = m.find("static")
        assert static is not None and static.text.strip() in ("true", "1"), m.get("name")
    assert len(world.findall(".//collision")) >= 10      # 벽·가구에 LiDAR/충돌 형상이 있다


def test_world_name_matches_launch_default(world):
    src = SIM_LAUNCH.read_text("utf-8")
    default_name = re.search(r"DeclareLaunchArgument\('world_name', default_value='(\w+)'", src)
    default_file = re.search(r"DeclareLaunchArgument\('world', default_value='([\w.]+)'", src)
    # ros_gz_sim create 는 /world/<name>/create 서비스를 부른다: 이름이 다르면 스폰이 멈춘다
    assert world.get("name") == default_name.group(1)
    assert (PKG / "worlds" / default_file.group(1)).is_file()
    assert default_file.group(1) == WORLD.name


def _boxes(world):
    """월드의 (정적) 박스 충돌체를 (cx, cy, half_x, half_y, z_min, z_max) 로. 회전 없는 것만."""
    out = []
    for model in world.findall("model"):
        mp = [float(v) for v in (model.findtext("pose") or "0 0 0 0 0 0").split()]
        for link in model.findall("link"):
            lp = [float(v) for v in (link.findtext("pose") or "0 0 0 0 0 0").split()]
            for col in link.findall("collision"):
                box = col.find("geometry/box/size")
                if box is None:
                    continue
                cp = [float(v) for v in (col.findtext("pose") or "0 0 0 0 0 0").split()]
                if any(abs(a) > 1e-9 for a in mp[3:] + lp[3:] + cp[3:]):
                    continue
                sx, sy, sz = (float(v) for v in box.text.split())
                cx, cy, cz = (mp[i] + lp[i] + cp[i] for i in range(3))
                out.append((cx, cy, sx / 2, sy / 2, cz - sz / 2, cz + sz / 2))
    return out


def test_default_spawn_pose_is_free_space(world):
    src = SIM_LAUNCH.read_text("utf-8")
    x = float(re.search(r"DeclareLaunchArgument\('x', default_value='([-0-9.]+)'", src).group(1))
    y = float(re.search(r"DeclareLaunchArgument\('y', default_value='([-0-9.]+)'", src).group(1))
    boxes = _boxes(world)
    assert boxes, "박스 충돌체를 하나도 읽지 못함"
    radius = 0.30          # 로봇 외접 반경(0.283) + 여유
    for cx, cy, hx, hy, z0, z1 in boxes:
        if z1 <= 0.01 or z0 >= 0.5:          # 바닥판 / 로봇 위로 지나가는 것(천장, 상인방)
            continue
        dx = max(abs(x - cx) - hx, 0.0)
        dy = max(abs(y - cy) - hy, 0.0)
        assert (dx * dx + dy * dy) ** 0.5 >= radius, \
            f"스폰 위치 ({x}, {y}) 가 충돌체 (중심 {cx:.2f}, {cy:.2f}) 와 겹친다"


# --------------------------------------------------------------------------- #
# sim.launch.py
# --------------------------------------------------------------------------- #
def test_sim_launch_declares_contract_args():
    src = SIM_LAUNCH.read_text("utf-8")
    declared = dict(re.findall(r"DeclareLaunchArgument\('(\w+)', default_value='([^']*)'", src))
    assert {"headless", "world", "x", "y", "yaw", "use_sim_time"} <= set(declared)
    assert declared["headless"] == "false"
    assert declared["use_sim_time"] == "true"


def test_sim_launch_loads_without_gazebo():
    pytest.importorskip("launch")
    pytest.importorskip("launch_ros")
    from launch import LaunchDescription
    from launch.actions import DeclareLaunchArgument
    spec = importlib.util.spec_from_file_location("dt_sim_launch_under_test", str(SIM_LAUNCH))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    ld = mod.generate_launch_description()
    assert isinstance(ld, LaunchDescription)
    names = [e.name for e in ld.entities if isinstance(e, DeclareLaunchArgument)]
    assert {"headless", "world", "world_name", "x", "y", "yaw", "fisheye_rate",
            "use_sim_time"} == set(names)


def test_sim_launch_wiring():
    src = SIM_LAUNCH.read_text("utf-8")
    # headless: 서버 전용 + 자동 실행 + 오프스크린 렌더링
    headless_args = re.search(r"if headless:\s*\n\s*gz_args = f'([^']+)'", src).group(1)
    assert "-s" in headless_args.split() and "-r" in headless_args.split()
    assert "--headless-rendering" in headless_args
    gui_args = re.search(r"else:\s*\n\s*gz_args = f'([^']+)'", src).group(1)
    assert "-s" not in gui_args.split() and "-r" in gui_args.split()
    # 브릿지: bridge.yaml + use_sim_time
    assert "package='ros_gz_bridge'" in src and "executable='parameter_bridge'" in src
    assert "'config_file': os.path.join(pkg_sim, 'config', 'bridge.yaml')" in src
    # 로봇 스폰: robot_description 토픽에서
    assert "package='ros_gz_sim'" in src and "executable='create'" in src
    assert "'-topic', 'robot_description'" in src
    # robot_state_publisher 는 dt_robot_description 의 런치로 (한 번만)
    assert src.count("robot_description.launch.py") == 1
    # 순서: 스폰 종료 -> joint_state_broadcaster -> diff_drive_controller
    assert re.search(r"target_action=spawn_robot,\s*on_exit=\[joint_state_broadcaster_spawner\]",
                     src)
    assert re.search(r"target_action=joint_state_broadcaster_spawner,\s*"
                     r"on_exit=\[diff_drive_controller_spawner\]", src)
    assert "name='spawner_diff_drive_controller'" in src   # full_pipeline.launch.py 가 의존


def test_cmd_vel_and_odom_are_remapped_to_the_contract_names():
    """Section 2.2: 컨트롤러의 ~/cmd_vel -> /cmd_vel, ~/odom -> /odom.
    계획서는 gz_ros2_control 의 <ros><remapping> 을 말하지만, Jazzy 에서 그 방식은 컨트롤러
    로드를 깨뜨려서(ros2_control.xacro 주석) spawner 의 --controller-ros-args 로 건다.
    어느 쪽이든 둘 중 한 곳에는 있어야 한다."""
    launch_src = SIM_LAUNCH.read_text("utf-8")
    xacro = SRC_ROOT / "dt_robot_description" / "urdf" / "ros2_control.xacro"
    xacro_src = re.sub(r"<!--.*?-->", "", xacro.read_text("utf-8"), flags=re.S) \
        if xacro.is_file() else ""
    for topic in ("cmd_vel", "odom"):
        via_spawner = f"/diff_drive_controller/{topic}:=/{topic}" in launch_src
        via_plugin = re.search(rf"<remapping>\s*~?/?(diff_drive_controller/)?{topic}:=/{topic}\s*"
                               r"</remapping>", xacro_src) is not None
        assert via_spawner or via_plugin, topic
    assert "--controller-ros-args" in launch_src


def test_cmake_installs_resources():
    cmake = (PKG / "CMakeLists.txt").read_text("utf-8")
    m = re.search(r"install\(DIRECTORY\s+([^\n]+)\n\s*DESTINATION share/\$\{PROJECT_NAME\}", cmake)
    assert m and set(m.group(1).split()) >= {"worlds", "config", "launch"}
