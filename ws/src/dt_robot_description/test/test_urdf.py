"""dt_robot_description 계약 검증 (IMPLEMENTATION_PLAN.md Section 2.2 ~ 2.4, [F-4]).

- xacro 가 렌더링되는지 (Gazebo 플러그인 없이 / `controller_manager_yaml:=<path>` 와 함께)
- TF 트리와 원점이 Section 2.3 과 정확히 같은지, 광학 프레임의 축 방향이 맞는지
- URDF <-> controllers.yaml 의 조인트 이름·바퀴 치수 일치
- 센서의 토픽/프레임/렌즈 설정, fisheye_intrinsics.yaml 이 Section 2.2 / 2.4 와 같은지

실행 방법
    colcon test --packages-select dt_robot_description        (CMake 가 이 파일을 등록)
    python3 -m pytest ws/src/dt_robot_description/test         (소스 트리에서 직접)

xacro 가 없는 환경(예: pixi)에서는 렌더링이 필요한 테스트만 건너뛴다. 렌더링은 설치본이 아니라
**소스 트리**의 xacro 를 대상으로 한다: `$(find dt_robot_description)` 가 소스 디렉토리를
가리키도록 임시 ament prefix 를 만들어 AMENT_PREFIX_PATH 맨 앞에 넣는다.
"""

import math
import os
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

np = pytest.importorskip("numpy")
yaml = pytest.importorskip("yaml")

PKG = Path(__file__).resolve().parents[1]
SRC_ROOT = PKG.parent
XACRO_FILE = PKG / "urdf" / "dt_robot.urdf.xacro"
SIM_PKG = SRC_ROOT / "dt_sim_gz"
CM_YAML = SIM_PKG / "config" / "controller_manager.yaml"

HALF_PI = 1.57079632679
PI = 3.14159265359

# ---- Section 2.3 (계획서의 숫자를 그대로 옮김) --------------------------------
WHEEL_RADIUS = 0.075
WHEEL_SEPARATION = 0.34
CHASSIS_SIZE = (0.38, 0.30, 0.10)
# child link -> (parent link, joint type, xyz, rpy)
TF_TREE = {
    "base_link": ("base_footprint", "fixed", (0.0, 0.0, 0.075), (0.0, 0.0, 0.0)),
    "left_wheel_link": ("base_link", "continuous", (0.0, 0.17, 0.0), (0.0, 0.0, 0.0)),
    "right_wheel_link": ("base_link", "continuous", (0.0, -0.17, 0.0), (0.0, 0.0, 0.0)),
    "caster_wheel_link": ("base_link", "fixed", None, (0.0, 0.0, 0.0)),   # 위치는 계약에 없음
    "lidar_link": ("base_link", "fixed", (0.0, 0.0, 0.14), (0.0, 0.0, 0.0)),
    "imu_link": ("base_link", "fixed", (0.0, 0.0, 0.06), (0.0, 0.0, 0.0)),
    "cam_rig_link": ("base_link", "fixed", (0.0, 0.0, 0.28), (0.0, 0.0, 0.0)),
    "fisheye_front_link": ("cam_rig_link", "fixed", (0.03, 0.0, 0.0), (0.0, 0.0, 0.0)),
    "fisheye_front_optical_frame": ("fisheye_front_link", "fixed", (0.0, 0.0, 0.0),
                                    (-HALF_PI, 0.0, -HALF_PI)),
    "fisheye_rear_link": ("cam_rig_link", "fixed", (-0.03, 0.0, 0.0), (0.0, 0.0, PI)),
    "fisheye_rear_optical_frame": ("fisheye_rear_link", "fixed", (0.0, 0.0, 0.0),
                                   (-HALF_PI, 0.0, -HALF_PI)),
}
WHEEL_JOINTS = {"left": "left_wheel_joint", "right": "right_wheel_joint"}

# ---- Section 2.4 ---------------------------------------------------------------
SPEC_INTRINSICS = {
    "model": "equidistant", "width": 1024, "height": 1024, "fov_deg": 200.0,
    "fx": 293.354396, "fy": 293.354396, "cx": 512.0, "cy": 512.0,
    "distortion_coeffs": [0.0, 0.0, 0.0, 0.0],
}
CUTOFF_ANGLE = 1.74532925


# --------------------------------------------------------------------------- #
# 렌더링
# --------------------------------------------------------------------------- #
@pytest.fixture(scope="module")
def render(tmp_path_factory):
    """`render(**xacro_args) -> URDF XML 문자열`. xacro 가 없으면 건너뛴다."""
    xacro = pytest.importorskip("xacro", reason="xacro 가 설치되어 있지 않음")
    pytest.importorskip("ament_index_python")
    prefix = tmp_path_factory.mktemp("ament_prefix")
    index = prefix / "share" / "ament_index" / "resource_index" / "packages"
    index.mkdir(parents=True)
    (index / "dt_robot_description").write_text("", encoding="utf-8")
    (prefix / "share" / "dt_robot_description").symlink_to(PKG, target_is_directory=True)

    mp = pytest.MonkeyPatch()
    previous = os.environ.get("AMENT_PREFIX_PATH", "")
    mp.setenv("AMENT_PREFIX_PATH", str(prefix) + (os.pathsep + previous if previous else ""))
    cache = {}

    def _render(**mappings):
        key = tuple(sorted(mappings.items()))
        if key not in cache:
            doc = xacro.process_file(str(XACRO_FILE),
                                     mappings={k: str(v) for k, v in mappings.items()})
            cache[key] = doc.toxml()
        return cache[key]

    yield _render
    mp.undo()


@pytest.fixture(scope="module")
def urdf(render):
    """Gazebo 플러그인 없이 렌더링한 URDF (RViz / robot_state_publisher 만 쓸 때)."""
    return ET.fromstring(render())


@pytest.fixture(scope="module")
def urdf_sim(render):
    """sim.launch.py 처럼 controller_manager_yaml 을 준 URDF."""
    return ET.fromstring(render(controller_manager_yaml=str(CM_YAML)))


# --------------------------------------------------------------------------- #
# 헬퍼
# --------------------------------------------------------------------------- #
def floats(text):
    return tuple(float(v) for v in text.split())


def joints_by_child(root):
    out = {}
    for j in root.findall("joint"):
        origin = j.find("origin")
        out[j.find("child").get("link")] = {
            "name": j.get("name"),
            "type": j.get("type"),
            "parent": j.find("parent").get("link"),
            "xyz": floats(origin.get("xyz", "0 0 0")) if origin is not None else (0.0, 0.0, 0.0),
            "rpy": floats(origin.get("rpy", "0 0 0")) if origin is not None else (0.0, 0.0, 0.0),
            "axis": floats(j.find("axis").get("xyz")) if j.find("axis") is not None else None,
        }
    return out


def rpy_matrix(roll, pitch, yaw):
    """URDF 규약: 고정축 X(roll) -> Y(pitch) -> Z(yaw), R = Rz Ry Rx."""
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def transform_to(root, frame, target="base_link"):
    """T_target_frame (4x4): frame 의 점을 target 좌표로."""
    joints = joints_by_child(root)
    T = np.eye(4)
    link = frame
    while link != target:
        j = joints[link]
        step = np.eye(4)
        step[:3, :3] = rpy_matrix(*j["rpy"])
        step[:3, 3] = j["xyz"]
        T = step @ T
        link = j["parent"]
    return T


def gazebo_sensors(root):
    """{sensor name: (reference link, <sensor> element)}"""
    out = {}
    for gz in root.findall("gazebo"):
        for s in gz.findall("sensor"):
            out[s.get("name")] = (gz.get("reference"), s)
    return out


def text(elem, path):
    found = elem.find(path)
    assert found is not None, f"<{path}> 가 없음"
    return found.text.strip()


def load_controllers():
    with open(PKG / "config" / "controllers.yaml", "r", encoding="utf-8") as f:
        raw = yaml.safe_load(f)
    out = {}
    for key, value in raw.items():
        out[key.strip("/").split("/")[-1]] = value["ros__parameters"]
    return out


# --------------------------------------------------------------------------- #
# 1. 렌더링
# --------------------------------------------------------------------------- #
def test_xacro_renders(render):
    for xml in (render(), render(controller_manager_yaml=str(CM_YAML))):
        root = ET.fromstring(xml)
        assert root.tag == "robot" and root.get("name") == "dt_robot"
        # 치환되지 않고 남은 xacro 문법이 없어야 한다 (주석은 그대로 남으므로 빼고 본다)
        body = re.sub(r"<!--.*?-->", "", xml, flags=re.S)
        assert "xacro:" not in body and "${" not in body and "$(" not in body
        assert len(root.findall("link")) >= 12 and len(root.findall("joint")) >= 11


def test_urdf_is_a_single_tree_rooted_at_base_footprint(urdf):
    links = [ln.get("name") for ln in urdf.findall("link")]
    assert len(links) == len(set(links)), "링크 이름 중복"
    joints = joints_by_child(urdf)
    assert len(joints) == len(urdf.findall("joint")), "한 링크에 부모 조인트가 둘 이상"
    names = [j.get("name") for j in urdf.findall("joint")]
    assert len(names) == len(set(names)), "조인트 이름 중복"
    for child, j in joints.items():
        assert child in links and j["parent"] in links
    roots = [ln for ln in links if ln not in joints]
    assert roots == ["base_footprint"]
    for link in links:                      # 모든 링크가 루트에 닿는다 (순환 없음)
        seen, cur = set(), link
        while cur in joints:
            assert cur not in seen
            seen.add(cur)
            cur = joints[cur]["parent"]
        assert cur == "base_footprint"


# --------------------------------------------------------------------------- #
# 2. TF 체인 (Section 2.3)
# --------------------------------------------------------------------------- #
def test_tf_tree_matches_section_2_3_exactly(urdf):
    joints = joints_by_child(urdf)
    links = {ln.get("name") for ln in urdf.findall("link")}
    assert set(TF_TREE) | {"base_footprint"} == links, \
        f"계약에 없는 링크 또는 빠진 링크: {links ^ (set(TF_TREE) | {'base_footprint'})}"
    for child, (parent, jtype, xyz, rpy) in TF_TREE.items():
        j = joints[child]
        assert j["parent"] == parent, child
        assert j["type"] == jtype, child
        if xyz is not None:
            assert j["xyz"] == pytest.approx(xyz, abs=1e-9), child
        assert j["rpy"] == pytest.approx(rpy, abs=1e-9), child


def test_wheel_joints(urdf):
    joints = joints_by_child(urdf)
    for side, sign in (("left", 1.0), ("right", -1.0)):
        j = joints[f"{side}_wheel_link"]
        assert j["name"] == WHEEL_JOINTS[side]
        assert j["type"] == "continuous"
        assert j["axis"] == pytest.approx((0.0, 1.0, 0.0))      # +회전 = 전진
        assert j["xyz"][1] == pytest.approx(sign * WHEEL_SEPARATION / 2)   # 왼쪽 = +Y (REP-103)


def test_optical_frame_rpy(urdf):
    joints = joints_by_child(urdf)
    for name in ("front", "rear"):
        j = joints[f"fisheye_{name}_optical_frame"]
        assert j["parent"] == f"fisheye_{name}_link"
        assert j["xyz"] == (0.0, 0.0, 0.0)
        assert j["rpy"] == pytest.approx((-HALF_PI, 0.0, -HALF_PI), abs=1e-9)
        # 링크(+X 전방, +Y 좌, +Z 상) -> 광학(+Z 전방, +X 우, +Y 하)
        R = rpy_matrix(*j["rpy"])
        assert np.allclose(R[:, 2], [1, 0, 0], atol=1e-9)    # 광학 z = 링크 +X
        assert np.allclose(R[:, 0], [0, -1, 0], atol=1e-9)   # 광학 x = 링크 -Y (오른쪽)
        assert np.allclose(R[:, 1], [0, 0, -1], atol=1e-9)   # 광학 y = 링크 -Z (아래)


def test_front_optical_frame_looks_forward(urdf):
    T = transform_to(urdf, "fisheye_front_optical_frame", "base_link")
    assert np.allclose(T[:3, 2], [1, 0, 0], atol=1e-9)       # 시선 = base_link +X
    assert np.allclose(T[:3, 0], [0, -1, 0], atol=1e-9)      # 영상 오른쪽 = 로봇 오른쪽(-Y)
    assert np.allclose(T[:3, 1], [0, 0, -1], atol=1e-9)      # 영상 아래 = -Z
    assert np.allclose(T[:3, 3], [0.03, 0.0, 0.28], atol=1e-9)
    assert np.linalg.det(T[:3, :3]) == pytest.approx(1.0)


def test_rear_optical_frame_really_looks_along_minus_x(urdf):
    """fisheye_rear_link (yaw = pi) 와 광학 rpy (-pi/2, 0, -pi/2) 를 합성한 결과."""
    T = transform_to(urdf, "fisheye_rear_optical_frame", "base_link")
    assert np.allclose(T[:3, 2], [-1, 0, 0], atol=1e-9)      # 시선 = base_link -X (후방)
    # 뒤를 보고 서면 오른손 쪽은 로봇의 왼쪽(+Y)
    assert np.allclose(T[:3, 0], [0, 1, 0], atol=1e-9)
    assert np.allclose(T[:3, 1], [0, 0, -1], atol=1e-9)      # 영상 아래 = -Z (뒤집히지 않음)
    assert np.allclose(T[:3, 3], [-0.03, 0.0, 0.28], atol=1e-9)
    assert np.linalg.det(T[:3, :3]) == pytest.approx(1.0)    # 오른손 좌표계 유지


def test_front_rear_rig_geometry(urdf):
    Tf = transform_to(urdf, "fisheye_front_optical_frame", "cam_rig_link")
    Tr = transform_to(urdf, "fisheye_rear_optical_frame", "cam_rig_link")
    # reconstruct_runner 가 검사하는 값: 베이스라인 0.06 m, 상대 회전 180 deg
    assert np.linalg.norm(Tf[:3, 3] - Tr[:3, 3]) == pytest.approx(0.06, abs=1e-9)
    R_rel = Tf[:3, :3].T @ Tr[:3, :3]
    angle = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R_rel) - 1) / 2))))
    assert angle == pytest.approx(180.0, abs=1e-4)
    # 광축은 정반대, 위쪽은 같다 (수직축 둘레로 180 deg)
    assert np.allclose(Tf[:3, 2], -Tr[:3, 2], atol=1e-9)
    assert np.allclose(Tf[:3, 1], Tr[:3, 1], atol=1e-9)
    # 바닥(base_footprint) 기준 카메라 높이 = 0.075 + 0.28
    assert transform_to(urdf, "fisheye_front_optical_frame", "base_footprint")[2, 3] == \
        pytest.approx(0.355)


def test_sensor_frames_are_upright_and_on_the_centre_line(urdf):
    for frame, z in (("lidar_link", 0.14), ("imu_link", 0.06), ("cam_rig_link", 0.28)):
        T = transform_to(urdf, frame, "base_link")
        assert np.allclose(T[:3, :3], np.eye(3), atol=1e-12), frame
        assert np.allclose(T[:3, 3], [0.0, 0.0, z], atol=1e-12), frame


# --------------------------------------------------------------------------- #
# 3. 물리 사양
# --------------------------------------------------------------------------- #
def test_wheel_and_chassis_dimensions(urdf):
    joints = joints_by_child(urdf)
    link = {ln.get("name"): ln for ln in urdf.findall("link")}
    for side in ("left", "right"):
        for kind in ("visual", "collision"):
            cyl = link[f"{side}_wheel_link"].find(f"{kind}/geometry/cylinder")
            assert float(cyl.get("radius")) == pytest.approx(WHEEL_RADIUS), (side, kind)
    separation = joints["left_wheel_link"]["xyz"][1] - joints["right_wheel_link"]["xyz"][1]
    assert separation == pytest.approx(WHEEL_SEPARATION)
    # base_link 는 바퀴 축 높이: 바퀴가 정확히 바닥(z=0)에 닿는다
    assert joints["base_link"]["xyz"][2] == pytest.approx(WHEEL_RADIUS)
    assert joints["left_wheel_link"]["xyz"][2] == 0.0
    box = link["base_link"].find("collision/geometry/box")
    assert floats(box.get("size")) == pytest.approx(CHASSIS_SIZE)
    assert floats(link["base_link"].find("visual/geometry/box").get("size")) == \
        pytest.approx(CHASSIS_SIZE)
    # 섀시 바닥은 지면 위에 떠 있다
    chassis_z = floats(link["base_link"].find("collision/origin").get("xyz"))[2]
    assert WHEEL_RADIUS + chassis_z - CHASSIS_SIZE[2] / 2 > 0.0


def test_caster_touches_the_ground_and_is_low_friction(urdf):
    joints = joints_by_child(urdf)
    link = {ln.get("name"): ln for ln in urdf.findall("link")}
    radius = float(link["caster_wheel_link"].find("collision/geometry/sphere").get("radius"))
    z_in_footprint = WHEEL_RADIUS + joints["caster_wheel_link"]["xyz"][2]
    assert z_in_footprint - radius == pytest.approx(0.0, abs=1e-9)
    assert abs(joints["caster_wheel_link"]["xyz"][0]) <= CHASSIS_SIZE[0] / 2   # 섀시 아래
    mu = {gz.get("reference"): gz for gz in urdf.findall("gazebo") if gz.find("mu1") is not None}
    assert float(mu["caster_wheel_link"].find("mu1").text) <= 0.01
    assert float(mu["left_wheel_link"].find("mu1").text) >= 0.5
    assert float(mu["right_wheel_link"].find("mu1").text) >= 0.5


def test_inertials_are_physical(urdf):
    link = {ln.get("name"): ln for ln in urdf.findall("link")}
    for name, ln in link.items():
        inertial = ln.find("inertial")
        if inertial is None:
            # 관성이 없어도 되는 것은 프레임 전용 링크뿐
            assert name in ("base_footprint", "fisheye_front_optical_frame",
                            "fisheye_rear_optical_frame"), name
            continue
        m = float(inertial.find("mass").get("value"))
        i = inertial.find("inertia")
        ixx, iyy, izz = (float(i.get(k)) for k in ("ixx", "iyy", "izz"))
        assert m > 0 and min(ixx, iyy, izz) > 0, name
        # 삼각 부등식 (실제 강체의 주관성 모멘트가 만족해야 하는 조건)
        assert ixx + iyy >= izz - 1e-12 and iyy + izz >= ixx - 1e-12 and \
            izz + ixx >= iyy - 1e-12, name
    # 섀시: 박스 공식 I = m/12 (b^2 + c^2)
    inertial = link["base_link"].find("inertial")
    m = float(inertial.find("mass").get("value"))
    L, W, H = CHASSIS_SIZE
    i = inertial.find("inertia")
    assert float(i.get("ixx")) == pytest.approx(m / 12 * (W * W + H * H))
    assert float(i.get("iyy")) == pytest.approx(m / 12 * (L * L + H * H))
    assert float(i.get("izz")) == pytest.approx(m / 12 * (L * L + W * W))
    # 바퀴: 축(y) 둘레 I = m r^2 / 2
    w = link["left_wheel_link"].find("inertial")
    mw = float(w.find("mass").get("value"))
    assert float(w.find("inertia").get("iyy")) == pytest.approx(mw * WHEEL_RADIUS**2 / 2)


# --------------------------------------------------------------------------- #
# 4. ros2_control <-> controllers.yaml
# --------------------------------------------------------------------------- #
def test_controllers_yaml_matches_contract():
    c = load_controllers()
    assert set(c) == {"joint_state_broadcaster", "diff_drive_controller"}
    assert c["joint_state_broadcaster"]["type"] == "joint_state_broadcaster/JointStateBroadcaster"
    dd = c["diff_drive_controller"]
    assert dd["type"] == "diff_drive_controller/DiffDriveController"
    assert dd["wheel_radius"] == WHEEL_RADIUS
    assert dd["wheel_separation"] == WHEEL_SEPARATION
    assert dd["left_wheel_names"] == [WHEEL_JOINTS["left"]]
    assert dd["right_wheel_names"] == [WHEEL_JOINTS["right"]]
    # Section 2.2 / 2.3: odom -> base_footprint TF 를 컨트롤러가 낸다
    assert dd["odom_frame_id"] == "odom"
    assert dd["base_frame_id"] == "base_footprint"
    assert dd["enable_odom_tf"] is True
    assert dd.get("open_loop", False) is False
    assert dd["publish_rate"] > 0 and dd["cmd_vel_timeout"] > 0
    for mult in ("wheel_separation_multiplier", "left_wheel_radius_multiplier",
                 "right_wheel_radius_multiplier"):
        assert dd.get(mult, 1.0) == 1.0
    # /cmd_vel 은 TwistStamped: 스탬프 없는 Twist 로 되돌리는 설정이 있으면 안 된다
    assert dd.get("use_stamped_vel", True) is True
    for name, params in c.items():
        assert params.get("use_sim_time") is True, name


def test_urdf_and_controllers_yaml_agree(urdf):
    dd = load_controllers()["diff_drive_controller"]
    joints = {j.get("name"): j for j in urdf.findall("joint")}
    by_child = joints_by_child(urdf)
    link = {ln.get("name"): ln for ln in urdf.findall("link")}
    for name in dd["left_wheel_names"] + dd["right_wheel_names"]:
        assert name in joints, f"controllers.yaml 의 {name} 이 URDF 에 없음"
        assert joints[name].get("type") == "continuous"
    left = joints[dd["left_wheel_names"][0]]
    right = joints[dd["right_wheel_names"][0]]
    y_left = floats(left.find("origin").get("xyz"))[1]
    y_right = floats(right.find("origin").get("xyz"))[1]
    assert y_left > 0 > y_right, "left/right 가 뒤바뀌면 회전 방향이 반대가 된다"
    assert y_left - y_right == pytest.approx(dd["wheel_separation"])
    for j in (left, right):
        cyl = link[j.find("child").get("link")].find("collision/geometry/cylinder")
        assert float(cyl.get("radius")) == pytest.approx(dd["wheel_radius"])
    # 컨트롤러의 base 프레임은 URDF 의 루트 링크
    assert dd["base_frame_id"] in link
    assert dd["base_frame_id"] not in by_child


@pytest.mark.parametrize("which", ["urdf", "urdf_sim"])
def test_ros2_control_block(which, request):
    root = request.getfixturevalue(which)
    (rc,) = root.findall("ros2_control")
    assert rc.get("type") == "system"
    assert text(rc, "hardware/plugin") == "gz_ros2_control/GazeboSimSystem"
    dd = load_controllers()["diff_drive_controller"]
    rc_joints = {j.get("name"): j for j in rc.findall("joint")}
    assert set(rc_joints) == set(dd["left_wheel_names"] + dd["right_wheel_names"])
    for name, j in rc_joints.items():
        assert [c.get("name") for c in j.findall("command_interface")] == ["velocity"], name
        assert {s.get("name") for s in j.findall("state_interface")} == {"position", "velocity"}


def _gz_control_plugins(root):
    return [p for gz in root.findall("gazebo") for p in gz.findall("plugin")
            if "ros2_control" in p.get("filename", "")]


def test_gazebo_plugin_only_with_controller_manager_yaml(urdf, urdf_sim, render):
    # 인자 없이: 플러그인 없음 (RViz 로 URDF 만 볼 때 Gazebo 의존이 생기지 않는다)
    assert _gz_control_plugins(urdf) == []
    assert "gz_ros2_control-system" not in render()
    # sim.launch.py 처럼 경로를 주면 플러그인 1개
    (plugin,) = _gz_control_plugins(urdf_sim)
    assert plugin.get("filename") == "gz_ros2_control-system"
    assert plugin.get("name") == "gz_ros2_control::GazeboSimROS2ControlPlugin"
    assert text(plugin, "parameters") == str(CM_YAML)
    # 플러그인 블록 말고는 두 렌더링이 같아야 한다 (링크/조인트/센서가 달라지면 안 됨)
    for tag in ("link", "joint"):
        assert [e.get("name") for e in urdf.findall(tag)] == \
            [e.get("name") for e in urdf_sim.findall(tag)]
    assert set(gazebo_sensors(urdf)) == set(gazebo_sensors(urdf_sim))


def test_controller_manager_yaml_for_the_plugin():
    """플러그인에 넘기는 파일: controller_manager 파라미터만, 경로에 'robot_description' 없음
    (Jazzy controller_manager 가 그 문자열이 든 인자를 걸러내 컨트롤러 로드가 실패한다 —
    dt_sim_gz/config/controller_manager.yaml 상단 주석)."""
    if not CM_YAML.is_file():
        pytest.skip("dt_sim_gz 소스가 없음")
    assert "robot_description" not in CM_YAML.relative_to(SRC_ROOT).as_posix()
    with open(CM_YAML, "r", encoding="utf-8") as f:
        raw = yaml.safe_load(f)
    (key,) = raw
    assert key.strip("/").split("/")[-1] == "controller_manager"
    params = raw[key]["ros__parameters"]
    assert params["update_rate"] >= 50
    assert params["use_sim_time"] is True
    # 컨트롤러 정의는 여기가 아니라 controllers.yaml (spawner 의 --param-file)
    assert set(params) <= {"update_rate", "use_sim_time"}
    sim_launch = (SIM_PKG / "launch" / "sim.launch.py").read_text("utf-8")
    assert "'controller_manager.yaml'" in sim_launch and "controller_manager_yaml" in sim_launch
    assert "'controllers.yaml'" in sim_launch and "--param-file" in sim_launch


# --------------------------------------------------------------------------- #
# 5. 센서 (Section 2.2 ~ 2.4, [S-3])
# --------------------------------------------------------------------------- #
def test_expected_sensors_exist(urdf):
    sensors = gazebo_sensors(urdf)
    assert {s.get("type") for _, s in sensors.values()} == {"gpu_lidar", "imu", "wideanglecamera"}
    assert len(sensors) == 4
    links = {ln.get("name") for ln in urdf.findall("link")}
    for name, (ref, s) in sensors.items():
        assert ref in links, name
        assert text(s, "gz_frame_id") in links, name
        assert text(s, "always_on") in ("true", "1"), name


def test_lidar_sensor(urdf):
    (ref, s), = [v for v in gazebo_sensors(urdf).values() if v[1].get("type") == "gpu_lidar"]
    assert ref == "lidar_link"
    assert "/" + text(s, "topic").lstrip("/") == "/scan"
    assert text(s, "gz_frame_id") == "lidar_link"          # LaserScan.header.frame_id
    assert float(text(s, "update_rate")) == 10.0
    h = s.find("lidar/scan/horizontal")
    assert int(text(h, "samples")) == 720
    assert float(text(h, "max_angle")) - float(text(h, "min_angle")) == \
        pytest.approx(2 * math.pi, abs=1e-6)                # 360 deg
    assert float(text(s, "lidar/range/min")) == 0.12
    assert float(text(s, "lidar/range/max")) == 12.0
    v = s.find("lidar/scan/vertical")
    assert v is None or int(text(v, "samples")) == 1        # 2D


def test_imu_sensor(urdf):
    (ref, s), = [v for v in gazebo_sensors(urdf).values() if v[1].get("type") == "imu"]
    assert ref == "imu_link"
    assert "/" + text(s, "topic").lstrip("/") == "/imu"
    assert text(s, "gz_frame_id") == "imu_link"
    assert float(text(s, "update_rate")) == 50.0


@pytest.mark.parametrize("name", ["front", "rear"])
def test_fisheye_sensor(urdf, name):
    ref, s = gazebo_sensors(urdf)[f"fisheye_{name}"]
    assert s.get("type") == "wideanglecamera"
    # Gazebo 센서는 자기 링크의 +X 를 본다: 광학 프레임이 아니라 *_link 에 붙어야 한다
    assert ref == f"fisheye_{name}_link"
    # 대신 메시지의 frame_id 는 광학 프레임
    assert text(s, "gz_frame_id") == f"fisheye_{name}_optical_frame"
    assert "/" + text(s, "topic").lstrip("/") == f"/fisheye_{name}/image_raw"
    assert "/" + text(s, "camera/camera_info_topic").lstrip("/") == f"/fisheye_{name}/camera_info"
    assert float(text(s, "update_rate")) == 10.0
    assert int(text(s, "camera/image/width")) == 1024
    assert int(text(s, "camera/image/height")) == 1024
    lens = s.find("camera/lens")
    assert text(lens, "type") == "equidistant"
    assert float(text(lens, "cutoff_angle")) == CUTOFF_ANGLE
    assert int(text(lens, "env_texture_size")) == 512
    # 수평 화각 = 2 x cutoff = 200 deg, 영상 가장자리에 맞춤
    assert float(text(s, "camera/horizontal_fov")) == pytest.approx(2 * CUTOFF_ANGLE, abs=1e-6)
    scale = lens.find("scale_to_hfov")
    assert scale is None or scale.text.strip() in ("true", "1")
    assert text(s, "camera/image/format").upper() in ("R8G8B8", "RGB_INT8")
    assert float(text(s, "camera/clip/near")) < 0.1


def test_front_and_rear_cameras_are_identical_except_for_names(urdf):
    sensors = gazebo_sensors(urdf)

    def canon(name):
        xml = ET.tostring(sensors[f"fisheye_{name}"][1], encoding="unicode")
        return re.sub(r"\s+", "", xml.replace(name, "X"))
    assert canon("front") == canon("rear")


def test_sensor_topics_match_bridge_yaml(urdf):
    bridge = SIM_PKG / "config" / "bridge.yaml"
    if not bridge.is_file():
        pytest.skip("dt_sim_gz 소스가 없음")
    with open(bridge, "r", encoding="utf-8") as f:
        entries = yaml.safe_load(f)
    bridged = {e["gz_topic_name"] for e in entries} - {"/clock"}
    urdf_topics = set()
    for _, s in gazebo_sensors(urdf).values():
        urdf_topics.add("/" + text(s, "topic").lstrip("/"))
        info = s.find("camera/camera_info_topic")
        if info is not None:
            urdf_topics.add("/" + info.text.strip().lstrip("/"))
    assert urdf_topics == bridged


# --------------------------------------------------------------------------- #
# 6. fisheye_intrinsics.yaml (Section 2.4)
# --------------------------------------------------------------------------- #
def load_intrinsics():
    with open(PKG / "config" / "fisheye_intrinsics.yaml", "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def test_fisheye_intrinsics_equal_section_2_4():
    data = load_intrinsics()
    assert list(data) == ["fisheye_camera"]
    cam_all = dict(data["fisheye_camera"])
    # valid_fov_deg: 계획서 2.4 에는 없는 추가 항목. Gazebo Harmonic wideanglecamera 가
    # <cutoff_angle> 을 무시하고 180 deg 에서 영상을 자르기 때문에 유효 영역만 따로 적는다.
    valid_fov = cam_all.pop("valid_fov_deg")
    assert 0.0 < valid_fov <= 180.0 < cam_all["fov_deg"]
    assert cam_all == SPEC_INTRINSICS
    cam = data["fisheye_camera"]
    assert isinstance(cam["width"], int) and isinstance(cam["height"], int)
    assert len(cam["distortion_coeffs"]) == 4


def test_fisheye_intrinsics_are_self_consistent():
    cam = load_intrinsics()["fisheye_camera"]
    half_fov = math.radians(cam["fov_deg"]) / 2
    assert half_fov == pytest.approx(CUTOFF_ANGLE, abs=1e-8)
    # fx = (width / 2) / (fov_rad / 2). 정확한 값은 293.3543911...; 계획서의 293.354396 은
    # 마지막 자리가 4.9e-6 px 다르다(무해). 그래서 1e-5 로 비교한다.
    exact = (cam["width"] / 2) / half_fov
    assert cam["fx"] == pytest.approx(exact, abs=1e-5)
    assert cam["fy"] == cam["fx"]
    assert cam["cx"] == cam["width"] / 2 and cam["cy"] == cam["height"] / 2
    # 100 deg 광선은 영상 가장자리(512 px)에 떨어진다
    assert cam["fx"] * half_fov == pytest.approx(cam["width"] / 2, abs=1e-3)


def test_intrinsics_agree_with_gazebo_lens(urdf):
    cam = load_intrinsics()["fisheye_camera"]
    for name in ("front", "rear"):
        _, s = gazebo_sensors(urdf)[f"fisheye_{name}"]
        assert int(text(s, "camera/image/width")) == cam["width"]
        assert int(text(s, "camera/image/height")) == cam["height"]
        cutoff = float(text(s, "camera/lens/cutoff_angle"))
        assert math.degrees(2 * cutoff) == pytest.approx(cam["fov_deg"], abs=1e-5)
        assert text(s, "camera/lens/type") == cam["model"]
        # Gazebo 의 scale_to_hfov: hfov/2 가 영상 반폭에 대응 -> f = (w/2) / (hfov/2)
        hfov = float(text(s, "camera/horizontal_fov"))
        assert (cam["width"] / 2) / (hfov / 2) == pytest.approx(cam["fx"], abs=1e-3)


# --------------------------------------------------------------------------- #
# 7. 패키지 구성
# --------------------------------------------------------------------------- #
def test_robot_description_launch_declares_args():
    src = (PKG / "launch" / "robot_description.launch.py").read_text("utf-8")
    declared = set(re.findall(r"DeclareLaunchArgument\(\s*'(\w+)'", src))
    assert {"use_sim_time", "controller_manager_yaml"} <= declared
    assert "package='robot_state_publisher'" in src
    assert "dt_robot.urdf.xacro" in src and "controller_manager_yaml:=" in src
    assert "'use_sim_time': ParameterValue(use_sim_time, value_type=bool)" in src


def test_cmake_installs_resources_and_registers_this_test():
    cmake = (PKG / "CMakeLists.txt").read_text("utf-8")
    m = re.search(r"install\(DIRECTORY\s+([^\n]+)\n\s*DESTINATION share/\$\{PROJECT_NAME\}", cmake)
    assert m and set(m.group(1).split()) >= {"urdf", "config", "launch", "rviz"}
    assert "ament_add_pytest_test(test_urdf test/test_urdf.py)" in cmake
    for rel in ("urdf/dt_robot.urdf.xacro", "urdf/chassis.xacro", "urdf/sensors.xacro",
                "urdf/ros2_control.xacro", "config/controllers.yaml",
                "config/fisheye_intrinsics.yaml", "launch/robot_description.launch.py",
                "rviz/dt_scanner.rviz"):
        assert (PKG / rel).is_file(), rel


def test_rviz_config_shows_the_contract_topics():
    with open(PKG / "rviz" / "dt_scanner.rviz", "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    vm = cfg["Visualization Manager"]
    assert vm["Global Options"]["Fixed Frame"] == "map"
    displays = vm["Displays"]
    classes = [d["Class"].split("/")[-1] for d in displays]
    for needed in ("TF", "RobotModel", "LaserScan", "Map", "Path", "MarkerArray", "Image"):
        assert needed in classes, needed

    def topics(obj):
        if isinstance(obj, dict):
            for k, v in obj.items():
                if k in ("Topic", "Update Topic", "Description Topic") and isinstance(v, dict):
                    yield v.get("Value")
                yield from topics(v)
        elif isinstance(obj, list):
            for item in obj:
                yield from topics(item)
    shown = set(topics(displays))
    for topic in ("/scan", "/map", "/scan_coverage/markers", "/fisheye_front/image_raw",
                  "/fisheye_rear/image_raw", "/global_costmap/costmap", "/local_costmap/costmap",
                  "/robot_description"):
        assert topic in shown, topic
