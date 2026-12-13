"""런치 파일 검증: import 가능, 선언 인자, 세션 디렉토리 공유, 하위 런치와의 인자 이름 일치,
full_pipeline 의 기동 순서 훅.

런치 파일은 소스 트리에서 직접 로드한다. Gazebo / Nav2 / ROS 그래프는 띄우지 않는다
(마지막 테스트만 `python -c pass` 짜리 가짜 프로세스로 LaunchService 를 한 번 돌린다).
"""

import datetime
import importlib.util
import os
import re
import sys
from pathlib import Path

import pytest

from dtcb_helpers import PKG_ROOT, SRC_ROOT

launch = pytest.importorskip("launch")
launch_ros = pytest.importorskip("launch_ros")

from launch import LaunchContext  # noqa: E402
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,  # noqa: E402
                            OpaqueFunction, RegisterEventHandler, TimerAction)
from launch.utilities import (normalize_to_list_of_substitutions,  # noqa: E402
                              perform_substitutions)
from launch_ros.actions import Node  # noqa: E402

LAUNCH_DIR = PKG_ROOT / "launch"
SIM_LAUNCH = SRC_ROOT / "dt_sim_gz" / "launch" / "sim.launch.py"
EXPLORATION_LAUNCH = SRC_ROOT / "dt_navigation" / "launch" / "exploration.launch.py"


def load_launch_module(path):
    spec = importlib.util.spec_from_file_location("launch_under_test_" + Path(path).stem.replace(
        ".", "_"), str(path))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def declared_args(ld):
    """{이름: 기본값 문자열 또는 None} — LaunchDescription 최상위에 선언된 인자."""
    ctx = LaunchContext()
    out = {}
    for e in ld.entities:
        if isinstance(e, DeclareLaunchArgument):
            out[e.name] = (None if e.default_value is None
                           else perform_substitutions(ctx, e.default_value))
    return out


def declared_in_source(path):
    """소스 텍스트에서 DeclareLaunchArgument 이름을 뽑는다 (의존 패키지가 없어도 동작)."""
    return set(re.findall(r"DeclareLaunchArgument\(\s*['\"](\w+)['\"]", Path(path).read_text("utf-8")))


def perform(ctx, value):
    """문자열 / Substitution / 그 목록을 문자열로 푼다."""
    return perform_substitutions(ctx, normalize_to_list_of_substitutions(value))


def include_args(include, ctx=None):
    ctx = ctx or LaunchContext()
    return {perform(ctx, k): v for k, v in include.launch_arguments}


def include_arg_names(include):
    return set(include_args(include))


def include_target(include):
    """include 가 가리키는 런치 파일 경로 (실제로 로드해서 확인한다)."""
    source = include.launch_description_source
    source.get_launch_description(LaunchContext())   # location 은 로드한 뒤에야 확정된다
    return Path(source.location)


@pytest.fixture(scope="module")
def capture_mod():
    return load_launch_module(LAUNCH_DIR / "capture_bridge.launch.py")


@pytest.fixture(scope="module")
def full_mod():
    return load_launch_module(LAUNCH_DIR / "full_pipeline.launch.py")


@pytest.fixture(scope="module")
def record_mod():
    return load_launch_module(LAUNCH_DIR / "record_bag.launch.py")


# --------------------------------------------------------------------------- #
# 공통
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize("name", ["record_bag.launch.py", "capture_bridge.launch.py",
                                  "full_pipeline.launch.py"])
def test_launch_file_importable_and_installed(name):
    path = LAUNCH_DIR / name
    assert path.is_file()
    ld = load_launch_module(path).generate_launch_description()
    assert isinstance(ld, launch.LaunchDescription)
    # setup.py 는 launch/*.launch.py 를 share/dt_capture_bridge/launch 에 설치한다
    setup_py = (PKG_ROOT / "setup.py").read_text("utf-8")
    assert "glob('launch/*.launch.py')" in setup_py


def test_console_scripts_used_by_launch_are_registered():
    setup_py = (PKG_ROOT / "setup.py").read_text("utf-8")
    for exe in ("keyframe_capture_node", "bag_recorder", "dataset_exporter", "reconstruct_runner"):
        assert re.search(rf"'{exe} = dt_capture_bridge\.{exe}:main'", setup_py), exe


# --------------------------------------------------------------------------- #
# record_bag.launch.py
# --------------------------------------------------------------------------- #
def test_record_bag_args(record_mod):
    args = declared_args(record_mod.generate_launch_description())
    assert args["session_dir"] is None            # 필수 인자 (기본값 없음)
    assert args["use_sim_time"] == "true"
    assert args["extra_topics"] == "" and args["on_exists"] == "backup"


# --------------------------------------------------------------------------- #
# capture_bridge.launch.py
# --------------------------------------------------------------------------- #
def test_capture_bridge_args(capture_mod):
    args = declared_args(capture_mod.generate_launch_description())
    assert set(args) == set(capture_mod.ARGUMENT_NAMES)
    assert {"session_dir", "record_bag", "use_sim_time", "min_translation_m",
            "min_rotation_deg", "intrinsics_path"} <= set(args)
    assert args["use_sim_time"] == "true"
    assert args["record_bag"] == "false"
    assert float(args["min_translation_m"]) == 0.3     # Section 5 Phase 4
    assert float(args["min_rotation_deg"]) == 15.0
    assert float(args["sync_slop"]) == 0.05            # [O-3]
    assert args["session_dir"] == "" and args["intrinsics_path"] == ""


def test_resolve_session_dir(capture_mod, tmp_path, monkeypatch):
    resolve = capture_mod.resolve_session_dir
    now = datetime.datetime(2026, 12, 13, 9, 5, 7)
    home = tmp_path / "home"
    monkeypatch.setenv("HOME", str(home))
    # 기본: ~/dt_sessions/<YYYYmmdd_HHMMSS> (keyframe_capture_node 의 기본값과 같은 규칙)
    assert resolve("", now) == str(home / "dt_sessions" / "20261213_090507")
    assert resolve("   ", now) == resolve("", now)
    assert resolve(None, now) == resolve("", now)
    assert re.fullmatch(r".*/dt_sessions/\d{8}_\d{6}", resolve(""))
    # 명시한 경로: ~, 환경 변수, 상대 경로를 모두 절대 경로로
    assert resolve("~/runs/a") == str(home / "runs" / "a")
    monkeypatch.setenv("DT_ROOT", str(tmp_path / "data"))
    assert resolve("$DT_ROOT/run01") == str(tmp_path / "data" / "run01")
    monkeypatch.chdir(tmp_path)
    assert resolve("rel/run02") == str(Path.cwd() / "rel" / "run02")
    assert resolve("/abs/run03/") == "/abs/run03"
    # 경로를 정할 뿐 만들지는 않는다
    assert not (home / "dt_sessions").exists()
    # 노드의 기본값 규칙과 같은지 (노드 소스에서 확인)
    node_src = (PKG_ROOT / "dt_capture_bridge" / "keyframe_capture_node.py").read_text("utf-8")
    assert '"~", "dt_sessions"' in node_src and '"%Y%m%d_%H%M%S"' in node_src


def test_capture_bridge_shares_one_session_dir(capture_mod, tmp_path, monkeypatch):
    """session_dir 는 OpaqueFunction 이 한 번 확정해서 launch configuration 에 써 넣고,
    노드와 record_bag include 는 둘 다 그 configuration 을 읽는다."""
    monkeypatch.setenv("HOME", str(tmp_path))
    ld = capture_mod.generate_launch_description()
    entities = list(ld.entities)
    opaque = [e for e in entities if isinstance(e, OpaqueFunction)]
    nodes = [e for e in entities if isinstance(e, Node)]
    includes = [e for e in entities if isinstance(e, IncludeLaunchDescription)]
    assert len(opaque) == 1 and len(nodes) == 1 and len(includes) == 1
    # 확정 단계가 소비자들보다 먼저 실행된다
    assert entities.index(opaque[0]) < entities.index(nodes[0]) < entities.index(includes[0])
    # record_bag 은 조건부
    assert includes[0].condition is not None

    ctx = LaunchContext()
    ctx.launch_configurations["session_dir"] = ""
    capture_mod._resolve_session_dir_once(ctx)
    resolved = ctx.launch_configurations["session_dir"]
    assert os.path.isabs(resolved)
    assert re.fullmatch(re.escape(str(tmp_path)) + r"/dt_sessions/\d{8}_\d{6}", resolved)
    # 다시 불러도(이미 절대 경로) 값이 바뀌지 않는다
    capture_mod._resolve_session_dir_once(ctx)
    assert ctx.launch_configurations["session_dir"] == resolved

    # include 가 넘기는 session_dir 는 그 configuration 그대로
    assert perform(ctx, include_args(includes[0], ctx)["session_dir"]) == resolved

    # 명시한 경로도 같은 경로로 정규화
    ctx2 = LaunchContext()
    ctx2.launch_configurations["session_dir"] = str(tmp_path / "x" / ".." / "run01")
    capture_mod._resolve_session_dir_once(ctx2)
    assert ctx2.launch_configurations["session_dir"] == str(tmp_path / "run01")


def test_capture_bridge_include_matches_record_bag_args(capture_mod, record_mod):
    ld = capture_mod.generate_launch_description()
    (include,) = [e for e in ld.entities if isinstance(e, IncludeLaunchDescription)]
    target = include_target(include)
    assert target.name == "record_bag.launch.py" and target.is_file()
    record_args = declared_args(record_mod.generate_launch_description())
    assert include_arg_names(include) <= set(record_args)
    assert "session_dir" in include_arg_names(include)      # 필수 인자를 반드시 넘긴다


def test_capture_node_parameters_exist_in_node(capture_mod):
    """런치가 넘기는 파라미터 이름이 노드가 declare 하는 이름과 같은지."""
    launch_src = (LAUNCH_DIR / "capture_bridge.launch.py").read_text("utf-8")
    node_src = (PKG_ROOT / "dt_capture_bridge" / "keyframe_capture_node.py").read_text("utf-8")
    declared = set(re.findall(r'^\s*p\("(\w+)"', node_src, flags=re.M)) | {"use_sim_time"}
    block = launch_src[launch_src.index("parameters=[{"):launch_src.index("}],")]
    passed = set(re.findall(r"^\s*'(\w+)':", block, flags=re.M))
    assert passed and passed <= declared, passed - declared
    assert {"session_dir", "intrinsics_path", "min_translation_m", "min_rotation_deg",
            "use_sim_time"} <= passed
    assert "executable='keyframe_capture_node'" in launch_src


# --------------------------------------------------------------------------- #
# full_pipeline.launch.py
# --------------------------------------------------------------------------- #
def test_full_pipeline_args(full_mod):
    args = declared_args(full_mod.generate_launch_description())
    assert {"headless", "world", "x", "y", "yaw", "use_sim_time", "session_dir", "record_bag",
            "explore"} <= set(args)
    assert args["headless"] == "false"
    assert args["use_sim_time"] == "true"
    assert args["explore"] == "true"
    assert args["monitor"] == "auto"
    assert args["session_dir"] == ""
    assert float(args["min_translation_m"]) == 0.3 and float(args["min_rotation_deg"]) == 15.0


def test_full_pipeline_defaults_equal_sim_launch_defaults(full_mod):
    if not SIM_LAUNCH.is_file():
        pytest.skip("dt_sim_gz 소스가 없음")
    sim_args = declared_args(load_launch_module(SIM_LAUNCH).generate_launch_description())
    args = declared_args(full_mod.generate_launch_description())
    assert set(full_mod.SIM_ARGS) <= set(sim_args), set(full_mod.SIM_ARGS) - set(sim_args)
    for name in full_mod.SIM_ARGS:
        assert args[name] == sim_args[name], name


def test_full_pipeline_forwards_only_declared_args(full_mod, capture_mod):
    ld = full_mod.generate_launch_description()
    includes = [e for e in ld.entities if isinstance(e, IncludeLaunchDescription)]
    assert len(includes) == 2
    sim_inc, cap_inc = includes
    assert include_arg_names(sim_inc) == set(full_mod.SIM_ARGS)
    assert include_arg_names(cap_inc) == set(full_mod.CAPTURE_ARGS)
    assert {"headless", "world", "x", "y", "yaw", "use_sim_time"} <= set(full_mod.SIM_ARGS)
    assert {"session_dir", "record_bag", "use_sim_time"} <= set(full_mod.CAPTURE_ARGS)
    assert {"explore", "use_sim_time"} <= set(full_mod.EXPLORATION_ARGS)
    # 넘기는 이름은 전부 대상 런치에 선언되어 있어야 한다 (오타는 조용히 무시되기 때문)
    assert set(full_mod.CAPTURE_ARGS) <= set(capture_mod.ARGUMENT_NAMES)
    assert include_target(cap_inc).name == "capture_bridge.launch.py"
    assert include_target(cap_inc).is_file()
    if SIM_LAUNCH.is_file():
        assert set(full_mod.SIM_ARGS) <= declared_in_source(SIM_LAUNCH)
    if EXPLORATION_LAUNCH.is_file():
        assert set(full_mod.EXPLORATION_ARGS) <= declared_in_source(EXPLORATION_LAUNCH)
    # 전달하는 모든 인자는 full_pipeline 자신도 선언한다 (--show-args 에 보이도록)
    own = set(declared_args(ld))
    assert set(full_mod.SIM_ARGS) | set(full_mod.CAPTURE_ARGS) | set(full_mod.EXPLORATION_ARGS) \
        <= own


def test_full_pipeline_does_not_start_a_second_robot_state_publisher():
    for name in ("full_pipeline.launch.py", "capture_bridge.launch.py"):
        src = (LAUNCH_DIR / name).read_text("utf-8")
        assert "package='robot_state_publisher'" not in src
        assert "robot_description.launch.py" not in src
    if SIM_LAUNCH.is_file():   # sim.launch.py 가 띄운다는 전제 확인
        assert "robot_description.launch.py" in SIM_LAUNCH.read_text("utf-8")


def test_spawner_name_hook_matches_sim_launch(full_mod):
    """내비게이션 시작 시점은 sim.launch.py 의 diff_drive spawner 노드 이름에 걸려 있다."""
    if not SIM_LAUNCH.is_file():
        pytest.skip("dt_sim_gz 소스가 없음")
    src = SIM_LAUNCH.read_text("utf-8")
    assert f"name='{full_mod.DIFF_DRIVE_SPAWNER_NODE_NAME}'" in src
    # 그 spawner 가 체인의 마지막(= joint_state_broadcaster 다음)이어야 한다
    assert re.search(r"target_action=joint_state_broadcaster_spawner,\s*"
                     r"on_exit=\[diff_drive_controller_spawner\]", src)


def test_resolve_monitor(full_mod):
    r = full_mod.resolve_monitor
    assert r("auto", "true") == "true"
    assert r("auto", "false") == "false"       # 수동 주행 중 자동 finalize 방지
    assert r("", "True") == "true"
    assert r("true", "false") == "true"        # 명시하면 그대로
    assert r("false", "true") == "false"
    assert r("AUTO", "0") == "false"


class _FakeNode:
    def __init__(self, node_name):
        self._n = node_name

    @property
    def node_name(self):
        if self._n is None:
            raise RuntimeError("cannot access 'node_name' before executing action")
        return self._n


def test_is_diff_drive_spawner(full_mod):
    f = full_mod.is_diff_drive_spawner
    assert f(_FakeNode("/spawner_diff_drive_controller"))
    assert f(_FakeNode("spawner_diff_drive_controller"))
    assert f(_FakeNode("/ns/spawner_diff_drive_controller"))
    assert not f(_FakeNode("/spawner_joint_state_broadcaster"))
    assert not f(_FakeNode("/my_spawner_diff_drive_controller_2"))
    assert not f(_FakeNode(None))          # 아직 실행 전
    assert not f(object())                 # Node 가 아닌 프로세스 (gz sim, bag_recorder)


def _exit_event(action, returncode):
    from launch.events.process import ProcessExited
    return ProcessExited(action=action, name="p", cmd=["p"], cwd=None, env=None, pid=1,
                         returncode=returncode)


def _as_list(result):
    if result is None:
        return []
    return list(result) if isinstance(result, (list, tuple)) else [result]


def test_controller_ready_handler_fires_once_on_success(full_mod):
    sentinel = launch.actions.LogInfo(msg="NAV")
    handler = full_mod.make_controller_ready_handler([sentinel])
    ctx = LaunchContext()
    spawner = _FakeNode("/spawner_diff_drive_controller")
    # 다른 프로세스의 종료는 무시
    assert _as_list(handler.handle(_exit_event(_FakeNode("/spawner_joint_state_broadcaster"), 0),
                                   ctx)) == []
    assert _as_list(handler.handle(_exit_event(object(), 0), ctx)) == []
    # 실패한 spawner: 내비게이션을 시작하지 않는다 (안내만)
    failed = _as_list(handler.handle(_exit_event(spawner, 1), ctx))
    assert sentinel not in failed and len(failed) == 1
    # 성공: 한 번만 시작
    ok = _as_list(handler.handle(_exit_event(spawner, 0), ctx))
    assert sentinel in ok
    assert _as_list(handler.handle(_exit_event(spawner, 0), ctx)) == []


def _setup(full_mod, **overrides):
    ctx = LaunchContext()
    cfg = {"use_sim_time": "true", "headless": "false", "rviz": "true", "explore": "true",
           "monitor": "auto", "finalize_on_complete": "true", "wait_for_controllers": "true",
           "nav_delay": "0.0"}
    cfg.update(overrides)
    ctx.launch_configurations.update(cfg)
    return full_mod._launch_setup(ctx), ctx


def test_rviz_only_when_not_headless(full_mod):
    def rviz_nodes(actions):
        return [a for a in actions if isinstance(a, Node)]
    actions, _ = _setup(full_mod, headless="false")
    assert len(rviz_nodes(actions)) == 1
    src = (LAUNCH_DIR / "full_pipeline.launch.py").read_text("utf-8")
    assert "package='rviz2'" in src and "'dt_scanner.rviz'" in src
    assert (SRC_ROOT / "dt_robot_description" / "rviz" / "dt_scanner.rviz").is_file()
    for headless in ("true", "True", "1"):
        actions, _ = _setup(full_mod, headless=headless)
        assert rviz_nodes(actions) == []
    actions, _ = _setup(full_mod, headless="false", rviz="false")
    assert rviz_nodes(actions) == []


def test_navigation_start_modes(full_mod):
    # 기본: 이벤트 핸들러만 등록하고 내비게이션은 아직 시작하지 않는다
    actions, _ = _setup(full_mod, headless="true")
    assert [type(a) for a in actions] == [RegisterEventHandler]
    # wait_for_controllers:=false -> 바로(또는 nav_delay 뒤) include
    actions, _ = _setup(full_mod, headless="true", wait_for_controllers="false")
    assert sum(isinstance(a, IncludeLaunchDescription) for a in actions) == 1
    assert not any(isinstance(a, RegisterEventHandler) for a in actions)
    actions, _ = _setup(full_mod, headless="true", wait_for_controllers="false", nav_delay="12.5")
    timers = [a for a in actions if isinstance(a, TimerAction)]
    assert len(timers) == 1 and not any(isinstance(a, IncludeLaunchDescription) for a in actions)
    with pytest.raises(ValueError):
        _setup(full_mod, nav_delay="soon")


def test_exploration_include_arguments(full_mod):
    for explore, monitor_in, monitor_out in (("true", "auto", "true"), ("false", "auto", "false"),
                                             ("false", "true", "true")):
        actions, ctx = _setup(full_mod, headless="true", wait_for_controllers="false",
                              explore=explore, monitor=monitor_in)
        (inc,) = [a for a in actions if isinstance(a, IncludeLaunchDescription)]
        passed = {k: perform(ctx, v) for k, v in include_args(inc, ctx).items()}
        assert set(passed) == set(full_mod.EXPLORATION_ARGS)
        assert passed["explore"] == explore
        assert passed["monitor"] == monitor_out
        assert passed["use_sim_time"] == "true"
        assert passed["finalize_on_complete"] == "true"


def test_ordering_hook_with_a_real_launch_service(full_mod, tmp_path):
    """가짜 spawner(`python -c pass`)를 sim.launch.py 와 같은 노드 이름으로 띄우고, 그 종료 뒤에
    on_ready 액션이 실행되는지 실제 LaunchService 로 확인한다. ROS 그래프는 쓰지 않는다."""
    from launch import LaunchDescription, LaunchService
    from launch.actions import ExecuteProcess

    marker = tmp_path / "nav_started"
    other = tmp_path / "other_done"
    order = tmp_path / "order.log"
    code = ("import sys, pathlib, time; time.sleep(float(sys.argv[2])); "
            "open(sys.argv[3], 'a').write(sys.argv[1] + '\\n')")

    def fake(name, delay):
        return Node(executable=sys.executable, name=name, output="log",
                    arguments=["-c", code, name, str(delay), str(order)])

    on_ready = ExecuteProcess(cmd=[sys.executable, "-c",
                                   f"import pathlib; pathlib.Path(r'{marker}').write_text("
                                   f"pathlib.Path(r'{order}').read_text())"], output="log")
    ld = LaunchDescription([
        RegisterEventHandler(full_mod.make_controller_ready_handler([on_ready])),
        fake("spawner_joint_state_broadcaster", 0.0),
        fake(full_mod.DIFF_DRIVE_SPAWNER_NODE_NAME, 0.5),
        ExecuteProcess(cmd=[sys.executable, "-c",
                            f"import pathlib; pathlib.Path(r'{other}').write_text('x')"],
                       output="log"),
    ])
    ls = LaunchService(noninteractive=True)
    ls.include_launch_description(ld)
    try:
        rc = ls.run()
    except Exception as e:  # noqa: BLE001 - 샌드박스에서 프로세스 실행이 막힌 경우
        pytest.skip(f"LaunchService 를 실행할 수 없음: {e!r}")
    assert rc == 0
    assert other.is_file()
    assert marker.is_file(), "diff_drive spawner 종료 뒤 on_ready 가 실행되지 않았다"
    # on_ready 는 spawner 가 끝난 뒤에 실행됐다 (그 시점의 로그에 spawner 가 이미 있다)
    assert full_mod.DIFF_DRIVE_SPAWNER_NODE_NAME in marker.read_text().split()
