"""전체 파이프라인: Gazebo 시뮬레이션 + SLAM/Nav2/자율 탐색 + 키프레임 캡처 (+ RViz).

    # GUI (Gazebo 창 + RViz)
    ros2 launch dt_capture_bridge full_pipeline.launch.py

    # headless (GPU 없는 Docker 는 LIBGL_ALWAYS_SOFTWARE=1 필요)
    LIBGL_ALWAYS_SOFTWARE=1 ros2 launch dt_capture_bridge full_pipeline.launch.py \\
        headless:=true session_dir:=/root/sessions/run01 record_bag:=true

    # 탐색 없이 SLAM + Nav2 + 캡처만 (teleop 이나 RViz 2D Goal 로 직접 주행)
    ros2 launch dt_capture_bridge full_pipeline.launch.py explore:=false

포함하는 런치
-------------
    dt_sim_gz/sim.launch.py              gz sim, robot_state_publisher, ros_gz_bridge, 로봇 스폰,
                                         joint_state_broadcaster -> diff_drive_controller
    dt_navigation/exploration.launch.py  slam_toolbox + Nav2 (+ explore_lite, exploration_monitor)
    capture_bridge.launch.py             keyframe_capture_node (+ record_bag)
    rviz2                                headless:=false 이고 rviz:=true 일 때만

robot_state_publisher 는 sim.launch.py 가 이미 띄우므로 여기서 또 띄우지 않는다.

기동 순서
---------
1. t=0: 시뮬레이션, 캡처 브릿지, (RViz).
   캡처 노드와 bag 녹화는 시뮬레이터보다 먼저 떠도 된다(capture_bridge.launch.py 참고).
   먼저 띄워 두면 /tf_static 과 첫 영상부터 bag 에 들어간다.
2. diff_drive_controller spawner 가 종료 코드 0 으로 끝나면(= 컨트롤러 active) 내비게이션 시작.
   sim.launch.py 안에서는 `로봇 스폰 종료 -> joint_state_broadcaster spawner 종료 ->
   diff_drive_controller spawner` 순서로 이어지므로, 이 시점에는 /clock 이 흐르고
   controller_manager 가 살아 있고 `odom -> base_footprint` TF 와 /odom 이 나온다.
   그 전에 Nav2 를 띄우면 lifecycle 전환이 wall-clock 타임아웃(서비스 대기, bond)에 걸릴 수
   있다. 소프트웨어 렌더링에서는 Gazebo 가 뜨는 데만 수십 초가 걸린다.
3. 그 뒤는 exploration.launch.py 가 맡는다: nav2_ready_gate 가 Nav2 active + /map +
   `map -> base_footprint` TF 를 확인한 다음 explore_lite 와 exploration_monitor 를 띄운다.

spawner 가 0 이 아닌 코드로 끝나면 내비게이션을 시작하지 않고 에러를 남긴다.
`wait_for_controllers:=false` 를 주면 이 이벤트를 기다리지 않고 `nav_delay` 초 뒤에 시작한다
(sim.launch.py 의 spawner 이름이 바뀌어 이벤트를 못 잡는 경우의 우회로).

explore:=false 일 때
--------------------
exploration_monitor 는 "목표가 없고 로봇이 멈춰 있는 상태" 가 이어지면 탐색 완료로 보고
/keyframe_capture/finalize 를 부른다. 사람이 직접 주행할 때는 잠깐 멈춘 사이에 세션이 닫혀
버리므로, `monitor:=auto`(기본)는 explore:=false 이면 monitor 도 띄우지 않는다.
이 경우 세션은 Ctrl-C 또는 `ros2 service call /keyframe_capture/finalize std_srvs/srv/Trigger`
로 마감한다.

여기 선언하지 않은 하위 런치 인자(예: `idle_timeout_sec:=40`, `params_file:=...`,
`sync_slop:=0.1`)도 명령줄에 그대로 주면 해당 런치에 전달된다.
"""

import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))

#: sim.launch.py 가 diff_drive_controller spawner 에 붙인 노드 이름. 내비게이션 시작 시점을
#: 이 프로세스의 종료로 잡는다 (test_launch_files.py 가 sim.launch.py 와의 일치를 확인).
DIFF_DRIVE_SPAWNER_NODE_NAME = 'spawner_diff_drive_controller'

#: 각 하위 런치로 넘기는 인자 이름 (같은 이름의 launch configuration 을 그대로 전달)
SIM_ARGS = ('headless', 'world', 'world_name', 'x', 'y', 'yaw', 'fisheye_rate', 'use_sim_time')
CAPTURE_ARGS = ('session_dir', 'record_bag', 'use_sim_time',
                'min_translation_m', 'min_rotation_deg', 'intrinsics_path')
#: exploration.launch.py 로 넘기는 인자 (monitor 는 `auto` 를 풀어서 넘긴다)
EXPLORATION_ARGS = ('use_sim_time', 'explore', 'monitor', 'finalize_on_complete')

_TRUE = ('true', '1', 'yes', 'on')


def _is_true(text):
    return str(text).strip().lower() in _TRUE


def is_diff_drive_spawner(action):
    """launch 액션이 sim.launch.py 의 diff_drive_controller spawner 인지."""
    try:
        node_name = action.node_name  # launch_ros Node: 실행 뒤에는 '/spawner_...' 형태
    except Exception:  # noqa: BLE001 - Node 가 아니거나(AttributeError) 아직 실행 전(RuntimeError)
        return False
    return str(node_name).rsplit('/', 1)[-1] == DIFF_DRIVE_SPAWNER_NODE_NAME


def resolve_monitor(monitor, explore):
    """`monitor` 인자를 'true'/'false' 로 푼다. auto(기본) = explore 를 따라간다."""
    m = str(monitor).strip().lower()
    if m in ('', 'auto'):
        return 'true' if _is_true(explore) else 'false'
    return 'true' if _is_true(m) else 'false'


def make_controller_ready_handler(on_ready):
    """diff_drive_controller spawner 가 0 으로 끝나면 `on_ready` 액션들을 한 번만 실행하는
    OnProcessExit 핸들러를 만든다."""
    state = {'started': False}

    def _on_exit(event, _context):
        if not is_diff_drive_spawner(event.action):
            return None
        if state['started']:
            return None
        if event.returncode != 0:
            return [LogInfo(msg=(
                f'full_pipeline: {DIFF_DRIVE_SPAWNER_NODE_NAME} 가 종료 코드 '
                f'{event.returncode} 로 끝났습니다. 컨트롤러가 active 가 아니므로 '
                '내비게이션/탐색을 시작하지 않습니다 (위 controller_manager 로그 확인).'))]
        state['started'] = True
        return [LogInfo(msg='full_pipeline: diff_drive_controller active -> '
                            '내비게이션/탐색 시작')] + list(on_ready)

    return OnProcessExit(on_exit=_on_exit)


def _launch_setup(context, *args, **kwargs):
    use_sim_time = LaunchConfiguration('use_sim_time')
    headless = _is_true(LaunchConfiguration('headless').perform(context))
    rviz_on = _is_true(LaunchConfiguration('rviz').perform(context))
    explore = LaunchConfiguration('explore').perform(context)
    monitor = resolve_monitor(LaunchConfiguration('monitor').perform(context), explore)
    wait_for_controllers = _is_true(LaunchConfiguration('wait_for_controllers').perform(context))
    nav_delay = max(0.0, float(LaunchConfiguration('nav_delay').perform(context)))

    exploration = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('dt_navigation'), 'launch', 'exploration.launch.py'])),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'explore': explore,
            'monitor': monitor,
            'finalize_on_complete': LaunchConfiguration('finalize_on_complete'),
        }.items(),
    )
    start_nav = [exploration] if nav_delay <= 0.0 else [
        TimerAction(period=nav_delay, actions=[exploration])]

    actions = []
    if wait_for_controllers:
        actions.append(RegisterEventHandler(make_controller_ready_handler(start_nav)))
    else:
        actions.append(LogInfo(msg=f'full_pipeline: wait_for_controllers:=false -> '
                                   f'{nav_delay:.1f}s 뒤 내비게이션 시작'))
        actions.extend(start_nav)

    if not headless and rviz_on:
        actions.append(Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='log',
            arguments=['-d', PathJoinSubstitution(
                [FindPackageShare('dt_robot_description'), 'rviz', 'dt_scanner.rviz'])],
            parameters=[{'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
        ))
    return actions


def generate_launch_description():
    def _forward(names):
        return {n: LaunchConfiguration(n) for n in names}.items()

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('dt_sim_gz'), 'launch', 'sim.launch.py'])),
        launch_arguments=_forward(SIM_ARGS),
    )
    capture = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(_THIS_DIR, 'capture_bridge.launch.py')),
        launch_arguments=_forward(CAPTURE_ARGS),
    )

    return LaunchDescription([
        # ---- 시뮬레이션 (dt_sim_gz/sim.launch.py 와 같은 이름·기본값) ----
        DeclareLaunchArgument('headless', default_value='false',
                              description='true: Gazebo GUI 와 RViz 없이 실행'),
        DeclareLaunchArgument('world', default_value='indoor_apartment.sdf',
                              description='월드 파일 절대경로 또는 dt_sim_gz/worlds 안의 파일명'),
        DeclareLaunchArgument('world_name', default_value='indoor_apartment',
                              description='SDF <world name> (world 를 바꾸면 함께 바꾼다)'),
        DeclareLaunchArgument('x', default_value='0.0', description='스폰 x [m]'),
        DeclareLaunchArgument('y', default_value='-3.0', description='스폰 y [m]'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='스폰 yaw [rad]'),
        DeclareLaunchArgument('fisheye_rate', default_value='10',
                              description='어안 카메라 갱신 주기 [Hz]. GPU 없는 호스트는 2 권장'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='true 이면 모든 노드가 /clock 사용'),
        # ---- 내비게이션 / 탐색 ----
        DeclareLaunchArgument('explore', default_value='true',
                              description='true: explore_lite 자율 탐색. false: SLAM + Nav2 만'),
        DeclareLaunchArgument('monitor', default_value='auto',
                              description='exploration_monitor 실행 여부: auto(= explore 와 같게) '
                                          '| true | false'),
        DeclareLaunchArgument('finalize_on_complete', default_value='true',
                              description='탐색 완료 시 monitor 가 /keyframe_capture/finalize 호출'),
        DeclareLaunchArgument('wait_for_controllers', default_value='true',
                              description='true: diff_drive_controller 가 active 가 된 뒤 '
                                          '내비게이션 시작. false: nav_delay 초 뒤 시작'),
        DeclareLaunchArgument('nav_delay', default_value='0.0',
                              description='내비게이션 시작을 추가로 늦추는 시간 [s, wall]'),
        # ---- 캡처 (capture_bridge.launch.py) ----
        DeclareLaunchArgument('session_dir', default_value='',
                              description='세션 디렉토리. 비우면 ~/dt_sessions/<YYYYmmdd_HHMMSS>'),
        DeclareLaunchArgument('record_bag', default_value='false',
                              description='true 이면 <session_dir>/bag_mcap 에 MCAP 녹화'),
        DeclareLaunchArgument('min_translation_m', default_value='0.3',
                              description='키프레임 이동 임계값 [m]'),
        DeclareLaunchArgument('min_rotation_deg', default_value='15.0',
                              description='키프레임 회전 임계값 [deg]'),
        DeclareLaunchArgument('intrinsics_path', default_value='',
                              description='fisheye_intrinsics.yaml 경로 (비우면 기본 파일)'),
        # ---- 시각화 ----
        DeclareLaunchArgument('rviz', default_value='true',
                              description='headless:=false 일 때 RViz 실행 여부'),
        sim,
        capture,
        OpaqueFunction(function=_launch_setup),
    ])
