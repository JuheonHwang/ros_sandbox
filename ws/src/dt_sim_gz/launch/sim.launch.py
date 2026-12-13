"""Gazebo Harmonic 시뮬레이션 + 로봇 스폰 + ros2_control 컨트롤러 기동.

실행 순서: gz sim -> (robot_state_publisher, ros_gz_bridge, create) ->
          create 종료 -> joint_state_broadcaster spawner 종료 -> diff_drive_controller spawner

인자:
  headless     true 이면 GUI 없이 서버만 실행 (gz sim -s -r --headless-rendering)
  world        월드 파일 경로 또는 dt_sim_gz/worlds 안의 파일명 (기본 indoor_apartment.sdf)
  world_name   SDF 의 <world name=...> (기본 indoor_apartment) - create 가 /world/<name>/create 서비스를 찾는 데 사용
  x, y, yaw    로봇 스폰 pose (기본 0.0, -3.0, 0.0 : 복도 중앙의 빈 공간)
  fisheye_rate 어안 카메라 갱신 주기 [Hz] (기본 10, GPU 없는 호스트는 2 권장)
  use_sim_time 기본 true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _launch_setup(context, *args, **kwargs):
    pkg_sim = get_package_share_directory('dt_sim_gz')
    pkg_desc = get_package_share_directory('dt_robot_description')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    use_sim_time = LaunchConfiguration('use_sim_time')
    headless = LaunchConfiguration('headless').perform(context).lower() in ('true', '1', 'yes')

    world = LaunchConfiguration('world').perform(context)
    if not os.path.isabs(world):
        world = os.path.join(pkg_sim, 'worlds', world)

    # 월드가 참조하는 모델/리소스 검색 경로 (월드·로봇 share 디렉토리 추가)
    resource_env = [
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(pkg_sim, 'worlds')),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(pkg_desc)),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(pkg_sim)),
    ]

    # headless: 서버 전용(-s) + 오프스크린 렌더링(EGL). GPU 가 없으면 컨테이너에
    # LIBGL_ALWAYS_SOFTWARE=1 을 주거나 xvfb-run 으로 감싸야 할 수 있다.
    if headless:
        gz_args = f'-s -r -v 2 --headless-rendering {world}'
    else:
        gz_args = f'-r -v 2 {world}'

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items(),
    )

    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_desc, 'launch', 'robot_description.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'controller_manager_yaml': os.path.join(pkg_sim, 'config', 'controller_manager.yaml'),
            'fisheye_rate': LaunchConfiguration('fisheye_rate'),
        }.items(),
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        parameters=[{
            'config_file': os.path.join(pkg_sim, 'config', 'bridge.yaml'),
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
        }],
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_dt_robot',
        output='screen',
        arguments=[
            '-world', LaunchConfiguration('world_name'),
            '-topic', 'robot_description',
            '-name', 'dt_robot',
            '-allow_renaming', 'false',
            '-x', LaunchConfiguration('x'),
            '-y', LaunchConfiguration('y'),
            '-z', '0.02',
            '-Y', LaunchConfiguration('yaw'),
        ],
    )

    # controller_manager 는 gz_ros2_control 플러그인이 로봇 스폰 후에야 생기므로 timeout 을 넉넉히 준다.
    spawner_common = ['--controller-manager', '/controller_manager',
                      '--controller-manager-timeout', '120']
    # 컨트롤러 타입/파라미터는 spawner 가 직접 넘긴다 (controllers.yaml 상단 주석 참고)
    controllers_yaml = os.path.join(pkg_desc, 'config', 'controllers.yaml')
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        name='spawner_joint_state_broadcaster',
        output='screen',
        arguments=['joint_state_broadcaster', '--param-file', controllers_yaml] + spawner_common,
    )
    diff_drive_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        name='spawner_diff_drive_controller',
        output='screen',
        arguments=[
            'diff_drive_controller',
            '--param-file', controllers_yaml,
            # Section 2.2: ~/cmd_vel -> /cmd_vel (TwistStamped), ~/odom -> /odom
            '--controller-ros-args', '-r /diff_drive_controller/cmd_vel:=/cmd_vel',
            '--controller-ros-args', '-r /diff_drive_controller/odom:=/odom',
        ] + spawner_common,
    )

    chain = [
        RegisterEventHandler(OnProcessExit(
            target_action=spawn_robot, on_exit=[joint_state_broadcaster_spawner])),
        RegisterEventHandler(OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[diff_drive_controller_spawner])),
    ]
    return resource_env + [gz_sim, robot_state_publisher, bridge, spawn_robot] + chain


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false',
                              description='true: GUI 없이 gz sim -s -r --headless-rendering'),
        DeclareLaunchArgument('world', default_value='indoor_apartment.sdf',
                              description='월드 파일 절대경로 또는 dt_sim_gz/worlds 안의 파일명'),
        DeclareLaunchArgument('world_name', default_value='indoor_apartment',
                              description='SDF <world name> (create 가 사용하는 /world/<name>/create)'),
        DeclareLaunchArgument('x', default_value='0.0', description='스폰 x [m]'),
        DeclareLaunchArgument('y', default_value='-3.0', description='스폰 y [m]'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='스폰 yaw [rad]'),
        DeclareLaunchArgument('fisheye_rate', default_value='10',
                              description='어안 카메라 갱신 주기 [Hz]. GPU 없는 호스트는 2 권장'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='true 이면 /clock 사용'),
        OpaqueFunction(function=_launch_setup),
    ])
