"""xacro 를 파싱해 robot_state_publisher 를 실행한다 (use_sim_time, controller_manager_yaml 인자)."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')

    xacro_file = PathJoinSubstitution(
        [FindPackageShare('dt_robot_description'), 'urdf', 'dt_robot.urdf.xacro'])
    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', xacro_file,
                 ' controller_manager_yaml:=', LaunchConfiguration('controller_manager_yaml'),
                 ' fisheye_update_rate:=', LaunchConfiguration('fisheye_rate')]),
        value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='true 이면 /clock (시뮬레이션 시간) 사용'),
        DeclareLaunchArgument(
            'controller_manager_yaml', default_value='',
            description='gz_ros2_control 플러그인에 넘길 controller_manager 파라미터 파일. '
                        '비우면 Gazebo 플러그인 없이 URDF 만 발행'),
        DeclareLaunchArgument(
            'fisheye_rate', default_value='10',
            description='어안 카메라 갱신 주기 [Hz] (GPU 없는 호스트에서는 2 정도로 낮춘다)'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
            }],
        ),
    ])
