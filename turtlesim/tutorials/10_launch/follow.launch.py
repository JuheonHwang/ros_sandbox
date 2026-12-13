"""10. Launch — 여러 노드를 한 번에 실행하기

터미널을 여러 개 열어 하나씩 실행하던 것을 파일 하나로 묶는다.
  - turtlesim_node  (패키지에 들어 있는 실행 파일 -> Node 액션)
  - follower.py     (그냥 파이썬 스크립트 -> ExecuteProcess 액션)

실행:  ros2 launch tutorials/10_launch/follow.launch.py
       ros2 launch tutorials/10_launch/follow.launch.py background_b:=50 k_linear:=0.5
그 다음 다른 터미널에서 pixi run teleop (또는 pixi run viz) 로 turtle1 을 움직이면 turtle2 가 따라온다.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))


def generate_launch_description():
    return LaunchDescription([
        # 명령줄에서 name:=value 로 바꿀 수 있는 인자
        DeclareLaunchArgument('background_b', default_value='255'),
        DeclareLaunchArgument('k_linear', default_value='1.0'),

        Node(
            package='turtlesim',
            executable='turtlesim_node',
            name='sim',                                   # 노드 이름 바꾸기
            parameters=[{'background_b': LaunchConfiguration('background_b')}],
            output='screen',
        ),
        # turtlesim 이 뜰 시간을 1초 준 뒤 follower 실행
        TimerAction(period=1.0, actions=[
            ExecuteProcess(
                cmd=['python', os.path.join(HERE, 'follower.py'),
                     '--ros-args', '-p', ['k_linear:=', LaunchConfiguration('k_linear')]],
                output='screen',
            ),
        ]),
    ])
