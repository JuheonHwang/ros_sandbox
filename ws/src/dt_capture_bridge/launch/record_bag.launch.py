"""rosbag2 MCAP 녹화 런치.

    ros2 launch dt_capture_bridge record_bag.launch.py session_dir:=/ws/sessions/run01

토픽 목록과 `ros2 bag record` 명령 조립은 `dt_capture_bridge/bag_recorder.py` 한 곳에만
있다. 이 런치는 그 실행 파일(`bag_recorder`)을 띄울 뿐이다.

- bag 은 `<session_dir>/bag_mcap` 에 만들어진다 (Section 2.5 세션 레이아웃).
- 런치를 Ctrl-C 로 끝내면 `bag_recorder` 가 SIGINT 를 녹화 프로세스에 전달해 bag 을
  닫는다. 큰 영상 캐시를 디스크로 내리는 데 시간이 걸릴 수 있어서, launch 가 SIGTERM /
  SIGKILL 로 넘어가기까지의 유예 시간을 기본값(5초)보다 길게 잡는다.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import ExecutableInPackage


def generate_launch_description():
    session_dir = LaunchConfiguration('session_dir')
    use_sim_time = LaunchConfiguration('use_sim_time')
    extra_topics = LaunchConfiguration('extra_topics')
    on_exists = LaunchConfiguration('on_exists')

    recorder = ExecuteProcess(
        # ExecutableInPackage: `ros2 run` 을 거치지 않고 lib/dt_capture_bridge/bag_recorder 를
        # 직접 자식으로 띄운다. 그래야 launch 가 보내는 SIGINT 가 래퍼에 바로 닿는다.
        cmd=[
            ExecutableInPackage(package='dt_capture_bridge', executable='bag_recorder'),
            '--session-dir', session_dir,
            '--use-sim-time', use_sim_time,
            '--on-exists', on_exists,
            # 공백으로 구분한 문자열 하나로 넘어간다. 쪼개는 일은 bag_recorder 가 한다.
            '--extra-topics', extra_topics,
        ],
        name='bag_recorder',
        output='screen',
        # bag_recorder 의 --stop-timeout(30s) + SIGTERM 유예(5s)보다 길게 기다린다.
        sigterm_timeout='40',
        sigkill_timeout='10',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'session_dir',
            description='세션 디렉토리. bag 은 <session_dir>/bag_mcap 에 녹화된다.'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='수신 시각을 /clock 기준으로 기록 (ros2 bag record --use-sim-time)'),
        DeclareLaunchArgument(
            'extra_topics', default_value='',
            description='필수 토픽 외에 추가로 녹화할 토픽 (공백 구분, 예: "/map /imu")'),
        DeclareLaunchArgument(
            'on_exists', default_value='backup',
            choices=['backup', 'overwrite', 'fail'],
            description='bag_mcap 이 이미 있을 때: backup(이름 바꿔 보존) | overwrite | fail'),
        recorder,
    ])
