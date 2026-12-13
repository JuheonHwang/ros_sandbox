"""키프레임 캡처 브릿지: keyframe_capture_node (+ 선택적으로 rosbag2 MCAP 녹화).

    ros2 launch dt_capture_bridge capture_bridge.launch.py
    ros2 launch dt_capture_bridge capture_bridge.launch.py \\
        session_dir:=/root/sessions/run01 record_bag:=true

세션 디렉토리는 한 번만 정한다
--------------------------------
`keyframe_capture_node` 와 `bag_recorder` 는 같은 세션 디렉토리(Section 2.5)를 써야 한다.

    <session_dir>/session_meta.json, keyframes.jsonl, images/   <- keyframe_capture_node
    <session_dir>/bag_mcap/                                     <- bag_recorder

`session_dir` 를 비워 두면 이 런치가 시작될 때 `~/dt_sessions/<YYYYmmdd_HHMMSS>` 로 한 번
정하고(`resolve_session_dir`), 그 절대 경로를 launch configuration `session_dir` 에 다시
써 넣는다. 노드 파라미터와 `record_bag.launch.py` 인자는 둘 다 그 configuration 을 읽으므로
경로가 서로 달라질 수 없다. (노드와 래퍼가 각자 기본값을 만들게 두면 시각이 1초만 달라도
디렉토리가 갈라진다.)

기동 순서
---------
둘 다 시뮬레이터보다 먼저 떠도 된다.
- keyframe_capture_node: `map -> 카메라` TF 가 아직 없으면 영상 쌍을 경고와 함께 버린다
  (SLAM 이 `map -> odom` 을 내기 시작하면 그때부터 캡처).
- bag_recorder: `use_sim_time:=true` 이면 `/clock` 이 올 때까지 녹화 시작을 기다린다.

종료
----
Ctrl-C 를 받으면 keyframe_capture_node 는 저장 큐를 비우고 session_meta.json 을 마감하고,
bag_recorder 는 bag 을 닫는다. 둘 다 몇 초 걸릴 수 있어서 launch 가 SIGTERM 으로 넘어가기까지의
유예 시간을 기본(5초)보다 길게 준다.

`record_bag` 의 기본값이 false 인 이유: 1024x1024 RGB 어안 2대는 10 Hz 에서 압축 없이 초당
약 60 MB 다(10분에 약 36 GB). 필요할 때만 켠다.
"""

import datetime
import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# record_bag.launch.py 는 이 파일과 같은 디렉토리에 설치된다 (setup.py: launch/*.launch.py).
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))

#: session_dir 를 주지 않았을 때 세션이 만들어지는 곳 (keyframe_capture_node 의 기본값과 같다)
DEFAULT_SESSION_ROOT = os.path.join('~', 'dt_sessions')

#: 이 런치가 선언하는 인자 (테스트와 full_pipeline.launch.py 가 참조)
ARGUMENT_NAMES = (
    'session_dir', 'record_bag', 'use_sim_time',
    'min_translation_m', 'min_rotation_deg', 'intrinsics_path',
    'sync_slop', 'tf_timeout_sec', 'publish_markers',
    'bag_extra_topics', 'bag_on_exists',
)


def resolve_session_dir(raw, now=None):
    """세션 디렉토리의 절대 경로를 정한다.

    raw 가 비어 있으면 `~/dt_sessions/<YYYYmmdd_HHMMSS>`. `~` 와 환경 변수를 풀고,
    상대 경로는 launch 를 실행한 디렉토리 기준으로 절대 경로로 바꾼다.
    """
    raw = (raw or '').strip()
    if not raw:
        now = now or datetime.datetime.now()
        raw = os.path.join(DEFAULT_SESSION_ROOT, now.strftime('%Y%m%d_%H%M%S'))
    return os.path.abspath(os.path.expanduser(os.path.expandvars(raw)))


def _resolve_session_dir_once(context, *args, **kwargs):
    """launch configuration `session_dir` 를 확정된 절대 경로로 덮어쓴다."""
    resolved = resolve_session_dir(LaunchConfiguration('session_dir').perform(context))
    context.launch_configurations['session_dir'] = resolved
    return [LogInfo(msg=f'dt_capture_bridge: session_dir = {resolved}')]


def generate_launch_description():
    session_dir = LaunchConfiguration('session_dir')
    use_sim_time = LaunchConfiguration('use_sim_time')

    def _float(name):
        return ParameterValue(LaunchConfiguration(name), value_type=float)

    keyframe_capture = Node(
        package='dt_capture_bridge',
        executable='keyframe_capture_node',
        name='keyframe_capture_node',
        output='screen',
        parameters=[{
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
            'session_dir': ParameterValue(session_dir, value_type=str),
            # 빈 문자열이면 노드가 dt_robot_description/config/fisheye_intrinsics.yaml 을 찾는다
            'intrinsics_path': ParameterValue(LaunchConfiguration('intrinsics_path'),
                                              value_type=str),
            'min_translation_m': _float('min_translation_m'),
            'min_rotation_deg': _float('min_rotation_deg'),
            'sync_slop': _float('sync_slop'),
            'tf_timeout_sec': _float('tf_timeout_sec'),
            'publish_markers': ParameterValue(LaunchConfiguration('publish_markers'),
                                              value_type=bool),
        }],
        # 종료 시 PNG 저장 큐를 비우고 session_meta.json 을 쓸 시간을 준다.
        sigterm_timeout='30',
        sigkill_timeout='10',
    )

    record_bag = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(_THIS_DIR, 'record_bag.launch.py')),
        launch_arguments={
            'session_dir': session_dir,
            'use_sim_time': use_sim_time,
            'extra_topics': LaunchConfiguration('bag_extra_topics'),
            'on_exists': LaunchConfiguration('bag_on_exists'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('record_bag')),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'session_dir', default_value='',
            description='세션 디렉토리. 비우면 ~/dt_sessions/<YYYYmmdd_HHMMSS> 를 새로 만든다. '
                        '캡처 노드와 bag 녹화가 같은 경로를 쓴다.'),
        DeclareLaunchArgument(
            'record_bag', default_value='false',
            description='true 이면 <session_dir>/bag_mcap 에 rosbag2 MCAP 도 녹화 '
                        '(영상 포함, 10 Hz 에서 초당 약 60 MB)'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='true 이면 /clock (시뮬레이션 시간) 사용'),
        DeclareLaunchArgument(
            'min_translation_m', default_value='0.3',
            description='키프레임 조건: 직전 키프레임에서 이만큼 이동 [m]'),
        DeclareLaunchArgument(
            'min_rotation_deg', default_value='15.0',
            description='키프레임 조건: 직전 키프레임에서 이만큼 회전 [deg]'),
        DeclareLaunchArgument(
            'intrinsics_path', default_value='',
            description='fisheye_intrinsics.yaml 경로. 비우면 dt_robot_description 의 것을 쓴다.'),
        DeclareLaunchArgument(
            'sync_slop', default_value='0.05',
            description='전/후면 영상 stamp 차이 허용치 [s] (ApproximateTimeSynchronizer)'),
        DeclareLaunchArgument(
            'tf_timeout_sec', default_value='1.0',
            description='영상 stamp 시각의 TF 를 기다리는 최대 시간 [s]. 넘으면 그 쌍을 버린다.'),
        DeclareLaunchArgument(
            'publish_markers', default_value='true',
            description='/scan_coverage/markers (MarkerArray) 발행'),
        DeclareLaunchArgument(
            'bag_extra_topics', default_value='',
            description='record_bag:=true 일 때 필수 토픽 외에 더 녹화할 토픽 (공백 구분, '
                        '예: "/map /imu")'),
        DeclareLaunchArgument(
            'bag_on_exists', default_value='backup',
            choices=['backup', 'overwrite', 'fail'],
            description='record_bag:=true 일 때 bag_mcap 이 이미 있으면: backup | overwrite | fail'),
        # 아래 두 액션보다 먼저 실행되어야 한다 (session_dir 확정).
        OpaqueFunction(function=_resolve_session_dir_once),
        keyframe_capture,
        record_bag,
    ])
