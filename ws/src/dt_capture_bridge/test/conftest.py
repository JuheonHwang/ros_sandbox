"""dt_capture_bridge 테스트 fixture. 헬퍼 본체는 dtcb_helpers.py 에 있다.

모듈 이름을 `conftest` 가 아닌 고유한 이름으로 둔 이유: 여러 패키지의 test 디렉토리를 한 번의
pytest 실행에 함께 넘겨도 `import conftest` 가 서로 엉키지 않게 하려는 것이다.
"""

import sys
from pathlib import Path

import pytest

_TEST_DIR = Path(__file__).resolve().parent
for _p in (str(_TEST_DIR), str(_TEST_DIR.parent)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from dtcb_helpers import SRC_ROOT, write_session  # noqa: E402


@pytest.fixture
def make_session(tmp_path):
    """`make_session(name='session', **kwargs)` -> (session_dir: Path, keyframes)."""
    def _make(name="session", **kwargs):
        d = tmp_path / name
        return d, write_session(d, **kwargs)
    return _make


@pytest.fixture(scope="session")
def src_root():
    return SRC_ROOT


@pytest.fixture(scope="session")
def spec_intrinsics_yaml():
    """저장소의 실제 fisheye_intrinsics.yaml 경로."""
    p = SRC_ROOT / "dt_robot_description" / "config" / "fisheye_intrinsics.yaml"
    if not p.is_file():
        pytest.skip(f"{p} 가 없음")
    return p


@pytest.fixture(scope="session", autouse=True)
def _ros_logs_in_tmp(tmp_path_factory):
    """rclpy / launch 가 로그를 ~/.ros/log 가 아니라 pytest 임시 디렉토리에 쓰게 한다."""
    import os

    log_dir = tmp_path_factory.mktemp("ros_log")
    previous = os.environ.get("ROS_LOG_DIR")
    os.environ["ROS_LOG_DIR"] = str(log_dir)
    try:
        import warnings

        import launch.logging

        with warnings.catch_warnings():
            # launch_testing pytest 플러그인이 먼저 로깅을 잡아 둔 환경에서는 경고가 난다
            warnings.simplefilter("ignore")
            launch.logging.launch_config.log_dir = str(log_dir)
    except Exception:  # noqa: BLE001 - launch 가 없는 환경
        pass
    yield log_dir
    if previous is None:
        os.environ.pop("ROS_LOG_DIR", None)
    else:
        os.environ["ROS_LOG_DIR"] = previous
