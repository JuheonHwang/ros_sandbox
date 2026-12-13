"""bag_recorder: 녹화 토픽 목록과 `ros2 bag record` 명령 조립 ([F-2]).

실제로 녹화를 시작하지는 않는다 (ROS 그래프 불필요). `--dry-run` 과 순수 함수만 쓴다.
"""

import argparse
from pathlib import Path

import pytest

from dt_capture_bridge import bag_recorder as br

# IMPLEMENTATION_PLAN.md [F-2] 필수 토픽 (계획서에서 그대로 옮김)
PLAN_REQUIRED_TOPICS = [
    "/tf", "/tf_static", "/clock", "/scan", "/odom",
    "/fisheye_front/image_raw", "/fisheye_front/camera_info",
    "/fisheye_rear/image_raw", "/fisheye_rear/camera_info",
]


def test_required_topics_match_plan():
    assert sorted(br.REQUIRED_TOPICS) == sorted(PLAN_REQUIRED_TOPICS)
    assert len(set(br.REQUIRED_TOPICS)) == len(br.REQUIRED_TOPICS)
    assert br.DEFAULT_BAG_NAME == "bag_mcap"       # Section 2.5: <session_dir>/bag_mcap
    assert br.STORAGE_ID == "mcap"


def test_resolve_topics():
    assert br.resolve_topics() == br.REQUIRED_TOPICS
    assert br.resolve_topics() is not br.REQUIRED_TOPICS        # 사본
    # launch 는 "/map /imu" 를 인자 하나로 넘긴다. 쉼표도 허용, 중복 제거, 순서 유지
    assert br.resolve_topics(["/map /imu", "/scan,/explore/frontiers"]) == \
        br.REQUIRED_TOPICS + ["/map", "/imu", "/explore/frontiers"]
    assert br.resolve_topics([""]) == br.REQUIRED_TOPICS
    assert br.resolve_topics(None, ["/fisheye_front/image_raw /fisheye_rear/image_raw"]) == \
        [t for t in br.REQUIRED_TOPICS if not t.endswith("image_raw")]
    assert br.resolve_topics(["/map"], ["/map"]) == br.REQUIRED_TOPICS
    assert br.resolve_topics(exclude_topics=br.REQUIRED_TOPICS) == []


def test_build_record_command_sim_time(tmp_path):
    bag = tmp_path / "session" / "bag_mcap"
    cmd = br.build_record_command(bag, br.REQUIRED_TOPICS, use_sim_time=True)
    # ros2 bag record -s mcap -o <session_dir>/bag_mcap ... 토픽들
    assert cmd[:3] == ["ros2", "bag", "record"]
    assert cmd[cmd.index("-s") + 1] == "mcap"
    assert cmd[cmd.index("-o") + 1] == str(bag)
    assert "--use-sim-time" in cmd
    i = cmd.index("--topics")
    assert cmd[i + 1:] == br.REQUIRED_TOPICS            # 토픽은 --topics 뒤, 명령의 끝
    assert all(isinstance(c, str) for c in cmd)


def test_build_record_command_variants(tmp_path):
    bag = tmp_path / "bag_mcap"
    cmd = br.build_record_command(bag, ["/tf"], use_sim_time=False)
    assert "--use-sim-time" not in cmd
    # --topics 가 없는 구버전: 위치 인자
    old = br.build_record_command(bag, ["/tf", "/scan"], use_sim_time=True, topics_flag=False)
    assert "--topics" not in old and old[-2:] == ["/tf", "/scan"]
    # `--` 뒤 인자는 토픽 목록 앞에 그대로 들어간다
    extra = br.build_record_command(bag, ["/tf"], use_sim_time=True,
                                    passthrough=["--storage-preset-profile", "zstd_fast"],
                                    ros2_exe="/opt/ros/jazzy/bin/ros2")
    assert extra[0] == "/opt/ros/jazzy/bin/ros2"
    assert extra.index("--storage-preset-profile") < extra.index("--topics")
    assert extra[-1] == "/tf"


def test_prepare_output_dir_policies(tmp_path):
    bag = tmp_path / "s" / "bag_mcap"
    # 없으면 부모만 만든다 (bag 디렉토리가 이미 있으면 ros2 bag 이 거부하므로)
    br.prepare_output_dir(bag, "fail")
    assert bag.parent.is_dir() and not bag.exists()
    # 빈 디렉토리는 정책과 무관하게 치운다
    bag.mkdir()
    br.prepare_output_dir(bag, "fail")
    assert not bag.exists()

    def fill():
        bag.mkdir()
        (bag / "metadata.yaml").write_text("x", encoding="utf-8")

    fill()
    with pytest.raises(FileExistsError):
        br.prepare_output_dir(bag, "fail")
    assert (bag / "metadata.yaml").is_file()

    br.prepare_output_dir(bag, "backup")
    assert not bag.exists()
    backups = [p for p in bag.parent.iterdir() if p.name.startswith("bag_mcap.bak_")]
    assert len(backups) == 1 and (backups[0] / "metadata.yaml").is_file()
    fill()
    br.prepare_output_dir(bag, "backup")                 # 같은 초에 두 번 해도 덮어쓰지 않는다
    assert len([p for p in bag.parent.iterdir() if p.name.startswith("bag_mcap.bak_")]) == 2

    fill()
    br.prepare_output_dir(bag, "overwrite")
    assert not bag.exists()
    fill()
    with pytest.raises(ValueError):
        br.prepare_output_dir(bag, "merge")


def test_mcap_storage_detection_from_help_text(monkeypatch):
    import builtins
    real_import = builtins.__import__

    def no_rosbag2(name, *a, **k):
        if name == "rosbag2_py":
            raise ImportError(name)
        return real_import(name, *a, **k)
    monkeypatch.setattr(builtins, "__import__", no_rosbag2)
    assert br.mcap_storage_available("  -s {mcap,sqlite3}, --storage {mcap,sqlite3}") is True
    assert br.mcap_storage_available("  -s {sqlite3}, --storage {sqlite3}") is False
    assert br.mcap_storage_available("") is None           # 판단 불가


def test_summarize_bag(tmp_path):
    pytest.importorskip("yaml")
    assert br.summarize_bag(tmp_path) is None
    (tmp_path / "metadata.yaml").write_text(
        "rosbag2_bagfile_information:\n"
        "  duration: {nanoseconds: 2500000000}\n"
        "  message_count: 12\n"
        "  relative_file_paths: [bag_mcap_0.mcap]\n"
        "  topics_with_message_count:\n"
        "    - topic_metadata: {name: /tf, type: tf2_msgs/msg/TFMessage}\n"
        "      message_count: 10\n"
        "    - topic_metadata: {name: /scan, type: sensor_msgs/msg/LaserScan}\n"
        "      message_count: 2\n", encoding="utf-8")
    s = br.summarize_bag(tmp_path)
    assert s == {"message_count": 12, "duration_sec": 2.5, "files": ["bag_mcap_0.mcap"],
                 "topics": {"/tf": 10, "/scan": 2}}
    (tmp_path / "metadata.yaml").write_text(": not yaml: [", encoding="utf-8")
    assert br.summarize_bag(tmp_path) is None


def test_str2bool():
    for v in ("true", "True", "1", "yes", "on"):
        assert br._str2bool(v) is True
    for v in ("false", "False", "0", "no", "off", ""):
        assert br._str2bool(v) is False
    with pytest.raises(argparse.ArgumentTypeError):
        br._str2bool("maybe")


# --------------------------------------------------------------------------- #
# main --dry-run: record_bag.launch.py 가 넘기는 인자 형태 그대로
# --------------------------------------------------------------------------- #
@pytest.fixture
def no_ros2(monkeypatch):
    """`ros2` 가 PATH 에 없는 것처럼 만든다 (dry-run 이 `ros2 bag record --help` 를 부르지 않게)."""
    monkeypatch.setattr(br.shutil, "which", lambda _name: None)


def _dry_run(capsys, argv):
    rc = br.main(list(argv) + ["--dry-run"])
    return rc, capsys.readouterr().out.strip().split()


def test_main_dry_run_as_launched(tmp_path, capsys, no_ros2):
    session = tmp_path / "run01"
    # record_bag.launch.py: --session-dir S --use-sim-time true --on-exists backup --extra-topics ''
    rc, cmd = _dry_run(capsys, ["--session-dir", str(session), "--use-sim-time", "true",
                                "--on-exists", "backup", "--extra-topics", ""])
    assert rc == 0
    assert cmd[:5] == ["ros2", "bag", "record", "-s", "mcap"]
    assert cmd[cmd.index("-o") + 1] == str(session.resolve() / "bag_mcap")
    assert "--use-sim-time" in cmd
    assert cmd[cmd.index("--topics") + 1:] == PLAN_REQUIRED_TOPICS
    # dry-run 은 아무것도 만들지 않는다
    assert not session.exists()


def test_main_dry_run_options(tmp_path, capsys, no_ros2):
    rc, cmd = _dry_run(capsys, ["--session-dir", str(tmp_path), "--use-sim-time", "false",
                                "--extra-topics", "/map /imu", "--exclude-topics", "/odom",
                                "--bag-name", "bag2"])
    assert rc == 0
    assert "--use-sim-time" not in cmd
    topics = cmd[cmd.index("--topics") + 1:]
    assert topics[-2:] == ["/map", "/imu"] and "/odom" not in topics
    assert Path(cmd[cmd.index("-o") + 1]).name == "bag2"
    # `--` 뒤는 ros2 bag record 로, `--ros-args` 뒤는 버린다
    rc, cmd = _dry_run(capsys, ["--session-dir", str(tmp_path)])
    assert rc == 0 and "--use-sim-time" in cmd           # 기본은 sim time
    rc = br.main(["--session-dir", str(tmp_path), "--dry-run", "--", "--max-cache-size", "0"])
    out = capsys.readouterr().out.split()
    assert rc == 0 and out.index("--max-cache-size") < out.index("--topics")
    rc = br.main(["--session-dir", str(tmp_path), "--dry-run", "--ros-args", "-r", "__node:=x"])
    assert rc == 0 and "__node:=x" not in capsys.readouterr().out


def test_main_rejects_bad_input(tmp_path, capsys, no_ros2):
    assert br.main(["--session-dir", "  ", "--dry-run"]) == 2
    assert br.main(["--session-dir", str(tmp_path), "--dry-run",
                    "--exclude-topics", *br.REQUIRED_TOPICS]) == 2
    # ros2 가 없으면(dry-run 이 아닐 때) 안내와 함께 127, 아무것도 만들지 않는다
    assert br.main(["--session-dir", str(tmp_path / "s")]) == 127
    assert not (tmp_path / "s").exists()
    capsys.readouterr()
    with pytest.raises(SystemExit):
        br.main(["--dry-run"])                           # --session-dir 는 필수
    capsys.readouterr()
