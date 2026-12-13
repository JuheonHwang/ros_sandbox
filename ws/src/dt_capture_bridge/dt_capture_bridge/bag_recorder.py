"""rosbag2 MCAP 녹화 래퍼 — `ros2 bag record -s mcap -o <session_dir>/bag_mcap <topics...>`.

    ros2 run dt_capture_bridge bag_recorder --session-dir /ws/sessions/run01
    ros2 launch dt_capture_bridge record_bag.launch.py session_dir:=/ws/sessions/run01

녹화 토픽 목록(`REQUIRED_TOPICS`)과 `ros2 bag record` 명령 조립은 이 파일에만 있다.
`launch/record_bag.launch.py` 는 이 실행 파일을 띄우기만 하므로 목록이 두 군데로
갈라지지 않는다.

`ros2 bag record` 를 그냥 부르지 않고 감싸는 이유:

1. 출력 디렉토리가 이미 있으면 `ros2 bag record` 는 녹화를 거부한다.
   → `--on-exists` 정책으로 처리한다 (기본: 기존 bag 을 `bag_mcap.bak_<시각>` 으로 옮김).
2. bag 은 SIGINT 를 받아야 깨끗하게 닫힌다(metadata.yaml 기록, MCAP footer 마감).
   → 래퍼가 받은 SIGINT/SIGTERM 을 자식에게 SIGINT **한 번**으로 전달하고 끝날 때까지
     기다린다. 자식은 별도 세션에서 띄워서, 터미널 Ctrl-C 가 프로세스 그룹 전체에
     뿌려질 때 자식이 SIGINT 를 두 번 받아 닫는 도중에 죽는 일을 막는다.
3. MCAP 스토리지 플러그인(`rosbag2_storage_mcap`)이 없으면 원인을 알기 어려운 에러가
   난다. → 시작 전에 확인하고 설치 방법을 안내한다.
4. 시뮬레이션에서는 `--use-sim-time` 으로 bag 의 수신 시각을 `/clock` 기준으로 맞춘다.

주의
- 1024×1024 RGB 어안 2대 × 10 Hz 는 압축 없이 초당 약 60 MB 다. 디스크가 빠듯하면
  `-- --storage-preset-profile zstd_fast` 처럼 `--` 뒤에 `ros2 bag record` 옵션을
  그대로 넘기거나, `--exclude-topics` 로 영상 토픽을 뺀다.
- `--use-sim-time` 이면 Jazzy 의 recorder 는 `/clock` 이 처음 들어올 때까지 녹화를 시작하지
  않고 기다린다("waiting for /clock before starting recording"). 시뮬레이터보다 먼저 띄워도
  되지만, `/clock` 이 끝내 안 오면 메시지 0개짜리 bag 이 된다. 시뮬레이션이 아닌 환경에서는
  `--use-sim-time false` 로 실행한다.
- bag 의 수신 시각(log time)만 `/clock` 기준이 될 뿐, 메시지 `header.stamp` 는 그대로다.
"""

from __future__ import annotations

import argparse
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional, Sequence

__all__ = [
    "REQUIRED_TOPICS",
    "DEFAULT_BAG_NAME",
    "resolve_topics",
    "build_record_command",
    "prepare_output_dir",
    "mcap_storage_available",
    "summarize_bag",
    "main",
]

# IMPLEMENTATION_PLAN.md [F-2] 필수 토픽. 수정은 여기 한 곳에서만 한다.
REQUIRED_TOPICS: List[str] = [
    "/tf",
    "/tf_static",
    "/clock",
    "/scan",
    "/odom",
    "/fisheye_front/image_raw",
    "/fisheye_front/camera_info",
    "/fisheye_rear/image_raw",
    "/fisheye_rear/camera_info",
]

DEFAULT_BAG_NAME = "bag_mcap"
STORAGE_ID = "mcap"

_MCAP_INSTALL_HINT = (
    "MCAP 스토리지 플러그인(rosbag2_storage_mcap)을 찾지 못했습니다.\n"
    "  - Ubuntu/Docker(Jazzy): sudo apt install ros-jazzy-rosbag2-storage-mcap\n"
    "  - RoboStack(pixi/conda): ros-jazzy-rosbag2-storage-mcap 패키지 추가\n"
    "  설치 후 `ros2 bag record --help` 의 `-s {...}` 목록에 mcap 이 보여야 합니다."
)


def _log(msg: str) -> None:
    print(f"[bag_recorder] {msg}", flush=True)


def _err(msg: str) -> None:
    print(f"[bag_recorder] {msg}", file=sys.stderr, flush=True)


def _str2bool(value: str) -> bool:
    v = str(value).strip().lower()
    if v in ("1", "true", "t", "yes", "y", "on"):
        return True
    if v in ("0", "false", "f", "no", "n", "off", ""):
        return False
    raise argparse.ArgumentTypeError(f"bool 값이 아닙니다: {value!r}")


def _split_topics(values: Optional[Sequence[str]]) -> List[str]:
    """['/a /b', '/c,/d'] 처럼 공백/쉼표가 섞인 입력을 토픽 리스트로 편다.

    launch 파일은 `extra_topics:="/map /imu"` 를 인자 하나로 넘기므로 여기서 쪼갠다.
    """
    out: List[str] = []
    for value in values or []:
        for tok in str(value).replace(",", " ").split():
            out.append(tok)
    return out


def resolve_topics(
    extra_topics: Optional[Sequence[str]] = None,
    exclude_topics: Optional[Sequence[str]] = None,
) -> List[str]:
    """필수 토픽 + 추가 토픽 − 제외 토픽. 순서를 유지하고 중복을 없앤다."""
    excluded = set(_split_topics(exclude_topics))
    topics: List[str] = []
    for t in list(REQUIRED_TOPICS) + _split_topics(extra_topics):
        if t not in excluded and t not in topics:
            topics.append(t)
    return topics


def _record_help_text(ros2_exe: str) -> str:
    try:
        res = subprocess.run(
            [ros2_exe, "bag", "record", "--help"],
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=30,
        )
        return res.stdout or ""
    except (OSError, subprocess.SubprocessError):
        return ""


def mcap_storage_available(help_text: str = "") -> Optional[bool]:
    """MCAP writer 플러그인이 등록되어 있는지. 판단할 수 없으면 None."""
    try:
        import rosbag2_py  # type: ignore

        return STORAGE_ID in set(rosbag2_py.get_registered_writers())
    except Exception:  # noqa: BLE001 - rosbag2_py 가 없거나 API 가 다를 수 있다
        pass
    # 차선: `ros2 bag record --help` 의 "-s {sqlite3,mcap}" 선택지를 읽는다.
    for line in help_text.splitlines():
        if "-s {" in line or "--storage {" in line:
            choices = line.split("{", 1)[1].split("}", 1)[0]
            return STORAGE_ID in [c.strip() for c in choices.split(",")]
    return None


def build_record_command(
    output_dir: Path,
    topics: Sequence[str],
    *,
    use_sim_time: bool,
    ros2_exe: str = "ros2",
    topics_flag: bool = True,
    passthrough: Optional[Sequence[str]] = None,
) -> List[str]:
    """`ros2 bag record` 명령줄을 만든다.

    topics_flag: Jazzy 는 `--topics t1 t2 ...` 를 쓰고 위치 인자는 deprecated 다.
    `--topics` 가 없는 구버전이면 False 로 넘겨 위치 인자를 쓴다.
    """
    cmd = [ros2_exe, "bag", "record", "-s", STORAGE_ID, "-o", str(output_dir)]
    # 래퍼가 stdin 을 넘겨주지 않으므로 스페이스바 일시정지 등 키보드 제어는 끈다.
    cmd.append("--disable-keyboard-controls")
    if use_sim_time:
        cmd.append("--use-sim-time")
    cmd.extend(passthrough or [])
    if topics_flag:
        cmd.append("--topics")
    cmd.extend(topics)
    return cmd


def prepare_output_dir(bag_dir: Path, on_exists: str) -> None:
    """`ros2 bag record` 가 만들 수 있도록 출력 경로를 비워 둔다.

    bag_dir 자체는 만들지 않는다(이미 있으면 ros2 bag 이 거부한다). 부모만 만든다.

    on_exists:
      - "backup"   : 기존 디렉토리를 `<이름>.bak_<YYYYmmdd_HHMMSS>` 로 옮긴다 (기본)
      - "overwrite": 기존 디렉토리를 지운다
      - "fail"     : FileExistsError
    빈 디렉토리는 정책과 무관하게 그냥 지운다.
    """
    bag_dir.parent.mkdir(parents=True, exist_ok=True)
    if not bag_dir.exists() and not bag_dir.is_symlink():
        return
    if bag_dir.is_dir() and not bag_dir.is_symlink() and not any(bag_dir.iterdir()):
        bag_dir.rmdir()
        return
    if on_exists == "fail":
        raise FileExistsError(
            f"출력 경로가 이미 있습니다: {bag_dir}\n"
            "  다른 --session-dir/--bag-name 을 쓰거나 --on-exists backup|overwrite 를 지정하세요."
        )
    if on_exists == "overwrite":
        if bag_dir.is_dir() and not bag_dir.is_symlink():
            shutil.rmtree(bag_dir)
        else:
            bag_dir.unlink()
        _log(f"기존 출력 삭제: {bag_dir}")
        return
    if on_exists == "backup":
        stamp = time.strftime("%Y%m%d_%H%M%S")
        backup = bag_dir.with_name(f"{bag_dir.name}.bak_{stamp}")
        n = 1
        while backup.exists():
            backup = bag_dir.with_name(f"{bag_dir.name}.bak_{stamp}_{n}")
            n += 1
        bag_dir.rename(backup)
        _log(f"기존 bag 을 옮겼습니다: {bag_dir.name} → {backup.name}")
        return
    raise ValueError(f"알 수 없는 on_exists 정책: {on_exists!r}")


def summarize_bag(bag_dir: Path) -> Optional[Dict]:
    """닫힌 bag 의 metadata.yaml 을 읽어 요약한다. 없거나 못 읽으면 None.

    반환: {"message_count", "duration_sec", "files", "topics": {name: count}}
    """
    meta_path = bag_dir / "metadata.yaml"
    if not meta_path.is_file():
        return None
    try:
        import yaml  # type: ignore

        with meta_path.open("r", encoding="utf-8") as f:
            info = (yaml.safe_load(f) or {}).get("rosbag2_bagfile_information", {})
    except Exception:  # noqa: BLE001 - 요약은 부가 기능이라 실패해도 녹화 결과와 무관
        return None
    topics: Dict[str, int] = {}
    for entry in info.get("topics_with_message_count", []) or []:
        name = (entry.get("topic_metadata") or {}).get("name")
        if name:
            topics[name] = int(entry.get("message_count", 0))
    duration_ns = (info.get("duration") or {}).get("nanoseconds", 0)
    return {
        "message_count": int(info.get("message_count", 0)),
        "duration_sec": float(duration_ns) / 1e9,
        "files": list(info.get("relative_file_paths", []) or []),
        "topics": topics,
    }


def _print_summary(bag_dir: Path, topics: Sequence[str], use_sim_time: bool = False) -> bool:
    """녹화 결과를 출력한다. bag 이 정상적으로 닫혔으면(metadata.yaml 존재) True."""
    summary = summarize_bag(bag_dir)
    mcap_files = sorted(bag_dir.glob("*.mcap")) if bag_dir.is_dir() else []
    if summary is None:
        if (bag_dir / "metadata.yaml").is_file():
            _log(f"bag 닫힘: {bag_dir} (metadata.yaml 요약은 PyYAML 이 없어 생략)")
            return True
        _err(
            f"metadata.yaml 이 없습니다 — bag 이 정상적으로 닫히지 않았습니다: {bag_dir}\n"
            "  `ros2 bag reindex <bag_dir>` 로 복구를 시도할 수 있습니다."
        )
        return False
    size_mb = sum(p.stat().st_size for p in mcap_files) / 1e6
    _log(
        f"bag 닫힘: {bag_dir}  메시지 {summary['message_count']}개, "
        f"{summary['duration_sec']:.1f}s, {len(mcap_files)}개 파일 {size_mb:.1f} MB"
    )
    for t in topics:
        count = summary["topics"].get(t)
        if count is None:
            _log(f"  {t:<32} (발행자 없음 — 기록되지 않음)")
        else:
            _log(f"  {t:<32} {count}")
    missing = [t for t in topics if not summary["topics"].get(t)]
    if missing:
        _log(f"경고: 메시지가 0개인 토픽 {len(missing)}개: {' '.join(missing)}")
    if use_sim_time and summary["message_count"] == 0:
        _log("힌트: --use-sim-time 에서는 /clock 이 들어와야 녹화가 시작됩니다. 시뮬레이터가 "
             "실행 중이었는지(/clock 브릿지) 확인하거나 --use-sim-time false 로 실행하세요.")
    return True


def _parse_args(argv: Optional[Sequence[str]]) -> argparse.Namespace:
    raw = list(sys.argv[1:] if argv is None else argv)
    # launch 의 Node 액션으로 띄우면 `--ros-args ...` 가 붙는다. 이 래퍼는 rclpy 노드가
    # 아니므로 그 뒤는 버린다.
    if "--ros-args" in raw:
        raw = raw[: raw.index("--ros-args")]
    # `--` 뒤는 `ros2 bag record` 로 그대로 넘긴다.
    passthrough: List[str] = []
    if "--" in raw:
        i = raw.index("--")
        raw, passthrough = raw[:i], raw[i + 1:]

    p = argparse.ArgumentParser(
        prog="bag_recorder",
        description="세션 디렉토리에 rosbag2 MCAP 을 녹화한다 (ros2 bag record 래퍼).",
        epilog="`--` 뒤의 인자는 `ros2 bag record` 에 그대로 전달됩니다. "
        "예: bag_recorder --session-dir S -- --storage-preset-profile zstd_fast",
    )
    p.add_argument("--session-dir", required=True,
                   help="세션 디렉토리. bag 은 <session-dir>/<bag-name> 에 만들어진다.")
    p.add_argument("--bag-name", default=DEFAULT_BAG_NAME,
                   help=f"세션 디렉토리 아래 bag 디렉토리 이름 (기본: {DEFAULT_BAG_NAME})")
    p.add_argument("--extra-topics", nargs="*", default=[], metavar="TOPIC",
                   help="필수 토픽에 더해 녹화할 토픽 (공백/쉼표 구분)")
    p.add_argument("--exclude-topics", nargs="*", default=[], metavar="TOPIC",
                   help="녹화에서 뺄 토픽 (예: 디스크 절약용으로 image_raw 제외)")
    p.add_argument("--use-sim-time", nargs="?", const=True, default=True, type=_str2bool,
                   metavar="BOOL",
                   help="수신 시각을 /clock 기준으로 기록 (기본: true — 프로젝트 전체가 "
                        "시뮬레이션 시간). 실제 로봇/월클럭이면 false.")
    p.add_argument("--on-exists", choices=("backup", "overwrite", "fail"), default="backup",
                   help="출력 디렉토리가 이미 있을 때 (기본: backup = 이름을 바꿔 보존)")
    p.add_argument("--stop-timeout", type=float, default=30.0, metavar="SEC",
                   help="SIGINT 전달 후 bag 이 닫히기를 기다리는 시간. 넘으면 SIGTERM, "
                        "그 5초 뒤 SIGKILL (기본: 30)")
    p.add_argument("--dry-run", action="store_true",
                   help="실행하지 않고 ros2 bag record 명령만 출력")
    args = p.parse_args(raw)
    args.passthrough = passthrough
    return args


def _signal_child(proc: subprocess.Popen, sig: int) -> None:
    """자식(별도 세션 = 별도 프로세스 그룹) 전체에 시그널을 보낸다."""
    try:
        os.killpg(proc.pid, sig)
    except (ProcessLookupError, PermissionError):
        try:
            proc.send_signal(sig)
        except (ProcessLookupError, OSError):
            pass


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = _parse_args(argv)

    session_dir = Path(os.path.expandvars(args.session_dir)).expanduser()
    if not str(args.session_dir).strip():
        _err("--session-dir 가 비어 있습니다.")
        return 2
    session_dir = session_dir.resolve()
    bag_dir = session_dir / args.bag_name
    topics = resolve_topics(args.extra_topics, args.exclude_topics)
    if not topics:
        _err("녹화할 토픽이 없습니다 (--exclude-topics 로 전부 제외됨).")
        return 2

    ros2_exe = shutil.which("ros2")
    if ros2_exe is None:
        if args.dry_run:
            ros2_exe = "ros2"
        else:
            _err("`ros2` 실행 파일을 찾지 못했습니다. ROS 2 환경을 source 했는지 확인하세요 "
                 "(예: source /opt/ros/jazzy/setup.bash).")
            return 127

    help_text = _record_help_text(ros2_exe) if shutil.which("ros2") else ""
    # --help 를 읽지 못했으면 Jazzy 기본(--topics)으로 가정한다.
    topics_flag = ("--topics" in help_text) if help_text else True
    cmd = build_record_command(
        bag_dir,
        topics,
        use_sim_time=bool(args.use_sim_time),
        ros2_exe=ros2_exe,
        topics_flag=topics_flag,
        passthrough=args.passthrough,
    )

    if args.dry_run:
        print(" ".join(cmd))
        return 0

    available = mcap_storage_available(help_text)
    if available is False:
        _err(_MCAP_INSTALL_HINT)
        return 3

    try:
        prepare_output_dir(bag_dir, args.on_exists)
    except FileExistsError as e:
        _err(str(e))
        return 4
    except OSError as e:
        _err(f"출력 경로를 준비하지 못했습니다: {e}")
        return 4

    # ---- 시그널 전달 --------------------------------------------------------
    state = {"proc": None, "stop_at": None, "signals": 0}

    def _on_signal(signum, _frame) -> None:
        state["signals"] += 1
        if state["stop_at"] is None:
            state["stop_at"] = time.monotonic()
            proc = state["proc"]
            if proc is not None and proc.poll() is None:
                _log(f"{signal.Signals(signum).name} 수신 → 녹화 프로세스에 SIGINT 전달, "
                     "bag 을 닫는 중...")
                _signal_child(proc, signal.SIGINT)
        else:
            _log("bag 을 닫는 중입니다. 잠시 기다려 주세요 "
                 f"(최대 {args.stop_timeout:.0f}s 후 강제 종료).")

    handled = [signal.SIGINT, signal.SIGTERM]
    if hasattr(signal, "SIGHUP"):
        handled.append(signal.SIGHUP)
    previous = {s: signal.signal(s, _on_signal) for s in handled}

    _log("녹화 시작: " + " ".join(cmd))
    _log(f"시간 기준: {'/clock (use_sim_time)' if args.use_sim_time else '시스템 시계'}"
         "   종료: Ctrl-C")
    try:
        # start_new_session: 터미널 Ctrl-C 가 자식에게 직접 가지 않게 한다. 자식은
        # 아래에서 전달하는 SIGINT 한 번만 받는다.
        proc = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, start_new_session=True)
    except OSError as e:
        _err(f"ros2 bag record 를 실행하지 못했습니다: {e}")
        for s, h in previous.items():
            signal.signal(s, h)
        return 127
    state["proc"] = proc
    if state["stop_at"] is not None:
        # Popen 직전에 이미 종료 요청이 들어온 경우
        _signal_child(proc, signal.SIGINT)

    sent_term = False
    sent_kill = False
    try:
        while True:
            try:
                rc = proc.wait(timeout=0.2)
                break
            except subprocess.TimeoutExpired:
                pass
            if state["stop_at"] is None:
                continue
            waited = time.monotonic() - state["stop_at"]
            if not sent_term and waited > args.stop_timeout:
                _err(f"{args.stop_timeout:.0f}s 안에 닫히지 않아 SIGTERM 을 보냅니다.")
                _signal_child(proc, signal.SIGTERM)
                sent_term = True
            elif sent_term and not sent_kill and waited > args.stop_timeout + 5.0:
                _err("SIGTERM 에도 반응이 없어 SIGKILL 합니다. bag 이 손상됐을 수 있습니다.")
                _signal_child(proc, signal.SIGKILL)
                sent_kill = True
    finally:
        # 어떤 경로로든 래퍼가 끝나는데 자식이 살아 있으면 고아로 남기지 않는다.
        if proc.poll() is None:
            _signal_child(proc, signal.SIGINT)
            try:
                proc.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                _signal_child(proc, signal.SIGKILL)
        for s, h in previous.items():
            signal.signal(s, h)

    stop_requested = state["stop_at"] is not None
    closed = _print_summary(bag_dir, topics, bool(args.use_sim_time))

    if stop_requested and closed and not sent_kill:
        # 사용자가 멈췄고 bag 이 닫혔으면 성공. (자식 종료 코드는 구현에 따라 0/2/130/-2)
        return 0
    if rc != 0 and not stop_requested:
        _err(f"ros2 bag record 가 종료 코드 {rc} 로 끝났습니다.")
        if available is None:
            _err("(MCAP 플러그인 설치 여부를 확인하지 못했습니다)\n" + _MCAP_INSTALL_HINT)
        return rc if rc > 0 else 1
    if not closed:
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
