"""Keyframe capture bridge node (IMPLEMENTATION_PLAN.md [O-3]).

Synchronises the front/rear fisheye images, looks up the camera poses in
``map`` at the image timestamps, keeps a keyframe whenever the rig moved
>= ``min_translation_m`` or rotated >= ``min_rotation_deg`` since the last
keyframe, and writes the Section 2.5 session layout::

    <session_dir>/session_meta.json
    <session_dir>/keyframes.jsonl
    <session_dir>/images/NNNNNN_front.png, NNNNNN_rear.png

Design notes
------------
* **Image QoS.**  ``ros_gz_bridge`` publishes RELIABLE / VOLATILE and we subscribe
  RELIABLE + KEEP_LAST(5) by default (``image_qos:=reliable``).  A 1024x1024 RGB
  image is ~3 MB; with a BEST_EFFORT subscription FastDDS drops most of them
  (measured in the dt container against the real bridge: 14 of 42 frames
  received best-effort vs 51 of 51 reliable), and since a keyframe needs *both*
  cameras that left ~10 % of the pairs and 80 deg gaps between keyframes.
  KEEP_LAST bounds the history, so a slow subscriber still cannot stall the
  bridge.  ``image_qos:=sensor_data`` (BEST_EFFORT) remains available.
* **TF at the image stamp under sim time.**  ``map -> odom`` comes from
  slam_toolbox (future-dated by its ``transform_timeout``), but
  ``odom -> base_footprint`` from the diff-drive controller can lag the camera
  stamp by a few ms, so an immediate lookup often raises
  ``ExtrapolationException``.  We never block an executor callback on TF:
  synchronised pairs go into a bounded *pending* deque and a timer
  (``tf_poll_hz``) retries a non-blocking ``can_transform`` for the oldest pair
  until it succeeds or the pair is older than ``tf_timeout_sec`` (measured on
  the node clock, i.e. sim time; plus a wall-clock backstop of
  ``10 * tf_timeout_sec`` in case ``/clock`` stalls).  A blocking
  ``lookup_transform(timeout=...)`` inside a callback would dead-lock a
  single-threaded executor, because the ``/tf`` subscription that would
  satisfy it is serviced by that same executor.
  Each optical pose is looked up at its *own* image stamp (front and rear
  stamps may differ by up to ``sync_slop``); ``T_map_cam_rig`` and
  ``stamp_sec`` use the front stamp.
* **Async disk I/O.**  PNG encoding and ``keyframes.jsonl`` appends happen on a
  background worker fed by ``queue.Queue``.  A keyframe line is appended only
  after both PNGs were written (atomic rename), so the jsonl never references
  a missing image.
* **Finalize** (``/keyframe_capture/finalize`` Trigger, ``/exploration/complete``
  = True, SIGINT/SIGTERM/shutdown) is idempotent: stop capturing, try the
  pending pairs one last time, ``queue.join()`` the writer, fsync the jsonl
  and atomically write ``session_meta.json``.  Capture stays closed afterwards.
* **Markers.**  ``/scan_coverage/markers`` uses RELIABLE + TRANSIENT_LOCAL
  (depth 1); each message carries the full state, so a late-joining RViz
  immediately gets the latest array.
"""

from __future__ import annotations

import collections
import datetime as _dt
import json
import os
import queue
import signal
import threading
import time
from typing import Optional

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

import message_filters
import tf2_ros

from .fisheye_geometry import FisheyeIntrinsics
from .pose_utils import should_capture, transform_stamped_to_matrix, validate_se3

try:  # Fable's visualiser (Section 2.6); the node must still run without it.
    from dt_capture_bridge.marker_visualizer import ScanCoverageVisualizer
    _VIS_IMPORT_ERROR: Optional[BaseException] = None
except Exception as _e:  # pragma: no cover - depends on the install
    ScanCoverageVisualizer = None  # type: ignore[assignment]
    _VIS_IMPORT_ERROR = _e

__all__ = ["KeyframeCaptureNode", "image_msg_to_cv2", "main"]

SESSION_SCHEMA_VERSION = 1


# --------------------------------------------------------------------------- #
# Image conversion (numpy fast path; cv_bridge fallback for exotic encodings)
# --------------------------------------------------------------------------- #
_ENCODINGS = {
    # encoding: (dtype, channels, cv2 conversion to BGR/gray or None)
    "rgb8": (np.uint8, 3, "RGB2BGR"),
    "bgr8": (np.uint8, 3, None),
    "rgba8": (np.uint8, 4, "RGBA2BGR"),
    "bgra8": (np.uint8, 4, "BGRA2BGR"),
    "mono8": (np.uint8, 1, None),
    "8UC1": (np.uint8, 1, None),
    "8UC3": (np.uint8, 3, None),
    "mono16": (np.uint16, 1, None),
    "16UC1": (np.uint16, 1, None),
    "rgb16": (np.uint16, 3, "RGB2BGR"),
    "bgr16": (np.uint16, 3, None),
}


def image_msg_to_cv2(msg: Image) -> np.ndarray:
    """``sensor_msgs/Image`` -> numpy array suitable for ``cv2.imwrite``.

    Colour images become BGR (8- or 16-bit), mono stays single-channel.
    Row padding (``step``) and big-endian 16-bit data are handled.
    """
    import cv2

    spec = _ENCODINGS.get(msg.encoding)
    if spec is None:
        from cv_bridge import CvBridge  # lazy: only for unusual encodings

        return CvBridge().imgmsg_to_cv2(msg, desired_encoding="bgr8")
    dtype, ch, conv = spec
    itemsize = np.dtype(dtype).itemsize
    row_bytes = msg.width * ch * itemsize
    if msg.step < row_bytes or len(msg.data) < msg.step * msg.height:
        raise ValueError(
            f"inconsistent Image: {msg.width}x{msg.height} {msg.encoding} step={msg.step} "
            f"len={len(msg.data)}")
    try:  # bytes / bytearray / array.array('B') / memoryview: zero-copy
        buf = np.frombuffer(msg.data, dtype=np.uint8)
    except TypeError:  # plain list (hand-built message)
        buf = np.asarray(msg.data, dtype=np.uint8)
    rows = buf[: msg.step * msg.height].reshape(msg.height, msg.step)[:, :row_bytes]
    dt = np.dtype(dtype).newbyteorder(">" if msg.is_bigendian else "<") if itemsize > 1 \
        else np.dtype(dtype)
    img = np.ascontiguousarray(rows).view(dt).astype(dtype, copy=False)
    img = img.reshape(msg.height, msg.width, ch) if ch > 1 else img.reshape(msg.height, msg.width)
    if conv is not None:
        img = cv2.cvtColor(img, getattr(cv2, "COLOR_" + conv))
    return np.ascontiguousarray(img)


def _stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _atomic_write_json(path: str, data: dict) -> None:
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2, sort_keys=False)
        f.write("\n")
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


def _default_intrinsics_path() -> Optional[str]:
    try:
        from ament_index_python.packages import get_package_share_directory

        p = os.path.join(get_package_share_directory("dt_robot_description"),
                         "config", "fisheye_intrinsics.yaml")
        return p if os.path.isfile(p) else None
    except Exception:
        return None


# --------------------------------------------------------------------------- #
# Node
# --------------------------------------------------------------------------- #
class _Pending:
    __slots__ = ("front", "rear", "t_front", "t_rear", "wall_arrival")

    def __init__(self, front: Image, rear: Image) -> None:
        self.front = front
        self.rear = rear
        self.t_front = Time.from_msg(front.header.stamp)
        self.t_rear = Time.from_msg(rear.header.stamp)
        self.wall_arrival = time.monotonic()


class KeyframeCaptureNode(Node):
    """Dual-fisheye keyframe recorder (see module docstring)."""

    def __init__(self, **kwargs) -> None:
        super().__init__("keyframe_capture_node", **kwargs)
        stamp_name = _dt.datetime.now().strftime("%Y%m%d_%H%M%S")
        p = self.declare_parameter
        p("session_dir", os.path.join("~", "dt_sessions", stamp_name))
        p("intrinsics_path", "")
        p("min_translation_m", 0.3)
        p("min_rotation_deg", 15.0)
        p("sync_queue_size", 15)
        p("sync_slop", 0.05)
        p("map_frame", "map")
        p("cam_rig_frame", "cam_rig_link")
        p("front_optical_frame", "fisheye_front_optical_frame")
        p("rear_optical_frame", "fisheye_rear_optical_frame")
        p("tf_timeout_sec", 1.0)
        p("publish_markers", True)
        # extras (all optional)
        p("front_image_topic", "/fisheye_front/image_raw")
        p("rear_image_topic", "/fisheye_rear/image_raw")
        p("image_qos", "reliable")             # 'reliable' | 'sensor_data'
        p("tf_poll_hz", 50.0)
        p("max_pending_pairs", 30)
        p("png_compression", 3)                 # 0..9 (cv2.IMWRITE_PNG_COMPRESSION)
        p("max_write_queue", 64)
        p("frustum_depth", 0.25)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        sd = str(g("session_dir")).strip() or os.path.join("~", "dt_sessions", stamp_name)
        self.session_dir = os.path.abspath(os.path.expanduser(sd))
        self.images_dir = os.path.join(self.session_dir, "images")
        os.makedirs(self.images_dir, exist_ok=True)
        self.jsonl_path = os.path.join(self.session_dir, "keyframes.jsonl")
        self.meta_path = os.path.join(self.session_dir, "session_meta.json")

        self.min_translation_m = float(g("min_translation_m"))
        self.min_rotation_deg = float(g("min_rotation_deg"))
        self.map_frame = str(g("map_frame"))
        self.cam_rig_frame = str(g("cam_rig_frame"))
        self.front_frame = str(g("front_optical_frame"))
        self.rear_frame = str(g("rear_optical_frame"))
        self.tf_timeout = Duration(seconds=float(g("tf_timeout_sec")))
        self.tf_timeout_wall = 10.0 * float(g("tf_timeout_sec"))
        self.max_pending = max(1, int(g("max_pending_pairs")))
        self._png_compression = int(np.clip(int(g("png_compression")), 0, 9))

        # ---- intrinsics (recorded into session_meta for the exporter) ----
        self.intrinsics_path, self.intrinsics, self.intrinsics_source = self._load_intrinsics(
            str(g("intrinsics_path")).strip())

        # ---- state ----
        self._lock = threading.RLock()        # executor-side state
        self._count_lock = threading.Lock()   # writer-side counter only
        self._closed = False
        self._finalized = False
        self._finalizing = False              # one caller owns drain/stop/meta
        self._finalize_owner: Optional[int] = None
        self._finalize_done = threading.Event()
        self._finalize_result: Optional[tuple] = None
        self._pending: "collections.deque[_Pending]" = collections.deque()
        self._T_prev: Optional[np.ndarray] = None
        self._next_index = self._recover_next_index()
        self._written = self._next_index  # lines already in keyframes.jsonl (resume)
        self._first_stamp: Optional[float] = None
        self._last_stamp: Optional[float] = None
        self.stats = collections.Counter()    # executor thread only
        self._write_errors = 0                # writer thread (under _count_lock)
        self._created_at = _dt.datetime.now().astimezone().isoformat()

        # ---- writer thread ----
        self._queue: "queue.Queue[Optional[dict]]" = queue.Queue(
            maxsize=max(1, int(g("max_write_queue"))))
        self._jsonl = open(self.jsonl_path, "a", encoding="utf-8")
        self._worker = threading.Thread(target=self._writer_loop, name="kf_writer", daemon=True)
        self._worker.start()

        # ---- TF ----
        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=30.0), node=self)
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # ---- markers ----
        self.visualizer = None
        self.marker_pub = None
        if bool(g("publish_markers")):
            if ScanCoverageVisualizer is None:
                self.get_logger().warn(
                    f"marker_visualizer unavailable ({_VIS_IMPORT_ERROR!r}); "
                    "/scan_coverage/markers will not be published")
            else:
                try:
                    from visualization_msgs.msg import MarkerArray

                    self.visualizer = ScanCoverageVisualizer(
                        frame_id=self.map_frame, frustum_depth=float(g("frustum_depth")))
                    latched = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                                         reliability=ReliabilityPolicy.RELIABLE,
                                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
                    self.marker_pub = self.create_publisher(
                        MarkerArray, "/scan_coverage/markers", latched)
                except Exception as e:  # never let visualisation kill capture
                    self.visualizer = None
                    self.get_logger().warn(f"cannot create ScanCoverageVisualizer: {e!r}")

        # ---- images ----
        if str(g("image_qos")).lower() == "sensor_data":
            img_qos = qos_profile_sensor_data
        else:
            img_qos = QoSProfile(depth=5, history=HistoryPolicy.KEEP_LAST,
                                 reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.VOLATILE)
        self._sub_front = message_filters.Subscriber(
            self, Image, str(g("front_image_topic")), qos_profile=img_qos)
        self._sub_rear = message_filters.Subscriber(
            self, Image, str(g("rear_image_topic")), qos_profile=img_qos)
        self._sync = message_filters.ApproximateTimeSynchronizer(
            [self._sub_front, self._sub_rear], int(g("sync_queue_size")), float(g("sync_slop")))
        self._sync.registerCallback(self._on_pair)
        self._poll_timer = self.create_timer(1.0 / max(1.0, float(g("tf_poll_hz"))),
                                             self._process_pending)

        # ---- finalize triggers ----
        self._srv = self.create_service(Trigger, "/keyframe_capture/finalize", self._on_finalize)
        latched_in = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._sub_complete = self.create_subscription(
            Bool, "/exploration/complete", self._on_exploration_complete, latched_in)

        self._write_meta(status="recording")
        self.get_logger().info(
            f"recording keyframes to {self.session_dir} "
            f"(>= {self.min_translation_m} m or >= {self.min_rotation_deg} deg; "
            f"intrinsics: {self.intrinsics_source})")

    # ------------------------------------------------------------------ setup
    def _load_intrinsics(self, path: str):
        candidates = [path] if path else []
        if not path:
            dp = _default_intrinsics_path()
            if dp:
                candidates.append(dp)
        for c in candidates:
            c = os.path.abspath(os.path.expanduser(c))
            try:
                return c, FisheyeIntrinsics.from_yaml(c), c
            except Exception as e:
                self.get_logger().error(f"cannot load intrinsics '{c}': {e!r}")
        self.get_logger().warn(
            "no fisheye_intrinsics.yaml found; recording the Section 2.4 default values")
        return None, FisheyeIntrinsics.default(), "builtin-default(Section 2.4)"

    def _recover_next_index(self) -> int:
        """Resume numbering if session_dir already holds keyframes (node restart)."""
        if not os.path.isfile(self.jsonl_path):
            return 0
        last = -1
        with open(self.jsonl_path, "r", encoding="utf-8") as f:
            for line in f:
                try:
                    last = max(last, int(json.loads(line)["index"]))
                except Exception:
                    continue
        if last >= 0:
            self.get_logger().warn(
                f"{self.jsonl_path} already has keyframes; continuing at index {last + 1}")
        return last + 1

    # ---------------------------------------------------------------- capture
    def _on_pair(self, front: Image, rear: Image) -> None:
        if self._closed:
            return
        self.stats["pairs_received"] += 1
        self._pending.append(_Pending(front, rear))
        while len(self._pending) > self.max_pending:
            self._pending.popleft()
            self.stats["pairs_dropped_pending_overflow"] += 1
            self.get_logger().warn("pending TF queue overflow; dropping oldest image pair",
                                   throttle_duration_sec=5.0)
        self._process_pending()

    def _lookup(self, frame: str, t: Time):
        """Non-blocking lookup; returns T_map_frame or None if not (yet) available."""
        try:
            if not self.tf_buffer.can_transform(self.map_frame, frame, t):
                return None
            return transform_stamped_to_matrix(
                self.tf_buffer.lookup_transform(self.map_frame, frame, t))
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException, tf2_ros.InvalidArgumentException):
            return None

    def _resolve(self, item: _Pending):
        T_rig = self._lookup(self.cam_rig_frame, item.t_front)
        if T_rig is None:
            return None
        T_f = self._lookup(self.front_frame, item.t_front)
        T_r = self._lookup(self.rear_frame, item.t_rear)
        if T_f is None or T_r is None:
            return None
        return T_rig, T_f, T_r

    def _expired(self, item: _Pending) -> bool:
        try:
            age = self.get_clock().now() - item.t_front
            if age > self.tf_timeout:
                return True
        except Exception:  # clock-type mismatch etc.; fall through to wall backstop
            pass
        return (time.monotonic() - item.wall_arrival) > self.tf_timeout_wall

    def _process_pending(self, final: bool = False) -> None:
        with self._lock:
            while self._pending:
                item = self._pending[0]
                poses = self._resolve(item)
                if poses is None:
                    if final or self._expired(item):
                        self._pending.popleft()
                        self.stats["pairs_dropped_tf"] += 1
                        self.get_logger().warn(
                            f"TF {self.map_frame}->{{{self.cam_rig_frame}, {self.front_frame}, "
                            f"{self.rear_frame}}} unavailable at t="
                            f"{_stamp_to_sec(item.front.header.stamp):.3f}; dropping pair",
                            throttle_duration_sec=5.0)
                        continue
                    return  # wait for TF; later pairs cannot be resolved earlier
                self._pending.popleft()
                self._consider(item, *poses)

    def _consider(self, item: _Pending, T_rig, T_f, T_r) -> None:
        if not (validate_se3(T_rig, 1e-4) and validate_se3(T_f, 1e-4)
                and validate_se3(T_r, 1e-4)):
            self.stats["pairs_dropped_invalid_pose"] += 1
            self.get_logger().warn("non-rigid TF result; dropping pair", throttle_duration_sec=5.0)
            return
        capture, d_t, d_r = should_capture(
            self._T_prev, T_rig, self.min_translation_m, self.min_rotation_deg)
        if not capture:
            self.stats["pairs_motion_rejected"] += 1
            return
        idx = self._next_index
        stamp = _stamp_to_sec(item.front.header.stamp)
        job = {
            "index": idx,
            "stamp_sec": stamp,
            "front_image": f"images/{idx:06d}_front.png",
            "rear_image": f"images/{idx:06d}_rear.png",
            "T_map_cam_rig": T_rig.tolist(),
            "T_map_front_optical": T_f.tolist(),
            "T_map_rear_optical": T_r.tolist(),
            "delta_translation_m": float(d_t),
            "delta_rotation_deg": float(d_r),
            "_front_msg": item.front,
            "_rear_msg": item.rear,
        }
        try:
            self._queue.put(job, timeout=2.0)
        except queue.Full:
            self.stats["keyframes_dropped_writer_busy"] += 1
            self.get_logger().error("disk writer queue full for 2 s; dropping keyframe")
            return
        self._next_index += 1
        self._T_prev = T_rig
        self._first_stamp = stamp if self._first_stamp is None else self._first_stamp
        self._last_stamp = stamp
        self.stats["keyframes_queued"] += 1
        self.get_logger().info(
            f"keyframe {idx:06d} t={stamp:.3f} dt={d_t:.3f} m dr={d_r:.1f} deg")
        self._publish_markers(idx, T_rig, T_f, T_r, item.front.header.stamp)

    def _publish_markers(self, idx, T_rig, T_f, T_r, stamp) -> None:
        if self.visualizer is None or self.marker_pub is None:
            return
        try:
            self.visualizer.add_keyframe(idx, T_rig, T_f, T_r)
            self.marker_pub.publish(self.visualizer.build_marker_array(stamp))
        except Exception as e:
            self.get_logger().warn(f"marker publish failed: {e!r}", throttle_duration_sec=10.0)

    # ---------------------------------------------------------------- writer
    def _writer_loop(self) -> None:
        import cv2

        png = [int(cv2.IMWRITE_PNG_COMPRESSION), self._png_compression]
        while True:
            job = self._queue.get()
            try:
                if job is None:
                    return
                for key, msg_key in (("front_image", "_front_msg"), ("rear_image", "_rear_msg")):
                    img = image_msg_to_cv2(job[msg_key])
                    final = os.path.join(self.session_dir, job[key])
                    tmp = final[:-4] + ".tmp.png"
                    if not cv2.imwrite(tmp, img, png):
                        raise IOError(f"cv2.imwrite failed for {tmp}")
                    os.replace(tmp, final)
                record = {k: v for k, v in job.items() if not k.startswith("_")}
                self._jsonl.write(json.dumps(record) + "\n")
                self._jsonl.flush()
                with self._count_lock:
                    self._written += 1
            except Exception as e:
                with self._count_lock:
                    self._write_errors += 1
                try:
                    self.get_logger().error(
                        f"failed to write keyframe {job.get('index') if job else '?'}: {e!r}")
                except Exception:
                    print(f"[keyframe_capture_node] write error: {e!r}", flush=True)
            finally:
                self._queue.task_done()

    # -------------------------------------------------------------- finalize
    def _on_finalize(self, request, response):
        ok, msg = self.finalize("service")
        response.success = ok
        response.message = msg
        return response

    def _on_exploration_complete(self, msg: Bool) -> None:
        if msg.data:
            self.get_logger().info("/exploration/complete received; finalizing session")
            self.finalize("exploration_complete")

    def finalize(self, reason: str = "manual") -> tuple:
        """Idempotent and safe to call concurrently.

        Exactly one caller drains the queue, stops the writer and writes
        session_meta.json.  A caller that arrives while that is in progress waits
        for it and returns the same (cached) result.
        """
        with self._lock:
            if self._finalized and self._finalize_result is not None:
                ok, msg = self._finalize_result
                return ok, f"already finalized: {msg}"
            if self._finalizing:
                owner_reentry = self._finalize_owner == threading.get_ident()
            else:
                owner_reentry = None
                self._finalizing = True
                self._finalize_owner = threading.get_ident()
                self._closed = True
                # One last non-blocking attempt for pairs whose TF may have arrived.
                try:
                    self._process_pending(final=True)
                except Exception as e:  # e.g. context already shut down
                    self.stats["pairs_dropped_tf"] += len(self._pending)
                    self._pending.clear()
                    self._safe_log("warn", f"pending pairs dropped at finalize: {e!r}")
        if owner_reentry is not None:
            if owner_reentry:
                # Re-entered on the owning thread (e.g. from a signal handler): waiting
                # here would deadlock, the outer call is still going to finish the job.
                return False, "finalize already in progress"
            self._finalize_done.wait()
            ok, msg = self._finalize_result or (False, "finalize failed")
            return ok, f"already finalized: {msg}"
        result = (False, "finalize failed")
        try:
            # Not holding self._lock while joining keeps the writer and callbacks independent.
            self._queue.join()
            self._queue.put(None)
            self._worker.join(timeout=10.0)
            with self._lock:
                try:
                    self._jsonl.flush()
                    os.fsync(self._jsonl.fileno())
                    self._jsonl.close()
                except Exception:
                    pass
                self._write_meta(status="finalized", reason=reason)
                msg = f"{self._written} keyframes in {self.session_dir}"
                result = (True, msg)
        finally:
            with self._lock:
                self._finalize_result = result
                self._finalized = True
                self._finalize_done.set()
        self._safe_log("info", f"session finalized ({reason}): {msg}")
        return True, msg

    def _safe_log(self, level: str, text: str) -> None:
        try:
            getattr(self.get_logger(), level)(text)
        except Exception:
            print(f"[keyframe_capture_node] {text}", flush=True)

    def _stats_snapshot(self) -> dict:
        stats = {k: int(v) for k, v in sorted(dict(self.stats).items())}
        with self._count_lock:
            stats["keyframes_written"] = int(self._written)
            stats["write_errors"] = int(self._write_errors)
        return stats

    def _write_meta(self, status: str, reason: Optional[str] = None) -> None:
        params = {}
        for name in ("session_dir", "intrinsics_path", "min_translation_m", "min_rotation_deg",
                     "sync_queue_size", "sync_slop", "map_frame", "cam_rig_frame",
                     "front_optical_frame", "rear_optical_frame", "tf_timeout_sec",
                     "publish_markers", "front_image_topic", "rear_image_topic", "image_qos",
                     "tf_poll_hz", "max_pending_pairs", "png_compression"):
            try:
                params[name] = self.get_parameter(name).value
            except Exception:
                pass
        try:
            use_sim_time = bool(self.get_parameter("use_sim_time").value)
        except Exception:
            use_sim_time = None
        meta = {
            "schema_version": SESSION_SCHEMA_VERSION,
            "status": status,
            "session_dir": self.session_dir,
            "created_at": self._created_at,
            "finalized_at": _dt.datetime.now().astimezone().isoformat()
            if status == "finalized" else None,
            "finalize_reason": reason,
            "num_keyframes": int(self._written),
            "keyframes_file": "keyframes.jsonl",
            "images_dir": "images",
            "first_stamp_sec": self._first_stamp,
            "last_stamp_sec": self._last_stamp,
            "intrinsics_path": self.intrinsics_path,
            "intrinsics_source": self.intrinsics_source,
            "intrinsics": self.intrinsics.to_dict(),
            "frames": {
                "map_frame": self.map_frame,
                "cam_rig_frame": self.cam_rig_frame,
                "front_optical_frame": self.front_frame,
                "rear_optical_frame": self.rear_frame,
            },
            "use_sim_time": use_sim_time,
            "parameters": params,
            "stats": self._stats_snapshot(),
        }
        try:
            _atomic_write_json(self.meta_path, meta)
        except Exception as e:
            self._safe_log("error", f"cannot write {self.meta_path}: {e!r}")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = KeyframeCaptureNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # `ros2 launch` + Ctrl-C delivers SIGINT twice (TTY + launch); a second signal
        # must not interrupt queue.join() and lose queued keyframes / session_meta.
        for sig in (signal.SIGINT, signal.SIGTERM):
            try:
                signal.signal(sig, signal.SIG_IGN)
            except (ValueError, OSError):  # not the main thread / unsupported
                pass
        if node is not None:
            try:
                node.finalize("shutdown")
            finally:
                try:
                    node.destroy_node()
                except Exception:  # context may already be shut down
                    pass
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
