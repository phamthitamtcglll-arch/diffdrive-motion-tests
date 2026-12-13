"""Optional, offline ROS 2 bag input for motioncheck."""
from collections import deque
import math

ODOMETRY = "nav_msgs/msg/Odometry"
SKEW_NS = 10_000_000


def pose(msg):
    p = msg.pose.pose
    q = p.orientation
    if not all(math.isfinite(v) for v in (p.position.x, p.position.y, q.x, q.y, q.z, q.w)):
        raise ValueError("non-finite pose")
    if abs(math.hypot(q.x, q.y, q.z, q.w) - 1) > 1e-3:
        raise ValueError("expected a unit quaternion")
    yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
    return p.position.x, p.position.y, yaw


def synchronize(messages, start_ns=None):
    """Pair in header order, once per sample. Stream 0 is wheel odometry."""
    queues = [deque(), deque()]
    last = [None, None]
    frames = [None, None]
    origin = None
    for side, msg in messages:
        stamp = msg.header.stamp
        t = stamp.sec*1_000_000_000 + stamp.nanosec
        if not 0 <= stamp.nanosec < 1_000_000_000:
            raise ValueError("invalid nanosecond field")
        if start_ns is not None and t < start_ns - (SKEW_NS if side == 0 else 0):
            continue
        if last[side] is not None and t <= last[side]:
            raise ValueError("duplicate or reversed header time")
        last[side] = t
        frame = (msg.header.frame_id, msg.child_frame_id)
        if frames[side] is not None and frames[side] != frame:
            raise ValueError("frame changed during capture")
        frames[side] = frame
        queues[side].append((t, pose(msg)))
        if len(queues[side]) > 4096:
            raise ValueError("too many unpaired samples")
        wheels, truth = queues
        while wheels and truth:
            delta = wheels[0][0] - truth[0][0]
            if abs(delta) > SKEW_NS:
                (wheels if delta < 0 else truth).popleft()
                continue
            _, o = wheels.popleft()
            ts, g = truth.popleft()
            if origin is None:
                if start_ns is not None and ts - start_ns > 50_000_000:
                    raise ValueError("no matching sample near requested start")
                origin = ts
            yield ((ts-origin)*1e-9, *o, *g)
            if ts-origin >= 3_000_000_000:
                return
    if origin is None:
        raise ValueError("no paired odometry within 10 ms")


def read_bag(path, odom, truth, start_ns=None):
    try:
        from rosbags.rosbag2 import Reader
        from rosbags.typesys import Stores, get_typestore
    except ImportError as exc:
        raise ValueError("install the bag extra with python -m pip install '.[bag]'") from exc
    if not odom or not truth or odom == truth:
        raise ValueError("supply two distinct odometry topics")
    if not path.is_dir() or not (path / "metadata.yaml").is_file():
        raise ValueError("expected a ROS 2 bag directory containing metadata.yaml")
    store = get_typestore(Stores.ROS2_JAZZY)
    try:
        with Reader(path) as reader:
            connections = []
            for topic in (odom, truth):
                matches = [c for c in reader.connections if c.topic == topic]
                if len(matches) != 1 or matches[0].msgtype != ODOMETRY:
                    raise ValueError(f"expected one {ODOMETRY} connection for {topic}")
                if matches[0].ext.serialization_format != "cdr":
                    raise ValueError("only CDR serialization supported")
                connections.extend(matches)
            messages = ((int(c.topic == truth), store.deserialize_cdr(data, ODOMETRY))
                        for c, _, data in reader.messages(connections=connections))
            return list(synchronize(messages, start_ns))
    except Exception as exc:
        raise ValueError(f"cannot decode bag: {exc}") from exc
