"""Drive only the isolated bench started by run.sh. All durations use sim stamps."""
import math
import os
from pathlib import Path
import sys
import time
from collections import deque

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data

from motioncheck import CASES, DURATION, save


def sample(msg):
    t = msg.header.stamp
    p = msg.pose.pose
    q = p.orientation
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    return (t.sec*1_000_000_000+t.nanosec, p.position.x, p.position.y, yaw, msg)


def write_bag(destination, pairs):
    """Save the original paired messages after stopping the cart."""
    import rosbag2_py
    from rclpy.serialization import serialize_message

    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(destination), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    topics = ("/bench/wheels", "/bench/truth")
    try:
        for topic in topics:
            writer.create_topic(rosbag2_py.TopicMetadata(
                id=0, name=topic, type="nav_msgs/msg/Odometry", serialization_format="cdr"))
        for pair in pairs:
            for topic, sample_data in zip(topics, pair):
                writer.write(topic, serialize_message(sample_data[-1]), sample_data[0])
    finally:
        writer.close()


def capture(directory):
    rclpy.init()
    node = rclpy.create_node("motion_bench")
    pub = node.create_publisher(Twist, "/bench/cmd_vel", 10)
    wheels, truth = deque(maxlen=200), deque(maxlen=200)
    for topic, queue in (("wheels", wheels), ("truth", truth)):
        node.create_subscription(Odometry, "/bench/"+topic,
                                 lambda msg, q=queue: q.append(sample(msg)), qos_profile_sensor_data)

    recording = os.environ.get("MOTIONCHECK_BAGS") == "1"
    pairs = []

    def pair():
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline:
            if wheels and truth and pub.get_subscription_count():
                delta = wheels[0][0] - truth[0][0]
                if abs(delta) <= 10_000_000:
                    o, g = wheels.popleft(), truth.popleft()
                    if recording:
                        pairs.append((o, g))
                    return g[0], *o[1:4], *g[1:4]
                (wheels if delta < 0 else truth).popleft()
            else:
                rclpy.spin_once(node, timeout_sec=0.1)
        raise TimeoutError("no paired feedback within 30 s, check Gazebo and bridge logs")

    try:
        for case, (v, w) in CASES.items():
            cmd = Twist()
            start = pair()[0]
            stamp = start
            while stamp-start < 1_000_000_000:
                pub.publish(Twist())
                stamp, *pose = pair()
            cmd.linear.x, cmd.angular.z = v, w
            start = stamp
            if recording:
                pairs[:] = pairs[-1:]
            rows = [(0.0, *pose)]
            while stamp-start < DURATION*1e9:
                pub.publish(cmd)
                stamp, *pose = pair()
                rows.append(((stamp-start)*1e-9, *pose))
            pub.publish(Twist())
            save(directory / (case + ".csv"), rows)
            if recording:
                write_bag(directory / (case + "-bag"), pairs)
                pairs.clear()
            print(case, len(rows), "paired observations", flush=True)
    finally:
        if rclpy.ok():
            pub.publish(Twist())
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    capture(Path(sys.argv[1]))
