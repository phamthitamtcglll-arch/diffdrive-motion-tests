"""Round-trip synthetic ROS 2 messages without a ROS installation."""
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

from motionbag import ODOMETRY


@unittest.skipUnless(importlib.util.find_spec("rosbags"), "install the bag extra")
class BagTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name) / "test bag"

    def record(self, storage="MCAP", bias=0, skew=1_000_000, invalid=False):
        import numpy as np
        from rosbags.rosbag2 import StoragePlugin, Writer
        from rosbags.typesys import Stores, get_typestore

        store = get_typestore(Stores.ROS2_JAZZY)
        types = store.types
        def geo(name, *args):
            return types["geometry_msgs/msg/" + name](*args)

        z = geo("Vector3", 0., 0., 0.)
        twist = geo("TwistWithCovariance", geo("Twist", z, z), np.zeros(36))
        with Writer(self.folder, version=9, storage_plugin=StoragePlugin[storage]) as writer:
            conns = [writer.add_connection(topic, ODOMETRY, typestore=store)
                     for topic in ("/odom", "/truth")]
            for i in range(151):
                for side, conn in enumerate(conns):
                    ns = 1_000_000_000 + i*20_000_000 + (0 if side else skew)
                    stamp = types["builtin_interfaces/msg/Time"](*divmod(ns, 10**9))
                    header = types["std_msgs/msg/Header"](stamp, "odom")
                    point = geo("Point", i*(0.004 + (0 if side else bias)), 0., 0.)
                    q = geo("Quaternion", 0., 0., 0., 0. if invalid else 1.)
                    pose = geo("PoseWithCovariance", geo("Pose", point, q), np.zeros(36))
                    msg = types[ODOMETRY](header, "base", pose, twist)
                    # Storage times deliberately differ from header time.
                    writer.write(conn, i*500_000 + side, store.serialize_cdr(msg, ODOMETRY))

    def score(self, status, *opts):
        p = subprocess.run([sys.executable, "-m", "motioncheck", "bag", "straight",
                            self.folder, "--odom", "/odom", "--truth", "/truth", *opts],
                           capture_output=True, text=True)
        self.assertEqual(p.returncode, status, p.stderr + p.stdout)
        self.assertNotIn("Traceback", p.stderr)
        return json.loads(p.stdout) if status != 2 else p.stderr

    def test_mcap(self):
        self.record()
        path = self.folder.parent/"export.csv"
        result = self.score(0, "--start-ns", "1000000000", "--export", path)
        self.assertEqual(result["samples"], 151)
        self.assertEqual(result["duration_s"], 3)
        self.assertEqual(len(path.read_text().splitlines()), 152)
        self.score(2, "--export", path)
        self.score(2, "--start-ns", "500000000")
        self.score(2, "--start-ns", "2000000000")
        self.score(2, "--truth", "/odom")
        self.score(2, "--truth", "/missing")

    def test_sqlite_with_drift(self):
        self.record("SQLITE3", bias=0.001)
        result = self.score(1)
        self.assertEqual(result["failed"], ["drift_m"])
        self.assertAlmostEqual(result["peaks"]["drift_m"], 0.15)

    def test_invalid_quaternion(self):
        self.record(invalid=True)
        self.assertIn("quaternion", self.score(2))

    def test_skew_boundary(self):
        self.record(skew=10_000_000)
        self.assertEqual(self.score(0)["samples"], 151)

    def test_no_overlap(self):
        self.record(skew=5_000_000_000)
        self.assertIn("no paired", self.score(2))
