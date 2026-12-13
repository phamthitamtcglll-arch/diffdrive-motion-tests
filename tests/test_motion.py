import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from motioncheck import CASES, evaluate, expected, synthetic, wrap


class Tests(unittest.TestCase):
    def run_cli(self, *args, status=0):
        p = subprocess.run([sys.executable, "-m", "motioncheck", *args], text=True, capture_output=True)
        self.assertEqual(p.returncode, status, p.stderr + p.stdout)
        return p.stdout

    def test_demo(self):
        with tempfile.TemporaryDirectory() as tmp:
            for fault in (False, True):
                folder = Path(tmp) / str(fault)
                self.run_cli("demo", folder, *(["--fault"] if fault else []))
                for case in CASES:
                    data = json.loads(self.run_cli("check", case, folder/(case+".csv"), status=int(fault)))
                    self.assertAlmostEqual(data["peaks"]["drift_m"], 0.12 if fault else 0)
                    self.assertEqual(data["failed"], ["drift_m"] if fault else [])
                self.run_cli("demo", folder, status=2)

    def test_batch_keeps_single_failure(self):
        with tempfile.TemporaryDirectory() as tmp:
            a, b = Path(tmp)/"a", Path(tmp)/"b"
            self.run_cli("demo", a)
            self.run_cli("demo", b)
            good = json.loads(self.run_cli("summarize", a, b))
            self.assertEqual(good["trials"], 2)
            self.assertFalse(good["failed"])
            from motioncheck import save
            save(b/"spin.csv", synthetic("spin", True))
            result = json.loads(self.run_cli("summarize", a, b, status=1))
            self.assertEqual(result["failed"], [dict(trial=2, case="spin", metrics=["drift_m"])])
            stats = result["cases"]["spin"]["peak_stats"]["drift_m"]
            self.assertEqual(stats["worst_trial"], 2)
            self.assertAlmostEqual(stats["mean"], 0.06)
            self.assertAlmostEqual(stats["sample_sd"], 0.12/math.sqrt(2))

    def test_batch_rejects_missing_or_duplicate_trials(self):
        with tempfile.TemporaryDirectory() as tmp:
            a = Path(tmp)/"a"
            self.run_cli("demo", a)
            self.run_cli("summarize", a, status=2)
            self.run_cli("summarize", a, a, status=2)
            self.run_cli("summarize", a, Path(tmp)/"b", status=2)

    def test_analytic_endpoints(self):
        self.assertAlmostEqual(expected("straight", 3)[0], 0.6)
        self.assertAlmostEqual(expected("reverse", 3)[0], -0.45)
        self.assertAlmostEqual(expected("spin", 3)[2], 1.8)
        x, y, a = expected("arc", 3)
        self.assertAlmostEqual(x, 0.41941759, places=6)
        self.assertAlmostEqual(y, 0.28693901, places=6)
        self.assertAlmostEqual(a, 1.2)

    def test_frame_alignment_and_wrap(self):
        rows = [(i/50, 1, 2, wrap(3+0.012*i), -2, 0, 0.012*i) for i in range(151)]
        self.assertFalse(evaluate("spin", rows)["failed"])
        rows = [(i/50, 3, 2+0.004*i, math.pi/2, 0.004*i, 0, 0) for i in range(151)]
        self.assertFalse(evaluate("straight", rows)["failed"])

    def test_stuck_but_consistent(self):
        rows = [(i/50, 0, 0, 0, 0, 0, 0) for i in range(151)]
        self.assertEqual(evaluate("straight", rows)["failed"], ["motion_m"])
        self.assertEqual(evaluate("spin", rows)["failed"], ["motion_rad"])

    def test_midpoint_failure(self):
        rows = list(synthetic("straight", False))
        rows[50] = (1, 0.2, 0, 0.2, 0.2, 0, 0)
        result = evaluate("straight", rows)
        self.assertEqual(result["failed"], ["drift_rad"])
        self.assertEqual(result["peak_time_s"]["drift_rad"], 1)

    def test_bad_time(self):
        rows = list(synthetic("straight", False))
        for bad in ([], rows[1:], rows[:80], rows[:20]+rows[30:], rows[:50]+rows[49:]):
            with self.assertRaises(ValueError):
                evaluate("straight", bad)

    def test_invalid_csv(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)/"test.csv"
            for raw in ("bad header", "t,odom_x,odom_y,odom_yaw,truth_x,truth_y,truth_yaw\n0,nan,0,0,0,0,0"):
                p.write_text(raw)
                self.run_cli("check", "spin", p, status=2)

    def test_world_contract(self):
        robot = ET.parse("sim/bench.sdf").find(".//model[@name='cart']")
        drive, pose = robot.findall("plugin")
        self.assertEqual(drive.findtext("odom_topic"), "/bench/wheels")
        self.assertEqual(pose.findtext("odom_topic"), "/bench/truth")
        centers = []
        for side in ("left", "right"):
            joint = drive.findtext(side+"_joint")
            child = robot.findtext(f"joint[@name='{joint}']/child")
            link = robot.find(f"link[@name='{child}']")
            centers.append(float(link.findtext("pose").split()[1]))
            self.assertEqual(float(link.findtext(".//radius")), float(drive.findtext("wheel_radius")))
            # Bound the edge-to-edge variation in track to 1% of center spacing.
            width = float(link.findtext(".//length"))
            self.assertGreater(width, 0)
            self.assertLessEqual(width, 0.01*float(drive.findtext("wheel_separation")))
        self.assertAlmostEqual(centers[0]-centers[1], float(drive.findtext("wheel_separation")))
