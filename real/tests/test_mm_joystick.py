"""Offline onboard MM checks. Never open a socket or construct a robot interface."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
import yaml

REAL = Path(__file__).resolve().parents[1]
ONBOARD = REAL / "scripts/mm_joystick"
SIM = REAL.parent / "sim/demo/scripts/mm_joystick"
sys.path.insert(0, str(ONBOARD))
import mm_joystick_pub as mm


class OnboardTest(unittest.TestCase):
    def test_retired_launcher_cannot_start_controller(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            shutil.copy2(REAL / "startup.sh", root)
            stub = root / "KpiDeployReal"
            stub.write_text("#!/bin/sh\ntouch controller_started\n")
            stub.chmod(0o755)
            result = subprocess.run(["bash", "startup.sh", "--mm", "--check-joy"],
                                    cwd=root, capture_output=True, timeout=5)
            self.assertEqual(result.returncode, 2)
            self.assertFalse((root / "controller_started").exists())

    def test_config(self):
        cfg = yaml.safe_load((REAL / "config/KpiConfig.yaml").read_text())["jakaminimimic_superzmq"]
        args = mm.build_argparser().parse_args([])
        self.assertEqual(args.input, "ros2")
        self.assertEqual(args.ros_topic, "/joy")
        self.assertEqual(args.bind, "tcp://127.0.0.1:28701")
        self.assertEqual(args.bind, cfg["zmq_connect"])
        self.assertEqual(cfg["motion_backend"], "legacy_arrival")
        self.assertEqual(cfg["joint_names"], list(mm.JAKA_JOINT_NAMES))
        self.assertTrue((REAL / "config" / cfg["policy_path"]).is_file())
        with np.load(args.db) as db:
            self.assertAlmostEqual(float(db["fps"].item()) * cfg["dt_s"], 1.0)

    def test_joy_levels_and_timeout(self):
        args = mm.build_argparser().parse_args([
            "--db", "mm_db_v5.npz", "--input", "ros2", "--ros-topic", "/joy",
            "--axes", "1", "3", "0", "--deadzone", "0.4",
        ])
        src = mm.AxesSource([args.vx_levels, args.vy_levels, args.wz_levels],
                            args.axes, args.axis_signs, float(np.float32(args.deadzone)))
        for axes, target in [
            ([0.4, 0.4, 0, -0.4], [0, 0, 0]),
            ([-0.8, 0.401, 0, 0.5], [0.3, 0.3, -0.6]),
            ([1, -1, 0, -1], [-0.5, -0.3, 0.6]),
            ([], [0, 0, 0]),
        ]:
            src._update(np.asarray(axes, np.float32))
            np.testing.assert_array_equal(src.command(), target)
        with patch.object(mm.time, "monotonic", side_effect=[1.0, 1.49, 1.5]):
            src._update([0, 1, 0, 0])
            np.testing.assert_array_equal(src.command(), [0.3, 0, 0])
            np.testing.assert_array_equal(src.command(), [0, 0, 0])

    def test_standalone_matches_sim(self):
        script = "0,0,0,2;0.3,0,0,2;0,0.3,-0.6,1;-0.5,0,0,1;0,0,0,2"
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            local = root / "scripts/mm_joystick"
            shutil.copytree(ONBOARD, local, ignore=shutil.ignore_patterns("__pycache__"))
            for folder, name in ((local, "real"), (SIM, "sim")):
                cli = [sys.executable, "-E", str(folder / "mm_joystick_pub.py"), "--offline",
                       "--script", script, "--record", str(root / (name + ".npz"))]
                if folder == SIM:
                    cli += ["--db", str(SIM / "mm_db_v5.npz")]
                subprocess.run(cli, cwd=root, check=True, timeout=60, stdout=subprocess.DEVNULL,
                               env={**os.environ, "OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "1"})
            with np.load(root / "real.npz") as real, np.load(root / "sim.npz") as sim:
                self.assertGreater(len(real["cmd"]), 390)
                for key in ("joint_names", "cmd", "mm_frame", "joint_pos", "body_pos_w",
                            "body_quat_w", "root_pos", "root_yaw", "stopped"):
                    np.testing.assert_array_equal(real[key], sim[key], err_msg=key)


if __name__ == "__main__":
    unittest.main()
