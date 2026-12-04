import csv
import json
from pathlib import Path
import random
import tempfile
import unittest

from racing.simulation.forward_camera import ForwardCameraRig
from racing.simulation.integrated_benchmark import benchmark
from racing.simulation.integrated_replay import aligned
from racing.simulation.local_arc_benchmark import environment
from racing.simulation.tracks import Track
from racing.simulation.vehicle import Vehicle


class FitHarnessTests(unittest.TestCase):
    def test_camera_skips_unseen_near_points(self):
        cfg,_=environment("nominal")
        rig=ForwardCameraRig(cfg,42)
        track=Track([(0.,0.),(4.,0.)],.45)
        car=Vehicle(1.,.08,0.)
        frame=rig._camera(0.,car,track,cfg["camera"],random.Random(42))
        self.assertTrue(frame.valid)
        self.assertGreater(frame.centerline[0][0],.21)
        self.assertGreaterEqual(len(frame.centerline),2)

    def test_replay_alignment_requires_one_causal_command(self):
        with tempfile.TemporaryDirectory() as path:
            run=Path(path)
            (run/"control.csv").write_text("now_s\n1.0\n1.1\n")
            (run/"command.csv").write_text("t\n1.01\n1.11\n")
            self.assertEqual(len(list(aligned(run))),2)
            (run/"command.csv").write_text("t\n.99\n1.11\n")
            with self.assertRaises(ValueError):list(aligned(run))

    def test_post_s_corner_comparison(self):
        for case in ("nominal","reassembled"):
            for mode in ("baseline","integrated"):
                r=benchmark(case,mode,duration=12.,mounted_camera=True,
                            post_s_trial=True,strict_front=False)
                print("POST_S_BENCHMARK "+json.dumps(r,allow_nan=False),flush=True)
                self.assertTrue(r["post_s_trial"])
                self.assertEqual(r["assumed_post_s"],mode=="integrated")
                self.assertEqual(r["laps_completed"],0)
                self.assertFalse(r["usable_for_control"])

    def test_mounted_camera_comparison(self):
        for case in ("nominal","reassembled"):
            for mode in ("baseline","integrated"):
                r=benchmark(case,mode,duration=12.,mounted_camera=True)
                print("MOUNTED_BENCHMARK "+json.dumps(r,allow_nan=False),flush=True)
                self.assertTrue(r["mounted_camera"])
                self.assertFalse(r["usable_for_control"])


if __name__=="__main__":unittest.main()
