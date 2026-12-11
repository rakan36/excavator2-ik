import copy
import math
import random
import unittest

from excavator_ik import forward, inverse, load_config


class KinematicsTests(unittest.TestCase):
    def setUp(self):
        self.config = load_config()

    def test_known_geometry(self):
        c = copy.deepcopy(self.config)
        c['signs'] = dict.fromkeys(('boom', 'arm', 'bucket'), 1)
        c['offsets_deg'] = dict.fromkeys(('boom', 'arm', 'bucket'), 0)
        c['joint_scales'] = dict.fromkeys(('boom', 'arm', 'bucket'), 1.0)
        c['joint_limits_deg'] = dict.fromkeys(('boom', 'arm', 'bucket'), [-180, 180])
        pose = forward(dict(boom=90, arm=-90, bucket=90), c)
        self.assertAlmostEqual(pose['x_m'], 0.13)
        self.assertAlmostEqual(pose['z_m'], 0.35)

    def test_sampled_inverse_round_trips(self):
        rng = random.Random(573)
        for _ in range(300):
            q = {j: rng.uniform(*bounds) for j, bounds in self.config['joint_limits_deg'].items()}
            p = forward(q, self.config)
            solutions = inverse(p['x_m'], p['z_m'], q['bucket'], self.config, seed=q)
            self.assertTrue(solutions, q)
            for j in q:
                self.assertAlmostEqual(solutions[0]['joint_angles_deg'][j], q[j], places=7)

    def test_joint_limit_corners(self):
        for b in (-60.0, 5.0):
            for a in (52.0, 112.0):
                for k in (0.0, 90.0):
                    q = dict(boom=b, arm=a, bucket=k)
                    p = forward(q, self.config)
                    self.assertTrue(inverse(p['x_m'], p['z_m'], k, self.config))

    def test_bucket_endpoint_change_preserves_geometry(self):
        old = copy.deepcopy(self.config)
        old['joint_scales']['bucket'] = 1.0
        for raw in (20300, 21000, 23000, 23961):
            q_old = dict(boom=-14.45, arm=60.18, bucket=(raw-20300)/3900*90)
            q_new = dict(q_old, bucket=(raw-20300)/3661*90)
            a, b = forward(q_old, old), forward(q_new, self.config)
            self.assertAlmostEqual(a['x_m'], b['x_m'], places=12)
            self.assertAlmostEqual(a['z_m'], b['z_m'], places=12)

    def test_outside_reach(self):
        self.assertEqual(inverse(1.0, 0.0, 90.0, self.config), [])

    def test_geometrically_reachable_but_outside_joint_limits(self):
        c = copy.deepcopy(self.config)
        c['joint_limits_deg']['boom'] = [-180, 180]
        p = forward(dict(boom=120, arm=80, bucket=90), c)
        self.assertEqual(inverse(p['x_m'], p['z_m'], 90, self.config), [])

    def test_invalid_readings_rejected(self):
        for q in (dict(boom=40.11, arm=0, bucket=29.79),
                  dict(boom=0, arm=60, bucket=float('nan'))):
            with self.assertRaises(ValueError):
                forward(q, self.config)

    def test_bucket_limit_and_nan_target(self):
        for values in ((0.2, 0.1, 91), (float('nan'), 0.1, 90)):
            with self.assertRaises(ValueError):
                inverse(*values, self.config)


if __name__ == '__main__':
    unittest.main()
