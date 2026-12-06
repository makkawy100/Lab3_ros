import math, random, unittest, sys, pathlib
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'src/arm_control'))
from arm_control import kinematics as K

class KinematicsTest(unittest.TestCase):
    def test_home_pose(self):
        x, y, z = K.fk((0, 0, 0, 0))
        self.assertAlmostEqual(x, K.L2 + K.L3 + K.L_TOOL, 9)
        self.assertAlmostEqual(y, 0, 9)
        self.assertAlmostEqual(z, K.BASE_H + K.L1, 9)

    def test_dh_matches_closed_form(self):
        random.seed(3)
        for _ in range(500):
            q = [random.uniform(-1.57, 1.57) for _ in range(4)]
            self.assertLess(math.dist(K.fk(q), K.fk_closed_form(q)), 1e-12)

    def test_ik_of_fk_returns_same_position(self):
        random.seed(4)
        solved = 0
        for _ in range(500):
            q = [random.uniform(-1.4, 1.4) for _ in range(4)]
            p = K.fk(q)
            try:
                q2 = K.ik(*p)
            except K.IKError:
                continue
            solved += 1
            self.assertLess(math.dist(K.fk(q2), p), 1e-9)
            self.assertTrue(all(abs(v) <= K.LIMIT + 1e-9 for v in q2))
        self.assertGreater(solved, 250)

    def test_ik_recovers_angles_for_fixed_pitch(self):
        q = (0.4, 0.5, 0.6, -0.3)   # elbow-up, q3 > 0
        p = K.fk(q)
        sols = K.ik_all(*p, pitch=sum(q[1:]))
        self.assertTrue(any(max(abs(a - b) for a, b in zip(s, q)) < 1e-9 for s in sols))

    def test_unreachable(self):
        for p in [(0.4, 0, 0.1), (0.0, 0.0, 0.1), (0.2, 0, -0.05), (float('nan'), 0, 0.1)]:
            with self.assertRaises(K.IKError):
                K.ik(*p)

    def test_brief_example_poses(self):
        # The exact poses of the brief's section 4 command, plus the earlier demo poses.
        for p in [(0.1, 0.0, 0.2), (0.2, 0.1, 0.05), (0.2, -0.1, 0.1)]:
            q = K.ik(*p)
            self.assertLess(math.dist(K.fk(K.ik(*p)), p), 1e-9)
            self.assertTrue(all(abs(v) <= math.pi / 2 for v in q))     # inside the URDF limits

    def test_brief_dimensions(self):
        self.assertEqual((K.BASE_H, K.L1, K.L2, K.L3, K.L_TOOL), (0.071, 0.100, 0.128, 0.070, 0.110))
        self.assertAlmostEqual(K.fk((0, 0, 0, 0))[0], 0.128 + 0.070 + 0.110, places=9)   # home: stretched forward
        self.assertAlmostEqual(K.fk((0, 0, 0, 0))[2], 0.171, places=9)

if __name__ == '__main__':
    unittest.main()
