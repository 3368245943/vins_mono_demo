"""Scale anchoring regression tests for the offline reconstruction tool."""
import unittest

import numpy as np

from refine_local_poses import lock_scale


class ScaleTests(unittest.TestCase):
    @staticmethod
    def row(index, center, rotation):
        return index, 0, np.asarray(center), rotation, np.eye(3), f"{index}.jpg", (640, 480)

    def test_reference_basis_and_common_scale(self):
        r0 = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
        t0 = np.array([0.4, -0.1, 0.2])
        ref = self.row(0, t0, r0)
        c1, c2 = np.array([.10, 0, 0]), np.array([-.20, 0, 0])
        old1 = self.row(1, t0 + .35*(r0@c1), r0)
        old2 = self.row(2, t0 + .35*(r0@c2), r0)
        pairs, scale = lock_scale(ref, [(old1, np.eye(3), c1), (old2, np.eye(3), c2)])
        self.assertEqual(len(pairs), 2)
        self.assertAlmostEqual(scale, .35)
        np.testing.assert_allclose(pairs[1][1][2], old2[2])
        np.testing.assert_allclose(pairs[0][1][3], r0)

    def test_rejects_sign_flip_and_incompatible_scales(self):
        I = np.eye(3)
        ref = self.row(0, [0, 0, 0], I)
        a = self.row(1, [.05, 0, 0], I)
        b = self.row(2, [.20, 0, 0], I)
        self.assertEqual(lock_scale(ref, [(a, I, [.1, 0, 0]), (b, I, [-.1, 0, 0])]), ([], None))
        self.assertEqual(lock_scale(ref, [(a, I, [.1, 0, 0]), (b, I, [.1, 0, 0])]), ([], None))


if __name__ == "__main__":
    unittest.main()
