"""CPU geometry only, with the real collision meshes and synthetic measurements."""
import copy
import unittest
import numpy as np
from collision_alignment_test import CFG, GEOMETRY, LEGS
from mission.collision import Collision
from mission.box_geometry import estimate_face, candidate_mask


class BoxGeometryTests(unittest.TestCase):
    def test_plane_estimation_and_partial_mask(self):
        depth = np.full((120, 160), 500, np.uint16)
        mask = np.zeros_like(depth, dtype=bool)
        mask[20:100, 30:130] = True
        k = np.array([[200, 0, 80], [0, 200, 60], [0, 0, 1.]])
        center, normal, corners, quality = estimate_face(depth, k, mask, np.zeros(5))
        self.assertTrue(candidate_mask(mask, depth.shape))
        np.testing.assert_allclose(center, [-.00125, -.00125, .5], atol=.002)
        np.testing.assert_allclose(normal, [0, 0, -1], atol=1e-8)
        self.assertLess(quality['plane_rms_m'], 1e-10)
        mask[:20, 30:130] = True
        self.assertFalse(candidate_mask(mask, depth.shape))

    def test_box_guard_adds_to_self_collision_and_rejects_bad_plane(self):
        checker = Collision(CFG, GEOMETRY)
        stamp = 10_000_000_000
        scene = dict(legs=LEGS, legs_ns=stamp, feedback_ns=stamp, base_ns=stamp,
                     map_body=np.eye(4).tolist(), command_rate_hz=100, velocity_limits=[1.]*7)
        points = np.zeros((2, 7))
        self.assertTrue(checker.check(points, scene, reference_ns=stamp), checker.last_failure)
        scene['box_plane'] = dict(point_map=[2, 0, 0], outward_map=[-1, 0, 0])
        self.assertTrue(checker.check(points, scene, reference_ns=stamp), checker.last_failure)
        scene['box_plane']['point_map'] = [-2, 0, 0]
        self.assertFalse(checker.check(points, scene, reference_ns=stamp))
        self.assertTrue(checker.last_reason.startswith('BOX_PLANE_CLEARANCE:'), checker.last_failure)
        scene['box_plane']['outward_map'] = [0, 0, 0]
        self.assertFalse(checker.check(points, scene, reference_ns=stamp))
        self.assertEqual(checker.last_reason, 'BOX_PLANE_INVALID')
        scene.pop('box_plane')
        scene['legs_ns'] = 0
        self.assertFalse(checker.check(points, scene, reference_ns=stamp))
        self.assertTrue(checker.last_reason.startswith('COLLISION_STATE_STALE'))


if __name__ == '__main__':
    unittest.main()
