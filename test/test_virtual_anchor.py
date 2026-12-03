import unittest
import numpy as np
import math
import sys
import os

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'scripts')))
from aruco27_anchor_autoland import VirtualMagneticAnchor

class TestVirtualMagneticAnchor(unittest.TestCase):
    def setUp(self):
        self.anchor = VirtualMagneticAnchor(
            d_cam_cog=np.array([0.0, -0.05, 0.0], dtype=np.float32),
            alpha=0.35,
            v_max=0.25,
            kp_radial=1.2,
            d_theta=1.8,
            hold_timeout=3.0
        )

    def test_initialization(self):
        p_cam = np.array([0.5, 0.0, 1.0], dtype=np.float32)
        ok, reason = self.anchor.update_observation(p_cam, dt=0.045, vehicle_att=(0.0, 0.0, 0.0))
        self.assertTrue(ok)
        self.assertEqual(reason, "INITIALIZED")
        self.assertTrue(self.anchor.anchor_valid)
        # Check CoG offset: x=0.5, y=-0.05, z=1.0
        self.assertAlmostEqual(self.anchor.v_anchor[0], 0.5, places=2)
        self.assertAlmostEqual(self.anchor.v_anchor[1], -0.05, places=2)

    def test_opposite_direction_rejection(self):
        # Initialize anchor at forward +0.5m
        self.anchor.update_observation(np.array([0.5, 0.0, 1.0], dtype=np.float32), dt=0.045, vehicle_att=(0.0, 0.0, 0.0))
        prev_x = self.anchor.v_anchor[0]

        # Send an impossible opposite direction observation (backward -0.5m)
        p_opposite = np.array([-0.5, 0.0, 1.0], dtype=np.float32)
        ok, reason = self.anchor.update_observation(p_opposite, dt=0.045, vehicle_att=(0.0, 0.0, 0.0))
        self.assertFalse(ok)
        self.assertIn("REJECT_OPPOSITE", reason)
        # Previous anchor must NOT be corrupted!
        self.assertAlmostEqual(self.anchor.v_anchor[0], prev_x, places=2)

    def test_kinematic_clamping(self):
        # Initialize at [0.5, 0.0, 1.0]
        self.anchor.update_observation(np.array([0.5, 0.0, 1.0], dtype=np.float32), dt=0.045, vehicle_att=(0.0, 0.0, 0.0))
        # Sudden huge jump to [1.5, 0.0, 1.0] in 45ms
        p_jump = np.array([1.5, 0.0, 1.0], dtype=np.float32)
        ok, reason = self.anchor.update_observation(p_jump, dt=0.045, vehicle_att=(0.0, 0.0, 0.0))
        self.assertTrue(ok)
        # Delta must be clamped to ~0.134m, smoothed with alpha=0.35
        # The change should be much less than the 1.0m jump
        change = self.anchor.v_anchor[0] - 0.5
        self.assertLess(change, 0.1)

    def test_zero_curl_and_tangential_damping(self):
        # Anchor is straight ahead: r = [0.4, 0.0]
        self.anchor.update_observation(np.array([0.4, 0.05, 1.0], dtype=np.float32), dt=0.045, vehicle_att=(0.0, 0.0, 0.0))
        
        # Drone has positive rightward tangential velocity (orbiting clockwise: vy = +0.2 m/s)
        v_drone = np.array([0.0, 0.2, 0.0], dtype=np.float32)
        vx, vy, dist, angle = self.anchor.compute_guidance_velocity(v_drone)

        # 1. Forward radial pull must be positive (pulling towards target ahead)
        self.assertGreater(vx, 0.0)
        # 2. Tangential command must be NEGATIVE to actively cancel rightward swirl!
        self.assertLess(vy, 0.0)
        # 3. Speed limit must be respected
        speed = math.sqrt(vx**2 + vy**2)
        self.assertLessEqual(speed, self.anchor.v_max + 1e-5)

    def test_dead_reckoning_hold_over(self):
        # Initialize anchor at [0.5, 0.0, 1.0]
        self.anchor.update_observation(np.array([0.5, 0.05, 1.0], dtype=np.float32), dt=0.045, vehicle_att=(0.0, 0.0, 0.0))
        self.assertFalse(self.anchor.is_holding)

        # Drone flies forward at 0.2 m/s while target is occluded (no vision update)
        v_body = np.array([0.2, 0.0, 0.0], dtype=np.float32)
        omega = np.array([0.0, 0.0, 0.0], dtype=np.float32)

        # 10 steps of 0.1s dead-reckoning (1 second total)
        for _ in range(10):
            ok = self.anchor.dead_reckon(dt=0.1, v_body=v_body, omega_body=omega)
            self.assertTrue(ok)

        self.assertTrue(self.anchor.is_holding)
        # Anchor relative forward distance should have decreased by ~0.2m (from 0.5 to ~0.3)
        self.assertAlmostEqual(self.anchor.v_anchor[0], 0.3, places=1)

if __name__ == '__main__':
    unittest.main()
