"""Variable horizon selection (no simulator required)."""
import unittest

import numpy as np

from planning.direct_collocation import objective_breakdown, optimize_duration, plan_trajectory
from planning.mock_environment import make_empty_environment


class TestVariableTime(unittest.TestCase):
    def setUp(self):
        self.start = np.array([2., 1.5, 0., 0.])
        self.goal = np.array([4., 1.5, 0., 0.])
        self.env = make_empty_environment()
        self.cfg = dict(N=20, T=10.0, max_speed=0.5, smoothness_weight=1.0,
                        robot_length=0.7, robot_width=0.31, r_safety=0.05,
                        astar_resolution=0.1, astar_clearance=0.01,
                        footprint_model="three_circle", footprint_yaw_mode="path_tangent",
                        footprint_yaw=0.15, footprint_max_yaw_rate=0.5)

    def solve(self, weight):
        result = optimize_duration(self.start, self.goal, self.env, self.cfg,
                                   time_weight=weight, T_min=4.0, T_max=12.0)
        self.assertTrue(result["success"], result["return_status"])
        cost = result["objective_breakdown"]
        self.assertAlmostEqual(cost["total"], result["objective"], places=7)
        self.assertAlmostEqual(cost["time"], weight * result["optimized_T"])
        self.assertAlmostEqual(cost["time_pct"] + cost["input_pct"], 100.0)
        return result

    def test_time_penalty_selects_shorter_duration_and_consistent_dynamics(self):
        slow, fast = self.solve(0.001), self.solve(0.2)
        self.assertLess(fast["optimized_T"], slow["optimized_T"] - 0.5)
        for result in (slow, fast):
            self.assertTrue(result["provisional"])
            self.assertEqual(result["initial_T"], self.cfg["T"])
            t, x, u = result["t"], result["x"], result["u"]
            self.assertAlmostEqual(t[-1], result["optimized_T"])
            self.assertGreaterEqual(t[-1], 4.0 - 1e-6)
            self.assertLessEqual(t[-1], 12.0 + 1e-6)
            h = np.diff(t)[:, None]
            np.testing.assert_allclose(x[0], self.start, atol=1e-6)
            np.testing.assert_allclose(x[-1], self.goal, atol=1e-6)
            np.testing.assert_allclose(x[1:, :2], x[:-1, :2] + h*x[:-1, 2:] + 0.5*h*h*u, atol=1e-6)
            np.testing.assert_allclose(x[1:, 2:], x[:-1, 2:] + h*u, atol=1e-6)
            self.assertLessEqual(np.linalg.norm(x[:, 2:], axis=1).max(), 0.5 + 1e-6)
            self.assertLessEqual(np.max(np.abs(np.diff(result["yaw_ref"]) / h[:,0])), 0.5 + 1e-6)

    def test_fixed_planner_still_uses_explicit_duration(self):
        result = plan_trajectory(self.start, self.goal, self.env, self.cfg)
        self.assertTrue(result["success"])
        self.assertAlmostEqual(result["t"][-1], self.cfg["T"])
        self.assertNotIn("provisional", result)

    def test_objective_breakdown(self):
        c = objective_breakdown([0, 1, 3], [[1, 0], [0, 2]], 2.0, 0.5)
        self.assertAlmostEqual(c["effort"], 9.0)
        self.assertAlmostEqual(c["smoothness"], 10.0)
        self.assertAlmostEqual(c["time"], 1.5)
        self.assertAlmostEqual(c["total"], 20.5)
        self.assertIsNone(objective_breakdown([0, 1], [[0, 0]], 1.0)["time_pct"])

    def test_rejects_bad_bounds_or_weight(self):
        for weight, lo, hi in ((0, 4, 12), (-1, 4, 12), (1, 0, 12), (1, 12, 4)):
            with self.subTest(weight=weight, lo=lo, hi=hi), self.assertRaises(ValueError):
                optimize_duration(self.start, self.goal, self.env, self.cfg,
                                  time_weight=weight, T_min=lo, T_max=hi)


if __name__ == "__main__":
    unittest.main()
