"""Exercise the approved time-selection -> fixed-grid execution interface."""
import unittest
from dataclasses import replace
from unittest.mock import patch

import numpy as np

from trackA.mid_layer.config import MidLayerConfig
from trackA.mid_layer.planner_adapter import plan_for_course, KNOT_DT
from trackA.mid_layer.nominal_qp import NominalQP
from trackA.mid_layer.tube import TubeTracker


class TestVariableTimeAdapter(unittest.TestCase):
    def test_grid_tube_and_ramp_cap(self):
        course = dict(name="tiny_ramp", friction=dict(base=0.5), course=dict(
            width=3.0, lower_flat=dict(length=1.5), ramp=dict(length_along_slope=1.5, angle_deg=10),
            upper_flat=dict(length=1.5), goal=[3.4, 1.5]), obstacles=[], regions=[])
        cfg = replace(MidLayerConfig(), time_weight=0.1)
        plan = plan_for_course(course, [1.0, 1.5], 0.1, cfg)
        final = plan.info["final_objective"]
        provisional = plan.info["provisional_objective"]
        self.assertAlmostEqual(final["time"], cfg.time_weight * plan.T)
        self.assertAlmostEqual(provisional["total"], plan.info["duration_objective"])
        self.assertAlmostEqual(final["time_pct"] + final["input_pct"], 100.0)
        ref = plan.reference
        self.assertLess(plan.T, plan.info["initial_T"])
        self.assertGreaterEqual(plan.T + 1e-8, plan.info["optimized_T"])
        self.assertAlmostEqual(plan.T, ref.t_end)
        np.testing.assert_allclose(np.diff(ref.t), KNOT_DT, atol=1e-10)
        np.testing.assert_allclose(ref.t / cfg.dt_qp, np.round(ref.t / cfg.dt_qp), atol=1e-9)
        self.assertLessEqual(np.linalg.norm(ref.x[:, 2:], axis=1).max(), cfg.v_ramp + 1e-6)
        self.assertLessEqual(np.max(np.abs(np.diff(ref.yaw_knots) / np.diff(ref.t))), cfg.yaw_ref_rate + 1e-6)
        self.assertGreaterEqual(plan.min_clearance, 0.0)
        tracker = TubeTracker(cfg)
        self.assertAlmostEqual(plan.tube_radius, tracker.steady_radius)
        # The horizon must remain contained even after the trajectory ends.
        for _ in range(int((plan.T + 5.0) / cfg.dt_fb)):
            tracker.step()
        self.assertLessEqual(tracker.radius(tracker.alpha), plan.tube_radius + 1e-9)
        self.assertLessEqual(tracker.stage_radii(cfg.horizon, cfg.qp_substeps).max(), plan.tube_radius + 1e-9)
        self.assertEqual(cfg.v_ramp, MidLayerConfig().v_ramp)
        # Sample the carried-QP horizon at start, mid-ramp and near the end.
        qp = NominalQP(cfg, plan.geometry.bounds, plan.geometry.obstacles,
                       offsets=cfg.circle_offsets, slope_at=plan.geometry.slope_at)
        for t0 in (0.0, 5.0, plan.T - 0.5):
            ts = t0 + np.arange(cfg.horizon + 1) * cfg.dt_qp
            states = np.array([ref.state(t) for t in ts])
            accels = np.array([ref.accel(t) for t in ts[:-1]])
            yaw = np.array([ref.yaw(t) for t in ts])
            sol = qp.solve(states[0], states, accels, yaw, plan.circle_radius,
                           np.full(cfg.horizon + 1, plan.tube_radius))
            self.assertTrue(sol.success)
            np.testing.assert_allclose(sol.x[-1], states[-1], atol=1e-5)
            self.assertLess(sol.slack.max(), 1e-3)

    def test_nominal_variable_time_has_no_tube(self):
        course = dict(name="tiny_ramp", friction=dict(base=0.5), course=dict(
            width=3.0, lower_flat=dict(length=1.5), ramp=dict(length_along_slope=1.5, angle_deg=10),
            upper_flat=dict(length=1.5), goal=[3.4, 1.5]), obstacles=[], regions=[])
        cfg = replace(MidLayerConfig(), time_weight=1.0, use_tube=False)
        plan = plan_for_course(course, [1.0, 1.5], 0.1, cfg)
        self.assertEqual(plan.tube_radius, 0.0)
        self.assertGreater(TubeTracker(cfg).steady_radius, 0.0)
        self.assertAlmostEqual(plan.info["final_objective"]["time"], plan.T)
        np.testing.assert_allclose(np.diff(plan.reference.t), KNOT_DT, atol=1e-10)
        self.assertGreaterEqual(plan.min_clearance, 0.0)

    def test_duration_retry_and_fallback(self):
        from planning.direct_collocation import optimize_duration
        course = dict(name="tiny_ramp", friction=dict(base=0.5), course=dict(
            width=3.0, lower_flat=dict(length=1.5), ramp=dict(length_along_slope=1.5, angle_deg=10),
            upper_flat=dict(length=1.5), goal=[3.4, 1.5]), obstacles=[], regions=[])
        cfg = replace(MidLayerConfig(), time_weight=1.0)
        failed = dict(success=False, return_status="Infeasible_Problem_Detected")
        target = "trackA.mid_layer.planner_adapter.optimize_duration"
        with patch(target, return_value=failed) as solve:
            plan = plan_for_course(course, [1.0, 1.5], 0.1, cfg)
        self.assertEqual(solve.call_count, 3)
        self.assertTrue(plan.info["duration_fallback"])
        self.assertEqual(plan.info["duration_attempts"], 3)
        self.assertEqual(len(plan.info["duration_failures"]), 3)
        self.assertIsNone(plan.info["optimized_T"])
        self.assertGreaterEqual(plan.T, plan.info["initial_T"] - 1e-8)
        self.assertAlmostEqual(plan.tube_radius, TubeTracker(cfg).steady_radius)
        self.assertGreaterEqual(plan.min_clearance, 0.0)
        np.testing.assert_allclose(np.diff(plan.reference.t), KNOT_DT, atol=1e-10)

        calls = []
        def retry(*args, **kwargs):
            calls.append(args[3]["T"])
            return failed if len(calls) == 1 else optimize_duration(*args, **kwargs)
        with patch(target, side_effect=retry):
            plan = plan_for_course(course, [1.0, 1.5], 0.1, cfg)
        self.assertEqual(len(calls), 2)
        self.assertNotEqual(calls[0], calls[1])
        self.assertFalse(plan.info["duration_fallback"])
        self.assertEqual(plan.info["duration_attempts"], 2)
        self.assertEqual(len(plan.info["duration_failures"]), 1)

    def test_bad_weight(self):
        for value in (-1.0, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                MidLayerConfig(time_weight=value)


if __name__ == "__main__":
    unittest.main()
