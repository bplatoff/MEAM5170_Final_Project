"""Check the offline analyzer against synthetic feedback intervals in both QP modes."""
import unittest
from dataclasses import replace

import numpy as np

from trackA.mid_layer.config import MidLayerConfig
from trackA.mid_layer.tube import TubeTracker
from trackA.sim.analyze_task25 import analyze
from trackC.course import Course


class TestTask25Analyzer(unittest.TestCase):
    def setUp(self):
        self.course = Course(dict(width=3.0, lower_flat=dict(length=3.0),
                                  ramp=dict(length_along_slope=6.0, angle_deg=10),
                                  upper_flat=dict(length=3.0)))

    def make_log(self, cfg):
        """Propagate the actual and nominal states for 12 complete feedback intervals."""
        tube = TubeTracker(cfg)
        A, B = tube.model["A"], tube.model["B"]
        nominal = np.array([1.0, 1.5, 0.0, 0.0])
        measured = nominal + np.array([0.0, 0.001, 0.0, 0.0])
        alpha = tube.error_norm(measured - nominal)
        rows = []
        peak_w = np.array([0.0, 0.0, 0.02, 0.0])
        a_nom = np.array([0.02, 0.0])
        sim_dt = 0.002
        stride = round(cfg.dt_fb / sim_dt)
        for k in range(12):
            if cfg.qp_start == "measured" and k % cfg.qp_substeps == 0:
                nominal, alpha = measured.copy(), 0.0
            e = measured - nominal
            a_cmd = a_nom + tube.K @ e
            row = dict(base_pos=np.r_[measured[:2], 0.0], base_lin_vel=np.r_[measured[2:], 0.0],
                       mid_x_nom=nominal.copy(), mid_a_nom=a_nom.copy(), mid_a_cmd=a_cmd,
                       mid_tube_alpha=alpha, mid_e_pnorm=tube.error_norm(e), mid_qp_fallback=False,
                       mid_yaw_error=0.0, mid_cmd_saturated=3 <= k <= 5, yaw=0.0)
            rows.extend([row] * stride)
            disturbance = peak_w if k == 4 else np.zeros(4)
            measured = A @ measured + B @ a_cmd + disturbance
            nominal = A @ nominal + B @ a_nom
            alpha = tube.rho * alpha + tube.r_w
        rows.append(dict(rows[-1], base_pos=np.r_[measured[:2], 0.0],
                         base_lin_vel=np.r_[measured[2:], 0.0]))  # terminal row can hold old diagnostics
        log = {key: np.asarray([row[key] for row in rows]) for key in rows[0]}
        n = len(rows)
        log.update(sim_dt=sim_dt, t=np.arange(n) * sim_dt,
                   feet_pos=np.zeros((n, 4, 3)), feet_vel=np.zeros((n, 4, 3)),
                   feet_grf=np.zeros((n, 4, 3)), mpc_grf=np.zeros((n, 4, 3)),
                   feet_contact=np.zeros((n, 4), dtype=bool))
        return log, tube.error_norm(peak_w)

    def test_both_modes_recover_the_same_disturbance(self):
        for mode, resets in (("carried", 0), ("measured", 3)):
            with self.subTest(mode=mode):
                cfg = MidLayerConfig(qp_start=mode)
                log, expected_peak = self.make_log(cfg)
                summary, columns = analyze(log, self.course, cfg)
                self.assertEqual(summary["feedback_intervals"], 12)
                self.assertEqual(summary["qp_resets_at_interval_starts"], resets)
                self.assertAlmostEqual(summary["max_disturbance_pnorm"], expected_peak)
                self.assertAlmostEqual(summary["peak_disturbance_time_s"], 4 * cfg.dt_fb)
                self.assertAlmostEqual(summary["longest_saturated_stretch_s"], 3 * cfg.dt_fb)
                self.assertEqual(summary["tube_exceedances"], 0)
                self.assertEqual(int(columns["reset_at_start"].sum()), resets)

    def test_rejects_wrong_qp_mode(self):
        cfg = MidLayerConfig(qp_start="carried")
        log, _ = self.make_log(cfg)
        with self.assertRaises(ValueError):
            analyze(log, self.course, replace(cfg, qp_start="measured"))

    def test_rejects_a_discontinuous_carried_nominal(self):
        cfg = MidLayerConfig(qp_start="carried")
        log, _ = self.make_log(cfg)
        tick = 50
        log["mid_x_nom"][tick, 0] += 0.1
        measured = np.r_[log["base_pos"][tick, :2], log["base_lin_vel"][tick, :2]]
        log["mid_e_pnorm"][tick] = TubeTracker(cfg).error_norm(measured - log["mid_x_nom"][tick])
        with self.assertRaisesRegex(ValueError, "nominal state did not propagate continuously"):
            analyze(log, self.course, cfg)


if __name__ == "__main__":
    unittest.main()
