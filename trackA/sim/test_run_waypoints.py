"""Unit tests for run_waypoints helpers that need no simulation.

    python -m unittest trackA.sim.test_run_waypoints
"""
import unittest

import numpy as np

from trackA.sim.run_waypoints import LEGS_ORDER, foot_friction
from trackC.friction_map import PriorFrictionMap


class StripedMap:
    """mu_lo 0.3 for x < 5 and 0.6 beyond, mu_plan 0.8 everywhere."""

    def query_many(self, xy):
        xy = np.asarray(xy, dtype=float).reshape(-1, 2)
        return np.full(len(xy), 0.8), np.where(xy[:, 0] < 5.0, 0.3, 0.6)


class TestFootFriction(unittest.TestCase):
    def test_prior_map_gives_mu_lo_on_every_foot(self):
        feet = {leg: np.array([1.0 + i, 1.5, 0.0]) for i, leg in enumerate(LEGS_ORDER)}
        np.testing.assert_allclose(foot_friction(PriorFrictionMap(), feet), [0.3] * 4)

    def test_each_foot_gets_the_value_under_it_in_leg_order(self):
        feet = {"FL": np.array([5.2, 1.6, 0.1]), "FR": np.array([5.2, 1.4, 0.1]),
                "RL": np.array([4.8, 1.6, 0.1]), "RR": np.array([4.8, 1.4, 0.1])}
        np.testing.assert_allclose(foot_friction(StripedMap(), feet), [0.6, 0.6, 0.3, 0.3])


if __name__ == "__main__":
    unittest.main()
