"""Unit tests for MpxTuneJerkScale wiring in long_mpc.py (works without acados)."""
import unittest
from unittest.mock import patch

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib import mpx_tune
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib import long_mpc

RELAXED = log.LongitudinalPersonality.relaxed
STANDARD = log.LongitudinalPersonality.standard
AGGRESSIVE = log.LongitudinalPersonality.aggressive


class TestJerkScaleWiring(unittest.TestCase):
  def test_unit_scale_matches_drive8_baseline(self):
    self.assertAlmostEqual(long_mpc.get_effective_jerk_factor(RELAXED, 1.0), 1.25)
    self.assertAlmostEqual(long_mpc.get_effective_jerk_factor(STANDARD, 1.0), 1.00)
    self.assertAlmostEqual(long_mpc.get_effective_jerk_factor(AGGRESSIVE, 1.0), 0.85)

  def test_floor_clamp_enforced_at_0_75(self):
    # aggressive 0.85 * min tunable 0.85 = 0.7225 -> clamped to 0.75
    self.assertAlmostEqual(long_mpc.get_effective_jerk_factor(AGGRESSIVE, 0.85), 0.75)
    # extreme low scale still clamped to 0.75
    self.assertAlmostEqual(long_mpc.get_effective_jerk_factor(STANDARD, 0.10), 0.75)
    self.assertAlmostEqual(long_mpc.get_effective_jerk_factor(RELAXED, 0.0), 0.75)

  def test_upper_scale_applies(self):
    self.assertAlmostEqual(long_mpc.get_effective_jerk_factor(RELAXED, 1.35), 1.25 * 1.35)
    self.assertAlmostEqual(long_mpc.get_effective_jerk_factor(STANDARD, 1.20), 1.20)
    self.assertAlmostEqual(long_mpc.get_effective_jerk_factor(AGGRESSIVE, 1.20), 0.85 * 1.20)

  def test_set_weights_scales_only_jerk_and_preserves_danger_zone(self):
    captured = {}

    def fake_set_cost_weights(cost_weights, constraint_cost_weights):
      captured["cost"] = list(cost_weights)
      captured["constraint"] = list(constraint_cost_weights)

    mpc = object.__new__(long_mpc.LongitudinalMpc)
    mpc.set_cost_weights = fake_set_cost_weights

    with patch.object(mpx_tune, "tune", return_value=1.0):
      mpc.set_weights(prev_accel_constraint=True, personality=STANDARD)
      base_cost, base_constraint = captured["cost"], captured["constraint"]

    with patch.object(mpx_tune, "tune", return_value=1.20):
      mpc.set_weights(prev_accel_constraint=True, personality=STANDARD)
      scaled_cost, scaled_constraint = captured["cost"], captured["constraint"]

    self.assertEqual(scaled_constraint, base_constraint)
    self.assertEqual(scaled_constraint[3], long_mpc.DANGER_ZONE_COST)
    self.assertEqual(scaled_cost[:4], base_cost[:4])
    self.assertAlmostEqual(scaled_cost[4], base_cost[4] * 1.20)
    self.assertAlmostEqual(scaled_cost[5], base_cost[5] * 1.20)


if __name__ == "__main__":
  unittest.main()
