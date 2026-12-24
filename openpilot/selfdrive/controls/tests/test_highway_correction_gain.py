"""Unit tests for standalone StarPilot HighwayCorrectionGain."""
import math
import unittest
from openpilot.selfdrive.controls.lib.highway_correction_gain import HighwayCorrectionGain


class TestHighwayCorrectionGain(unittest.TestCase):
  def test_attenuates_straight_jitter(self):
    hcg = HighwayCorrectionGain()
    # Warm up bypass_weight on straight at 75 km/h (20.8 m/s)
    v = 75.0 / 3.6
    for _ in range(100):
      hcg.update(0.0, v, True, gain=0.50, bypass=False, predicted=(0.0, 0.0))
    # Tiny straight wobble (ay = 0.13 m/s^2 < LAT_ACCEL_ON=0.25)
    k_in = 3.0e-4
    k_out = hcg.update(k_in, v, True, gain=0.50, bypass=False, predicted=(0.0, 0.0))
    self.assertLess(abs(k_out), abs(k_in) * 0.65)
    self.assertGreater(hcg.weight, 0.9)

  def test_predicted_curve_releases_gain_before_entry(self):
    hcg = HighwayCorrectionGain()
    v = 75.0 / 3.6
    for _ in range(100):
      hcg.update(0.0, v, True, gain=0.50, bypass=False, predicted=(0.0, 0.0))
    # Upcoming curve predicted at 0.8 m/s^2 (> 0.60 off)
    k_in = 4.0e-4
    k_out = hcg.update(k_in, v, True, gain=0.50, bypass=False, predicted=(0.8, 0.8))
    self.assertAlmostEqual(k_out, k_in, places=7)
    self.assertAlmostEqual(hcg.weight, 0.0, places=5)

  def test_bypass_fades_out_smoothly_and_handles_nan(self):
    hcg = HighwayCorrectionGain()
    v = 75.0 / 3.6
    for _ in range(100):
      hcg.update(0.0, v, True, gain=0.50, bypass=False, predicted=(0.0, 0.0))
    w_before = hcg.bypass_weight
    hcg.update(0.0, v, True, gain=0.50, bypass=True, predicted=(0.0, 0.0))
    self.assertLess(hcg.bypass_weight, w_before)
    self.assertEqual(hcg.update(float("nan"), v, True), 0.0)
    self.assertTrue(math.isfinite(hcg.baseline))

  def test_inactive_low_speed_passthrough(self):
    hcg = HighwayCorrectionGain()
    for _ in range(50):
      out = hcg.update(5.0e-4, 40.0 / 3.6, True, gain=0.50, bypass=False)
    self.assertAlmostEqual(out, 5.0e-4, places=7)


if __name__ == "__main__":
  unittest.main()
