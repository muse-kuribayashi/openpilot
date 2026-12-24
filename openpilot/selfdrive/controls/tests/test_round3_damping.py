"""Unit tests for a808752d0 Round-3 high-frequency damping."""
import unittest
from openpilot.selfdrive.controls.lib.round3_damping import Round3Damping


class TestRound3Damping(unittest.TestCase):
  def test_snap_free_first_frame_and_straight_attenuation(self):
    r = Round3Damping()
    self.assertAlmostEqual(r.update(5.0e-4, True, False, 0.01), 5.0e-4)
    # Seed at 0.0 then step 2e-4 on straight -> fast residue scaled by ~0.55
    r.reset()
    r.update(0.0, True, False, 0.01)
    out = r.update(2.0e-4, True, False, 0.01)
    self.assertGreater(out, 1.0e-4)
    self.assertLess(out, 1.3e-4)

  def test_tight_curve_passthrough(self):
    r = Round3Damping()
    for _ in range(200):
      r.update(3.0e-3, True, False, 0.01)
    out = r.update(3.4e-3, True, False, 0.01)
    self.assertAlmostEqual(out, 3.4e-3, places=7)

  def test_freeze_sets_settle_timer(self):
    r = Round3Damping()
    r.update(0.0, True, False, 0.01)
    r.update(2.0e-4, True, True, 0.01)
    self.assertAlmostEqual(r.settle_timer, 1.0)
    self.assertAlmostEqual(r.update(4.0e-4, True, False, 0.05), 4.0e-4)


if __name__ == "__main__":
  unittest.main()
