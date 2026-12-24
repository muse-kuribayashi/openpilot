"""Unit tests for H2-Prep: HighwayE2ERescueGate gentle-curve LPF (tau=0.5 s)."""
from types import SimpleNamespace
import unittest

from openpilot.selfdrive.controls.lib.longitudinal_planner import HighwayE2ERescueGate

NO_LEAD = SimpleNamespace(present=False)


class TestRescueCurvLpf(unittest.TestCase):
  def _engage(self, gate, v_ego=20.0, dt=0.05):
    for _ in range(10):  # 0.5 s > 0.2 s no-lead enter threshold
      active = gate.update(v_ego, NO_LEAD, NO_LEAD, 0.0, False, 0.0, dt, 0.0)
    self.assertTrue(active)

  def test_survives_brief_raw_curvature_spike(self):
    g = HighwayE2ERescueGate()
    self._engage(g)
    # 2 frames (0.10 s) at 1.8e-3 (gentle-curve jitter below ay=1.5 m/s^2)
    for _ in range(2):
      self.assertTrue(g.update(20.0, NO_LEAD, NO_LEAD, 0.0, False, 1.8e-3, 0.05, 0.0))

  def test_sustained_gentle_curve_still_exits_promptly(self):
    g = HighwayE2ERescueGate()
    self._engage(g)
    exited_at = None
    for i in range(1, 20):
      if not g.update(20.0, NO_LEAD, NO_LEAD, 0.0, False, 1.5e-3, 0.05, 0.0):
        exited_at = i * 0.05
        break
    self.assertIsNotNone(exited_at)
    self.assertLessEqual(exited_at, 0.70)

  def test_emergency_ay_veto_stays_raw_zero_lag(self):
    g = HighwayE2ERescueGate()
    self._engage(g)
    # v=20 m/s -> 4.0e-3 * 400 = 1.6 m/s^2 >= 1.5 m/s^2 -> exit on frame 1
    self.assertFalse(g.update(20.0, NO_LEAD, NO_LEAD, 0.0, False, 4.0e-3, 0.05, 0.0))

  def test_emergency_steer_veto_stays_raw_zero_lag(self):
    g = HighwayE2ERescueGate()
    self._engage(g)
    self.assertFalse(g.update(20.0, NO_LEAD, NO_LEAD, 0.0, False, 0.0, 0.05, 15.0))

  def test_reset_clears_filter_state(self):
    g = HighwayE2ERescueGate()
    self._engage(g)
    g.update(20.0, NO_LEAD, NO_LEAD, 0.0, False, 1.8e-3, 0.05, 0.0)
    self.assertGreater(g.abs_curv_filt, 0.0)
    g.reset()
    self.assertEqual(g.abs_curv_filt, 0.0)


if __name__ == "__main__":
  unittest.main()
