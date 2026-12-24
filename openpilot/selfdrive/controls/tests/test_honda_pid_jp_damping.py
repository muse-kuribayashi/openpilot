"""Unit tests for JP-adapted Honda PID city damping & independent fit_pid_reset."""
from types import SimpleNamespace
import unittest

from openpilot.selfdrive.controls.lib.latcontrol_pid import LatControlPID


class FakePID:
  def __init__(self):
    self.last_error = None
    self.reset_calls = 0
    self.p = self.i = self.f = 0.0
  def reset(self):
    self.reset_calls += 1
  def update(self, error, feedforward=0.0, speed=0.0, freeze_integrator=False):
    self.last_error = error
    return error * 0.6


class FakeVM:
  def __init__(self, steer_deg):
    self.steer_deg = steer_deg
  def get_steer_from_curvature(self, curv, v, roll):
    import math
    return math.radians(self.steer_deg)


class TestHondaPidJpDamping(unittest.TestCase):
  def _make_lac(self, city=False, fit_reset=False):
    lac = object.__new__(LatControlPID)
    lac.pid = FakePID()
    lac.ff_factor = 0.0
    lac.get_steer_feedforward = lambda a, v: 0.0
    lac.steer_max = 1.0
    lac.sat_time = 0.0
    lac.sat_limit = 0.8
    lac.sat_check_min_speed = 10.0
    lac.dt = 0.01
    lac._mpx_frame = 1  # skip param refresh
    lac._city_damping_enabled = city
    lac._fit_pid_reset_enabled = fit_reset
    lac._params = SimpleNamespace(get_bool=lambda k: False)
    return lac

  def _cs(self, v_kph, steer_deg=0.0, pressed=False):
    return SimpleNamespace(vEgo=v_kph / 3.6, steeringAngleDeg=steer_deg, steeringRateDeg=0.0, steeringPressed=pressed)

  def _lp(self):
    return SimpleNamespace(angleOffsetDeg=0.0, roll=0.0)

  def test_zero_effect_above_50_kph(self):
    lac = self._make_lac(city=True)
    lac.update(True, self._cs(55.0), FakeVM(2.0), self._lp(), False, 0.0, False, 0.2)
    self.assertAlmostEqual(lac.pid.last_error, 2.0, places=6)

  def test_max_35_pct_attenuation_below_40_kph_centered(self):
    lac = self._make_lac(city=True)
    lac.update(True, self._cs(30.0), FakeVM(2.0), self._lp(), False, 0.0, False, 0.2)
    self.assertAlmostEqual(lac.pid.last_error, 2.0 * 0.65, places=6)

  def test_zero_effect_in_curves_above_9_deg(self):
    lac = self._make_lac(city=True)
    lac.update(True, self._cs(30.0), FakeVM(12.0), self._lp(), False, 0.0, False, 0.2)
    self.assertAlmostEqual(lac.pid.last_error, 12.0, places=6)

  def test_fit_pid_reset_independent(self):
    lac = self._make_lac(city=False, fit_reset=True)
    lac.update(True, self._cs(60.0, pressed=False), FakeVM(2.0), self._lp(), False, 0.0, False, 0.2)
    self.assertEqual(lac.pid.reset_calls, 0)
    lac.update(True, self._cs(60.0, pressed=True), FakeVM(2.0), self._lp(), False, 0.0, False, 0.2)
    self.assertEqual(lac.pid.reset_calls, 1)


if __name__ == "__main__":
  unittest.main()
