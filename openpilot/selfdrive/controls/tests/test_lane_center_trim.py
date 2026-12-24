"""Unit tests for N-BOX hardened BluePilot LaneCenterTrim."""
from types import SimpleNamespace
import unittest

from openpilot.selfdrive.controls.lib.lane_center_trim import LaneCenterTrim, _MAX_RAW_CORRECTION, _CORRECTION_ROC_PER_10MS


def _model(path_y=0.30, left_y=-1.75, right_y=1.75, prob=0.95, std=0.1):
  xs = [0.0, 10.0, 20.0, 40.0]
  return SimpleNamespace(
    position=SimpleNamespace(x=xs, y=[path_y] * 4),
    laneLines=[
      SimpleNamespace(x=xs, y=[-5.0] * 4),
      SimpleNamespace(x=xs, y=[left_y] * 4),
      SimpleNamespace(x=xs, y=[right_y] * 4),
    ],
    laneLineProbs=[0.9, prob, prob],
    laneLineStds=[0.1, std, std],
  )


class TestLaneCenterTrim(unittest.TestCase):
  def test_zero_below_50_kph(self):
    lct = LaneCenterTrim()
    self.assertEqual(lct.update(0.0, _model(0.30), 45.0 / 3.6, True), 0.0)
    self.assertEqual(lct.correction, 0.0)

  def test_hard_cap_and_roc_bounds(self):
    lct = LaneCenterTrim()
    m = _model(path_y=1.5)  # huge bias
    prev = 0.0
    for _ in range(500):
      out = lct.update(0.0, m, 80.0 / 3.6, True, gain=1.0, dt=0.01)
      self.assertLessEqual(abs(out - prev), _CORRECTION_ROC_PER_10MS + 1e-12)
      prev = out
    self.assertLessEqual(abs(out), _MAX_RAW_CORRECTION + 1e-12)
    self.assertLess(out, 0.0)  # path right (+1.5) -> nudge left (negative curv)

  def test_fades_on_noisy_lane_and_resets_on_lane_change(self):
    lct = LaneCenterTrim()
    out_good = lct.update(0.0, _model(0.30, prob=0.95, std=0.1), 80.0 / 3.6, True, gain=1.0, dt=0.05)
    self.assertLess(out_good, 0.0)
    lct.reset()
    out_noisy = lct.update(0.0, _model(0.30, prob=0.95, std=0.6), 80.0 / 3.6, True, gain=1.0, dt=0.05)
    self.assertAlmostEqual(out_noisy, 0.0, places=9)
    lct.update(0.0, _model(0.30), 80.0 / 3.6, True, lane_change=True)
    self.assertEqual(lct.correction, 0.0)

  def test_nan_safe(self):
    lct = LaneCenterTrim()
    self.assertEqual(lct.update(0.0, _model(0.30, prob=float("nan")), 80.0 / 3.6, True), 0.0)
    self.assertEqual(lct.update(float("nan"), _model(0.30), 80.0 / 3.6, True), 0.0)


if __name__ == "__main__":
  unittest.main()
