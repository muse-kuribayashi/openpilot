"""Unit tests for CSC shadow logger (default OFF, zero subscribers, safe rotation)."""
import json
import os
import tempfile
from types import SimpleNamespace
import unittest

from openpilot.selfdrive.controls.lib.csc_shadow import CscShadowLogger, evaluate_csc_target


class FakeParams:
  def __init__(self, enabled=False):
    self.enabled = enabled
  def get_bool(self, k):
    return self.enabled if k == "CscShadowEnabled" else False


class FakeSM:
  def __init__(self, xs, vx, yr, v_ego=22.0, brk=False, gas=False, enabled=True):
    self.logMonoTime = {"modelV2": 123456789}
    self._d = {
      "modelV2": SimpleNamespace(
        position=SimpleNamespace(x=xs),
        velocity=SimpleNamespace(x=vx),
        orientationRate=SimpleNamespace(z=yr),
      ),
      "carState": SimpleNamespace(vEgo=v_ego, brakePressed=brk, gasPressed=gas),
      "vehicleParameters": SimpleNamespace(roll=0.0),
      "selfdriveState": SimpleNamespace(enabled=enabled),
    }
  def __getitem__(self, k):
    return self._d[k]


class TestCscShadow(unittest.TestCase):
  def test_evaluate_curve_vs_straight(self):
    # Straight R=2000m (k=0.0005 < 0.0008): unchanged v_cruise
    v_s, _, _ = evaluate_csc_target([0.0, 40.0, 80.0], [22.0]*3, [0.011]*3, 22.0)
    self.assertEqual(v_s, 22.0)
    # Curve R=167m (k=0.006) at 50 m ahead: comfort_ay ~ 1.75 m/s^2 -> v_apex ~ 17.1 m/s < 22 m/s
    v_c, d_c, k_c = evaluate_csc_target([0.0, 50.0, 80.0], [22.0]*3, [0.0, 0.132, 0.132], 22.0)
    self.assertLess(v_c, 20.5)
    self.assertEqual(d_c, 50.0)
    self.assertAlmostEqual(k_c, 0.006, places=4)

  def test_default_off_writes_nothing(self):
    with tempfile.TemporaryDirectory() as td:
      lp = os.path.join(td, "csc.jsonl")
      logger = CscShadowLogger(params=FakeParams(enabled=False), log_path=lp)
      sm = FakeSM([0.0, 50.0], [22.0, 22.0], [0.132, 0.132])
      logger.observe(sm, 22.0, 22.0, now=10.0)
      logger.observe(sm, 22.0, 22.0, now=20.0)
      self.assertFalse(os.path.exists(lp))

  def test_handles_nan_and_empty_safely(self):
    with tempfile.TemporaryDirectory() as td:
      lp = os.path.join(td, "csc.jsonl")
      logger = CscShadowLogger(params=FakeParams(enabled=True), log_path=lp)
      logger.observe(FakeSM([], [], []), 22.0, 22.0, now=10.0)
      logger.observe(FakeSM([0.0, 50.0], [22.0, float("nan")], [float("inf"), 0.1]), 22.0, 22.0, now=11.0)
      self.assertFalse(os.path.exists(lp))

  def test_logs_and_rotates(self):
    with tempfile.TemporaryDirectory() as td:
      lp = os.path.join(td, "csc.jsonl")
      logger = CscShadowLogger(params=FakeParams(enabled=True), log_path=lp, max_file_bytes=50)
      sm = FakeSM([0.0, 50.0], [22.0, 22.0], [0.132, 0.132])
      logger.observe(sm, 22.0, 22.0, now=10.0)
      self.assertTrue(os.path.exists(lp))
      with open(lp) as f:
        rec = json.loads(f.readline())
      self.assertEqual(rec["t"], 123456789)
      self.assertLess(rec["v_csc"], rec["vc"])
      # Second flush triggers rotation since first record > 50 bytes
      logger.observe(sm, 22.0, 22.0, now=16.0)
      self.assertTrue(os.path.exists(lp + ".old"))


if __name__ == "__main__":
  unittest.main()
