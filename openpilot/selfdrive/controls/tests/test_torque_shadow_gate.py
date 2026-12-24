"""Unit tests for LatControlTorque pre-flight shadow gate."""
import unittest
from openpilot.selfdrive.controls.lib.torque_shadow_gate import evaluate_torque_readiness


def _gen(n=3200, use=True, factor=1.8, offset=0.01, friction=0.08, lr_balance=True):
  out = []
  for i in range(n):
    if lr_balance:
      ay = -0.6 if (i % 2 == 0) else 0.6
    else:
      ay = 0.6
    out.append({"use_params": use, "factor": factor, "offset": offset, "friction": friction, "ay": ay})
  return out


class TestTorqueShadowGate(unittest.TestCase):
  def test_passes_balanced_converged_data(self):
    ok, reasons, stats = evaluate_torque_readiness(_gen())
    self.assertTrue(ok, reasons)
    self.assertEqual(reasons, [])
    self.assertAlmostEqual(stats["left_frac"], 0.5, places=2)

  def test_fails_low_use_params(self):
    samples = _gen(n=2000, use=True) + _gen(n=2000, use=False)
    ok, reasons, _ = evaluate_torque_readiness(samples)
    self.assertFalse(ok)
    self.assertTrue(any("low_use_params" in r for r in reasons))

  def test_fails_lr_imbalance(self):
    ok, reasons, _ = evaluate_torque_readiness(_gen(lr_balance=False))
    self.assertFalse(ok)
    self.assertTrue(any("lr_imbalance" in r for r in reasons))

  def test_fails_zero_friction_or_nan(self):
    ok1, r1, _ = evaluate_torque_readiness(_gen(friction=0.0))
    self.assertFalse(ok1)
    self.assertTrue(any("low_friction" in r for r in r1))
    ok2, r2, _ = evaluate_torque_readiness(_gen(factor=float("nan")))
    self.assertFalse(ok2)
    self.assertTrue(any("insufficient_valid_samples" in r for r in r2))


if __name__ == "__main__":
  unittest.main()
