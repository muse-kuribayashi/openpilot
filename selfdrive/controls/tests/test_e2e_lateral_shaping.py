#!/usr/bin/env python3
import math
import unittest

import numpy as np

from openpilot.selfdrive.controls.lib.e2e_lateral_shaping import (FADE_HI, SETTLE_TIME,
                                                                  e2e_lateral_update, initial_state)

DT = 0.01  # controlsd rate


def run(state, kappa_series, dev=0.0, guard_ok=True, frozen=False, dt=DT):
  outs = []
  for k in kappa_series:
    state, out = e2e_lateral_update(state, k, dev, guard_ok, frozen, dt)
    outs.append(out)
  return state, np.array(outs)


class TestE2eLateralShaping(unittest.TestCase):
  def test_zero_input_zero_output(self):
    _, outs = run(initial_state(), np.zeros(500))
    np.testing.assert_allclose(outs, 0.0, atol=1e-12)

  def test_constant_curvature_converges(self):
    # a steady curve command must pass through undamped in the end
    _, outs = run(initial_state(), np.full(3000, 1.0e-3))
    self.assertAlmostEqual(outs[-1], 1.0e-3, places=6)

  def test_dev_and_guard_do_not_affect_output(self):
    # round 3 is damping only: the lane-geometry inputs are interface
    # baggage and must not change the shaped command at all
    rng = np.random.default_rng(7)
    ks = np.cumsum(rng.normal(0.0, 2.0e-5, 4000))
    _, outs_a = run(initial_state(), ks, dev=0.3, guard_ok=True)
    _, outs_b = run(initial_state(), ks, dev=float('nan'), guard_ok=False)
    np.testing.assert_allclose(outs_a, outs_b, atol=1e-12)

  def test_step_is_softened(self):
    # a step command on a straight must not pass through at full size on
    # the first step: the low-pass split + residue scaling absorb it
    ks = np.zeros(1500)
    ks[300:] = 5.0e-4
    _, outs = run(initial_state(), ks)
    self.assertGreater(outs[300], 0.0)
    self.assertLess(outs[300], 0.65 * 5.0e-4)
    # and it still converges to the commanded value
    self.assertAlmostEqual(outs[-1], 5.0e-4, places=5)

  def test_fade_closes_on_curves(self):
    # sustained curvature above FADE_HI: fade is shut, alpha = 1, so once
    # the split filter catches up the output tracks the input exactly
    _, outs = run(initial_state(), np.full(6000, 3.0e-3), dev=0.3)
    self.assertAlmostEqual(outs[-1], 3.0e-3, places=5)
    self.assertGreater(3.0e-3, FADE_HI)

  def test_frozen_output_equals_input(self):
    # frozen (driver steering / lane change): alpha = 1, output == input
    rng = np.random.default_rng(3)
    ks = np.cumsum(rng.normal(0.0, 2.0e-5, 1200))
    _, outs = run(initial_state(), ks, dev=0.3, frozen=True)
    np.testing.assert_allclose(outs, ks, atol=1e-9)

  def test_damping_reduces_fast_reversals(self):
    # 2 Hz jitter on a straight: shaped output amplitude must drop clearly
    t = np.arange(0, 60, DT)
    ks = 2.0e-4 * np.sin(2 * math.pi * 2.0 * t)
    _, outs = run(initial_state(), ks)
    self.assertLess(np.max(np.abs(outs[1000:])), 0.75 * 2.0e-4)
    self.assertLess(np.percentile(np.abs(np.diff(outs[1000:])), 95),
                    np.percentile(np.abs(np.diff(ks[1000:])), 95))

  def test_damping_leaves_slow_curve_alone(self):
    # a slow 0.05 Hz swing (curve entry/exit) passes with <15% distortion
    t = np.arange(0, 120, DT)
    ks = 8.0e-4 * np.sin(2 * math.pi * 0.05 * t)
    _, outs = run(initial_state(), ks)
    self.assertLess(np.max(np.abs(outs[2000:] - ks[2000:])), 1.2e-4)

  def test_settle_keeps_damping_off_after_freeze(self):
    # right after a freeze ends, the damping stays disengaged for
    # SETTLE_TIME: output tracks the input exactly during the settle
    state = initial_state()
    state, _ = run(state, np.zeros(600), frozen=True)
    t = np.arange(0, 3, DT)
    ks = 2.0e-4 * np.sin(2 * math.pi * 2.0 * t)
    state, outs = run(state, ks, frozen=False)
    n_settle = int(SETTLE_TIME / DT) - 2  # settle timer ticks down per step
    np.testing.assert_allclose(outs[:n_settle], ks[:n_settle], atol=1e-9)
    # after the settle expires the damping is active again
    self.assertLess(np.max(np.abs(outs[200:])), 0.85 * 2.0e-4)


if __name__ == "__main__":
  unittest.main()
