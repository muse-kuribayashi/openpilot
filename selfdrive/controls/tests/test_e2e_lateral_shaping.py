#!/usr/bin/env python3
import math
import unittest

import numpy as np

from openpilot.selfdrive.controls.lib.e2e_lateral_shaping import (FADE_HI, PULL_CAP, PULL_DEADBAND,
                                                                  PULL_LOOKAHEAD, SETTLE_TIME,
                                                                  e2e_lateral_update, initial_state)

DT = 0.01  # controlsd rate
CAP_KAPPA = PULL_CAP * 2.0 / (PULL_LOOKAHEAD * PULL_LOOKAHEAD)  # bias at the authority cap


def _series(x, n):
  return np.full(n, x) if np.isscalar(x) else np.asarray(x, dtype=float)


def run(state, kappa_series, dev=0.0, centre=0.0, guard_ok=True, frozen=False, dt=DT):
  ks = np.asarray(kappa_series, dtype=float)
  n = len(ks)
  devs, centres = _series(dev, n), _series(centre, n)
  froz = np.full(n, frozen) if np.isscalar(frozen) else np.asarray(frozen, dtype=bool)
  outs = []
  for i in range(n):
    state, out = e2e_lateral_update(state, ks[i], devs[i], centres[i], guard_ok, bool(froz[i]), dt)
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

  def test_guard_closed_means_dev_never_acts(self):
    # round 4 contract: with the guard closed, dev / centre are never
    # learned and never reach the output (bit-exact vs unusable inputs)
    rng = np.random.default_rng(7)
    ks = np.cumsum(rng.normal(0.0, 2.0e-5, 4000))
    _, outs_a = run(initial_state(), ks, dev=0.3, centre=-0.3, guard_ok=False)
    _, outs_b = run(initial_state(), ks, dev=float('nan'), centre=float('nan'), guard_ok=False)
    np.testing.assert_allclose(outs_a, outs_b, atol=1e-12)

  def test_guard_open_pull_eventually_acts(self):
    # ... and with the guard open, a sustained offset does pull
    _, outs_a = run(initial_state(), np.zeros(12000), dev=0.3, centre=-0.3, guard_ok=True)
    _, outs_b = run(initial_state(), np.zeros(12000), guard_ok=False)
    self.assertLess(outs_a[-1], outs_b[-1] - 1.0e-3)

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


class TestE2eCentrePull(unittest.TestCase):
  def test_dc_offset_corrected_up_to_cap(self):
    # (a) a sustained offset is opposed, saturating exactly at the cap
    _, outs = run(initial_state(), np.zeros(18000), dev=0.30, centre=-0.30)
    self.assertAlmostEqual(outs[-1], -CAP_KAPPA, delta=1.0e-5)
    _, outs_neg = run(initial_state(), np.zeros(18000), dev=-0.30, centre=0.30)
    self.assertAlmostEqual(outs_neg[-1], CAP_KAPPA, delta=1.0e-5)

  def test_slow_sine_corrected_within_cap(self):
    # (a) an offset sine against a stable centre: the implied
    # correction at the lookahead never exceeds the cap. At 60 s,
    # where tonight's wander energy concentrates, the correction
    # pushes against the offset and the residual offset RMS drops
    # genuinely. At the 30 s band edge the causal two-pole lag is
    # ~90 degrees, so the correction is in quadrature: it stays
    # within a few percent of neutral (measured 1.04 at a
    # cap-saturating 0.30 m amplitude, and exactly zero at a
    # realistic 0.15 m amplitude, which the deadband absorbs) -
    # asserted as < 1.05 so the band edge can never silently turn
    # into a real degradation.
    for period, rms_ratio_max, check_phase in ((30.0, 1.05, False), (60.0, 0.87, True)):  # measured: 1.040 / 0.854
      t = np.arange(0, 360, DT)
      dev = 0.30 * np.sin(2 * math.pi * t / period)
      _, outs = run(initial_state(), np.zeros(len(t)), dev=dev, centre=0.0)
      corr = -outs * (PULL_LOOKAHEAD ** 2) / 2.0  # offset correction at the lookahead
      settled = t >= 240
      self.assertLessEqual(np.max(np.abs(corr)), PULL_CAP + 1.0e-9)
      if check_phase:
        self.assertGreater(np.mean(dev[settled] * corr[settled]), 0.0)  # pushes against dev
      self.assertLess(np.sqrt(np.mean((dev[settled] - corr[settled]) ** 2)),
                      rms_ratio_max * np.sqrt(np.mean(dev[settled] ** 2)))

  def test_hard_centre_swing_suppresses_pull(self):
    # (a/e) if the perceived centre itself swings +-0.30 m at 30 s
    # (well outside tonight's normal centre stability of <= 0.14 m
    # std), the stability gate keeps the pull far below its cap
    t = np.arange(0, 360, DT)
    centre = 0.30 * np.sin(2 * math.pi * t / 30.0)
    _, outs = run(initial_state(), np.zeros(len(t)), dev=-centre, centre=centre)
    corr = -outs * (PULL_LOOKAHEAD ** 2) / 2.0
    self.assertLess(np.max(np.abs(corr[t >= 240])), 0.06)

  def test_fast_sine_gets_no_correction(self):
    # (b) a 5 s-period oscillation is inside the reversal band's
    # neighbourhood: the two-pole band limit + deadband give exactly
    # zero correction once settled
    t = np.arange(0, 120, DT)
    dev = 0.30 * np.sin(2 * math.pi * t / 5.0)
    _, outs = run(initial_state(), np.zeros(len(t)), dev=dev, centre=-dev)
    np.testing.assert_allclose(outs[t >= 30], 0.0, atol=1e-12)

  def test_deadband(self):
    # (c) an offset inside the deadband commands nothing, ever
    _, outs = run(initial_state(), np.zeros(18000), dev=PULL_DEADBAND - 0.01, centre=-(PULL_DEADBAND - 0.01))
    np.testing.assert_allclose(outs, 0.0, atol=1e-12)
    # just outside it, the correction is only the excess over the deadband
    _, outs2 = run(initial_state(), np.zeros(18000), dev=PULL_DEADBAND + 0.01, centre=-(PULL_DEADBAND + 0.01))
    self.assertAlmostEqual(outs2[-1], -0.01 * 2.0 / (PULL_LOOKAHEAD ** 2), delta=1.0e-5)

  def test_cap_never_exceeded(self):
    # (d) even a huge sustained offset never pushes past the cap
    _, outs = run(initial_state(), np.zeros(30000), dev=1.0, centre=-1.0)
    self.assertLessEqual(np.max(np.abs(outs)), CAP_KAPPA + 1.0e-12)
    self.assertAlmostEqual(outs[-1], -CAP_KAPPA, delta=1.0e-5)

  def test_unstable_centre_disables_pull(self):
    # (e) Ebina-like: after learning on a stable centre, the centre
    # starts jumping (re-draw) - the stability gate must collapse the
    # pull even though the guard itself stays open
    state = initial_state()
    state, outs1 = run(state, np.zeros(6000), dev=0.30, centre=-0.30)
    self.assertAlmostEqual(outs1[-1], -CAP_KAPPA, delta=3.0e-4)
    t = np.arange(0, 60, DT)
    centre = np.where((t % 4.0) < 2.0, 0.60, -1.20)  # +-0.9 m jumps around the old centre
    _, outs2 = run(state, np.zeros(len(t)), dev=-centre, centre=centre)
    late = t >= 12
    self.assertLess(np.max(np.abs(outs2[late])), 0.1 * CAP_KAPPA)
    self.assertLess(np.max(np.abs(outs2[t >= 30])), 0.02 * CAP_KAPPA)

  def test_freeze_cuts_pull_and_reentry_is_gradual(self):
    # (f) freeze: the bias is cut at once and the command passes
    # through exactly; after the freeze + settle the pull ramps back
    # in gradually instead of stepping to its old value
    state = initial_state()
    state, outs1 = run(state, np.zeros(6000), dev=0.30, centre=-0.30)
    self.assertAlmostEqual(outs1[-1], -CAP_KAPPA, delta=3.0e-4)
    t = np.arange(0, 3, DT)
    wiggle = 2.0e-4 * np.sin(2 * math.pi * 0.5 * t)
    state, outs_frozen = run(state, wiggle, dev=0.30, centre=-0.30, frozen=True)
    np.testing.assert_allclose(outs_frozen, wiggle, atol=1e-9)
    state, outs_settle = run(state, np.zeros(600), dev=0.30, centre=-0.30, frozen=False)
    n_settle = int(SETTLE_TIME / DT) - 2
    np.testing.assert_allclose(outs_settle[:n_settle], 0.0, atol=1e-12)
    # 5 s after the settle the envelope is only part-way back
    self.assertLess(abs(outs_settle[-1]), 0.5 * CAP_KAPPA)
    self.assertLess(outs_settle[-1], 0.0)


if __name__ == "__main__":
  unittest.main()
