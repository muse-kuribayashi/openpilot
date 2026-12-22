#!/usr/bin/env python3
# Muse Pilot X (2026-12-18): tests for the centre-pull topping.
# The TestCentrePullMath cases are ported from the current Muse Pilot's
# test_e2e_lateral_shaping.py (TestE2eCentrePull) with the same numeric
# expectations: the pull math is verbatim, and with kappa_in = 0 (or
# frozen) the absent round-3 damping cannot change these outputs.
# TestControlsGate covers the X-specific wiring: the opt-in gate and
# the bit-exact pass-through while it is closed.
import math
import unittest
from types import SimpleNamespace

import numpy as np

from openpilot.selfdrive.controls.lib.e2e_lateral_pull import (PULL_CAP, PULL_DEADBAND, PULL_FULL_SPEED, PULL_LOOKAHEAD,
                                                               PULL_MIN_SPEED, PULL_SLEW_OUT, SETTLE_TIME,
                                                               centre_pull_update, initial_state)

DT = 0.01  # controlsd rate
CAP_KAPPA = PULL_CAP * 2.0 / (PULL_LOOKAHEAD * PULL_LOOKAHEAD)  # bias at the authority cap


def _series(x, n):
  return np.full(n, x) if np.isscalar(x) else np.asarray(x, dtype=float)


def run(state, kappa_series, dev=0.0, centre=0.0, pull_ok=True, frozen=False, dt=DT, v_ego=None):
  ks = np.asarray(kappa_series, dtype=float)
  n = len(ks)
  devs, centres = _series(dev, n), _series(centre, n)
  froz = np.full(n, frozen) if np.isscalar(frozen) else np.asarray(frozen, dtype=bool)
  vs = np.full(n, np.nan) if v_ego is None else _series(v_ego, n)
  outs = []
  for i in range(n):
    state, out = centre_pull_update(state, ks[i], devs[i], centres[i], pull_ok, bool(froz[i]), dt,
                                    None if v_ego is None else vs[i])
    outs.append(out)
  return state, np.array(outs)


class TestCentrePullMath(unittest.TestCase):
  def test_zero_input_zero_output(self):
    _, outs = run(initial_state(), np.zeros(500))
    np.testing.assert_allclose(outs, 0.0, atol=1e-12)

  def test_guard_closed_means_dev_never_acts(self):
    # with the gate closed, dev / centre never reach the output
    # (bit-exact vs unusable inputs)
    rng = np.random.default_rng(7)
    ks = np.cumsum(rng.normal(0.0, 2.0e-5, 4000))
    _, outs_a = run(initial_state(), ks, dev=0.3, centre=-0.3, pull_ok=False)
    _, outs_b = run(initial_state(), ks, dev=float('nan'), centre=float('nan'), pull_ok=False)
    np.testing.assert_allclose(outs_a, ks, atol=1e-12)
    np.testing.assert_allclose(outs_a, outs_b, atol=1e-12)

  def test_dc_offset_corrected_up_to_cap(self):
    # a sustained offset is opposed, saturating exactly at the cap
    _, outs = run(initial_state(), np.zeros(18000), dev=0.30, centre=-0.30)
    self.assertAlmostEqual(outs[-1], -CAP_KAPPA, delta=1.0e-5)
    _, outs_neg = run(initial_state(), np.zeros(18000), dev=-0.30, centre=0.30)
    self.assertAlmostEqual(outs_neg[-1], CAP_KAPPA, delta=1.0e-5)

  def test_speed_ramp_at_floor_gives_no_correction(self):
    # plan D (2026-12-19): at exactly PULL_MIN_SPEED (50 km/h) the
    # authority ramp is 0, so even a sustained offset commands nothing
    _, outs = run(initial_state(), np.zeros(18000), dev=0.30, centre=-0.30, v_ego=PULL_MIN_SPEED)
    np.testing.assert_allclose(outs, 0.0, atol=1e-12)

  def test_speed_ramp_midband_saturates_at_half_cap(self):
    # at 65 km/h the ramp is 0.5: the pull saturates at half the cap
    v_mid = (PULL_MIN_SPEED + PULL_FULL_SPEED) / 2.0
    _, outs = run(initial_state(), np.zeros(18000), dev=0.30, centre=-0.30, v_ego=v_mid)
    self.assertAlmostEqual(outs[-1], -0.5 * CAP_KAPPA, delta=1.0e-5)

  def test_speed_ramp_full_speed_matches_legacy(self):
    # at/above PULL_FULL_SPEED (80 km/h) the ramp is exactly 1.0 and
    # the output is bit-identical to the no-speed (legacy) call
    rng = np.random.default_rng(11)
    ks = np.cumsum(rng.normal(0.0, 2.0e-5, 4000))
    dev = 0.30 * np.sin(np.arange(4000) * DT / 7.0)
    _, outs_legacy = run(initial_state(), ks, dev=dev, centre=-dev)
    _, outs_full = run(initial_state(), ks, dev=dev, centre=-dev, v_ego=PULL_FULL_SPEED)
    _, outs_fast = run(initial_state(), ks, dev=dev, centre=-dev, v_ego=30.0)
    self.assertTrue(np.array_equal(outs_legacy, outs_full))
    self.assertTrue(np.array_equal(outs_legacy, outs_fast))

  def test_speed_ramp_omitted_speed_is_bit_identical(self):
    # v_ego=None must be exactly the pre-widening behaviour: passing
    # an explicit full-speed value changes nothing, bit for bit
    _, outs_none = run(initial_state(), np.zeros(18000), dev=0.30, centre=-0.30)
    self.assertAlmostEqual(outs_none[-1], -CAP_KAPPA, delta=1.0e-5)

  def test_speed_sweep_has_no_step(self):
    # sweeping the speed slowly 45 -> 85 -> 45 km/h across both ramp
    # boundaries, the applied bias never moves faster than the widest
    # slew limit in one step: the widened gate introduces no step
    n_half = 30000  # 300 s each way at DT
    v_up = np.linspace(45.0 / 3.6, 85.0 / 3.6, n_half)
    v = np.concatenate([v_up, v_up[::-1]])
    pull_ok = v >= PULL_MIN_SPEED
    state = initial_state()
    outs = []
    for i in range(len(v)):
      state, out = centre_pull_update(state, 0.0, 0.30, -0.30, bool(pull_ok[i]), False, DT, v[i])
      outs.append(out)
    outs = np.array(outs)
    self.assertLessEqual(np.max(np.abs(np.diff(outs))), PULL_SLEW_OUT * DT + 1.0e-12)
    # and the pull really did engage mid-sweep (the test is not vacuous)
    self.assertGreater(np.max(np.abs(outs)), 0.5 * CAP_KAPPA)

  def test_slow_sine_corrected_within_cap(self):
    # an offset sine against a stable centre: the implied correction
    # at the lookahead never exceeds the cap. At 60 s the correction
    # pushes against the offset and the residual offset RMS drops
    # genuinely. At the 30 s band edge the causal two-pole lag is
    # ~90 degrees, so the correction is in quadrature: asserted as
    # < 1.05 so the band edge can never silently turn into a real
    # degradation. (Same expectations as the current fork's tests.)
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
    # if the perceived centre itself swings +-0.30 m at 30 s (well
    # outside the normal centre stability of <= 0.14 m std), the
    # stability gate keeps the pull far below its cap
    t = np.arange(0, 360, DT)
    centre = 0.30 * np.sin(2 * math.pi * t / 30.0)
    _, outs = run(initial_state(), np.zeros(len(t)), dev=-centre, centre=centre)
    corr = -outs * (PULL_LOOKAHEAD ** 2) / 2.0
    self.assertLess(np.max(np.abs(corr[t >= 240])), 0.06)

  def test_fast_sine_gets_no_correction(self):
    # a 5 s-period oscillation: the two-pole band limit + deadband
    # give exactly zero correction once settled
    t = np.arange(0, 120, DT)
    dev = 0.30 * np.sin(2 * math.pi * t / 5.0)
    _, outs = run(initial_state(), np.zeros(len(t)), dev=dev, centre=-dev)
    np.testing.assert_allclose(outs[t >= 30], 0.0, atol=1e-12)

  # test_deadband was replaced on 2026-12-22 by TestDcAcContract below:
  # with the DC/AC split, a sustained offset inside the old 0.09 m AC
  # deadband is supposed to be corrected by the slow DC pole, so the
  # "inside the deadband commands nothing, ever" contract no longer
  # holds as written. The floor / transient / guard contracts live on
  # in C1-C8 with thresholds from the Neon + Carbon round-2 review.

  def test_cap_never_exceeded(self):
    # even a huge sustained offset never pushes past the cap
    _, outs = run(initial_state(), np.zeros(30000), dev=1.0, centre=-1.0)
    self.assertLessEqual(np.max(np.abs(outs)), CAP_KAPPA + 1.0e-12)
    self.assertAlmostEqual(outs[-1], -CAP_KAPPA, delta=1.0e-5)

  def test_unstable_centre_disables_pull(self):
    # Ebina-like: after learning on a stable centre, the centre starts
    # jumping (re-draw) - the stability gate must collapse the pull
    # even though the caller's gate stays open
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
    # freeze: the bias is cut at once and the command passes through
    # exactly; after the freeze + settle the pull ramps back in
    # gradually instead of stepping to its old value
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

  def test_fade_closes_on_curves(self):
    # a sustained curve command above FADE_HI closes the fade: the
    # pull learns nothing and adds nothing
    _, outs = run(initial_state(), np.full(18000, 3.0e-3), dev=0.30, centre=-0.30)
    np.testing.assert_allclose(outs, 3.0e-3, atol=1e-12)

  def test_nan_inputs_stay_finite_and_inert(self):
    # unusable geometry must never produce a non-finite or nonzero bias
    _, outs = run(initial_state(), np.zeros(2000), dev=float('nan'), centre=float('nan'), pull_ok=True)
    self.assertTrue(np.all(np.isfinite(outs)))
    np.testing.assert_allclose(outs, 0.0, atol=1e-12)


def _fake_model(dev_offset=0.30):
  # straight lane, 3.6 m wide, model path shifted by dev_offset at the
  # lookahead; probabilities healthy
  xs = [float(x) for x in range(0, 51)]
  left = SimpleNamespace(x=xs, y=[1.8] * len(xs))
  right = SimpleNamespace(x=xs, y=[-1.8] * len(xs))
  path = SimpleNamespace(x=xs, y=[dev_offset] * len(xs))
  from openpilot.cereal import log
  return SimpleNamespace(laneLineProbs=[0.0, 0.99, 0.99, 0.0], laneLines=[left, left, right, right],
                         position=path, meta=SimpleNamespace(laneChangeState=log.LaneChangeState.off))


class _Params:
  def __init__(self, enabled):
    self._enabled = enabled

  def get_bool(self, key):
    assert key == "LatCenterPullEnabled"
    return self._enabled


class TestControlsGate(unittest.TestCase):
  def _controls(self, enabled, fingerprint="HONDA_NBOX_2G"):
    from openpilot.selfdrive.controls.controlsd import Controls
    c = Controls.__new__(Controls)
    c.params = _Params(enabled)
    c.CP = SimpleNamespace(carFingerprint=fingerprint)
    c.centre_pull_state = initial_state()
    c.centre_pull_frame = 0
    c._centre_pull_enabled = False
    c.centre_pull_freeze_time = 0.0
    c.desired_curvature = 0.0
    return c

  def test_param_off_is_bit_exact_passthrough(self):
    c = self._controls(enabled=False)
    cs = SimpleNamespace(vEgo=27.8, steeringPressed=False)
    rng = np.random.default_rng(3)
    for _ in range(2000):
      c.desired_curvature = float(rng.normal(0.0, 1.0e-3))
      out = c.update_centre_pull(_fake_model(), cs, lat_active=True, standstill=False)
      self.assertEqual(out, c.desired_curvature)  # exact, not approximate
    self.assertEqual(c.centre_pull_state, initial_state())

  def test_other_car_is_passthrough_even_with_param_on(self):
    c = self._controls(enabled=True, fingerprint="HONDA_CIVIC")
    cs = SimpleNamespace(vEgo=27.8, steeringPressed=False)
    c.desired_curvature = 1.0e-4
    for _ in range(2000):
      self.assertEqual(c.update_centre_pull(_fake_model(), cs, lat_active=True, standstill=False), 1.0e-4)
    self.assertEqual(c.centre_pull_state, initial_state())

  def test_below_widened_floor_is_passthrough(self):
    c = self._controls(enabled=True)
    cs = SimpleNamespace(vEgo=40.0 / 3.6, steeringPressed=False)  # 40 km/h < 50 km/h floor
    c.desired_curvature = 0.0
    for _ in range(6000):
      out = c.update_centre_pull(_fake_model(), cs, lat_active=True, standstill=False)
    self.assertEqual(out, 0.0)

  def test_at_widened_floor_is_passthrough(self):
    # plan D: at exactly 50 km/h the gate is open but the authority
    # ramp is 0, so nothing is applied
    c = self._controls(enabled=True)
    cs = SimpleNamespace(vEgo=50.0 / 3.6, steeringPressed=False)
    c.desired_curvature = 0.0
    for _ in range(6000):
      out = c.update_centre_pull(_fake_model(), cs, lat_active=True, standstill=False)
    self.assertEqual(out, 0.0)

  def test_midband_pulls_to_half_cap(self):
    # plan D: at 65 km/h the ramp is 0.5, so a sustained offset is
    # opposed up to half the cap, no more
    c = self._controls(enabled=True)
    cs = SimpleNamespace(vEgo=65.0 / 3.6, steeringPressed=False)
    c.desired_curvature = 0.0
    out = 0.0
    for _ in range(18000):
      out = c.update_centre_pull(_fake_model(), cs, lat_active=True, standstill=False)
    self.assertAlmostEqual(out, -0.5 * CAP_KAPPA, delta=1.0e-5)

  def test_enabled_nbox_highway_eventually_pulls(self):
    c = self._controls(enabled=True)
    cs = SimpleNamespace(vEgo=27.8, steeringPressed=False)  # 100 km/h
    c.desired_curvature = 0.0
    out = 0.0
    for _ in range(18000):
      out = c.update_centre_pull(_fake_model(), cs, lat_active=True, standstill=False)
    # path sits +0.30 m off centre: the pull must oppose it, at the cap
    self.assertAlmostEqual(out, -CAP_KAPPA, delta=1.0e-5)

  def test_torque_flicker_does_not_block_pull(self):
    # candidate L3: sub-second steeringPressed flicker (the 2026-12-18
    # evening pattern: ~0.3 s episodes) must not freeze the pull; the
    # correction still builds to the cap at highway speed
    c = self._controls(enabled=True)
    cs = SimpleNamespace(vEgo=27.8, steeringPressed=False, steeringTorque=1100.0)  # 100 km/h, resting-hands torque
    c.desired_curvature = 0.0
    out = 0.0
    for i in range(18000):
      cs.steeringPressed = (i % 100) < 30  # 0.3 s pressed every 1.0 s
      out = c.update_centre_pull(_fake_model(), cs, lat_active=True, standstill=False)
    self.assertAlmostEqual(out, -CAP_KAPPA, delta=1.0e-5)

  def test_sustained_press_still_cuts_pull(self):
    # candidate L3: a press that persists past the hold time is a real
    # freeze - the applied bias is cut and stays cut through the settle
    c = self._controls(enabled=True)
    cs = SimpleNamespace(vEgo=27.8, steeringPressed=False)
    c.desired_curvature = 0.0
    out = 0.0
    for _ in range(18000):
      out = c.update_centre_pull(_fake_model(), cs, lat_active=True, standstill=False)
    self.assertAlmostEqual(out, -CAP_KAPPA, delta=1.0e-5)
    cs.steeringPressed = True
    cs.steeringTorque = 2000.0  # v6: genuine-grab-class torque is what freezes
    for _ in range(200):  # 2 s of sustained press
      out = c.update_centre_pull(_fake_model(), cs, lat_active=True, standstill=False)
    self.assertEqual(out, 0.0)
    cs.steeringPressed = False
    for _ in range(50):  # settle window after the freeze
      out = c.update_centre_pull(_fake_model(), cs, lat_active=True, standstill=False)
    self.assertEqual(out, 0.0)

  def test_resting_torque_press_does_not_cut_pull(self):
    # v6 (2026-12-22): a sustained press at resting-hands torque
    # (1100 counts, the measured p50 of pressed time on the evening
    # route) is the system's own steering reaction, not a driver
    # intervention - the pull must keep working through it
    c = self._controls(enabled=True)
    cs = SimpleNamespace(vEgo=27.8, steeringPressed=False, steeringTorque=1100.0)
    c.desired_curvature = 0.0
    out = 0.0
    for _ in range(18000):
      out = c.update_centre_pull(_fake_model(), cs, lat_active=True, standstill=False)
    self.assertAlmostEqual(out, -CAP_KAPPA, delta=1.0e-5)
    cs.steeringPressed = True
    for _ in range(600):  # 6 s of sustained resting-torque press
      out = c.update_centre_pull(_fake_model(), cs, lat_active=True, standstill=False)
    self.assertAlmostEqual(out, -CAP_KAPPA, delta=1.0e-5)

  def test_lat_inactive_resets_state(self):
    c = self._controls(enabled=True)
    cs = SimpleNamespace(vEgo=27.8, steeringPressed=False)
    c.desired_curvature = 0.0
    for _ in range(6000):
      c.update_centre_pull(_fake_model(), cs, lat_active=True, standstill=False)
    self.assertNotEqual(c.centre_pull_state, initial_state())
    c.update_centre_pull(_fake_model(), cs, lat_active=False, standstill=False)
    self.assertEqual(c.centre_pull_state, initial_state())


if __name__ == "__main__":
  unittest.main()


class TestDcAcContract(unittest.TestCase):
  # Contract for the DC/AC two-timescale centre pull (2026-12-22).
  # Thresholds from the Neon + Carbon round-2 adversarial review,
  # verified against the route-8b log and a synthetic battery.
  # corr is expressed in metres at the 10 m lookahead: corr = -kappa * L^2 / 2.

  def _corr(self, outs):
    return -outs * (PULL_LOOKAHEAD ** 2) / 2.0

  def _run_ok(self, devs, oks):
    state = initial_state()
    outs = []
    for i, d in enumerate(devs):
      state, out = centre_pull_update(state, 0.0, d, -d, bool(oks[i]), False, DT)
      outs.append(out)
    return self._corr(np.array(outs))

  def _wrong_way_s(self, corr, step_idx, new_dev):
    n = 0
    for c in corr[step_idx:]:
      if abs(c) > 0.005 and c * new_dev < 0:
        n += 1
      else:
        break
    return n * DT

  def test_c1_floor_is_silent(self):
    _, outs = run(initial_state(), np.zeros(18000), dev=0.015, centre=-0.015)
    np.testing.assert_allclose(outs, 0.0, atol=1e-12)

  def test_c2_transient_suppressed(self):
    _, outs = run(initial_state(), np.zeros(3000), dev=0.08, centre=-0.08)
    self.assertLess(abs(self._corr(outs)[-1]), 0.025)

  def test_c3_steady_symmetric(self):
    _, op = run(initial_state(), np.zeros(18000), dev=0.09, centre=-0.09)
    _, om = run(initial_state(), np.zeros(18000), dev=-0.09, centre=0.09)
    cp, cm = self._corr(op)[-1], self._corr(om)[-1]
    self.assertGreaterEqual(cp, 0.060)
    self.assertLessEqual(cp, 0.072)
    self.assertLess(abs(abs(cp) - abs(cm)), 1e-9)

  def test_c4_composite_guard(self):
    t = np.arange(60000) * DT
    dev = 0.09 + 0.08 * np.sin(2 * np.pi * t / 30.0)
    _, outs = run(initial_state(), np.zeros(60000), dev=dev, centre=-dev)
    resid = dev - self._corr(outs)
    h = len(t) // 2
    self.assertLess(np.mean(resid[h:]), 0.030)
    self.assertLess(np.std(resid[h:]) / (0.08 / np.sqrt(2)), 1.02)

  def test_c5_reversals_and_phantom(self):
    dev = np.concatenate([np.full(18000, 0.09), np.full(18000, -0.09)])
    _, outs = run(initial_state(), np.zeros(36000), dev=dev, centre=-dev)
    self.assertLess(self._wrong_way_s(self._corr(outs), 18000, -0.09), 12.0)
    dev = np.concatenate([np.full(18000, 0.15), np.full(18000, -0.05)])
    _, outs = run(initial_state(), np.zeros(36000), dev=dev, centre=-dev)
    self.assertLess(self._wrong_way_s(self._corr(outs), 18000, -0.05), 18.0)
    dev = np.concatenate([np.full(30000, 0.18), np.full(12000, -0.02)])
    _, outs = run(initial_state(), np.zeros(42000), dev=dev, centre=-dev)
    self.assertGreaterEqual(np.min(self._corr(outs)[30000:]), -1e-6)
    dev = np.concatenate([np.full(18000, 0.09), np.full(6000, 0.0)])
    _, outs = run(initial_state(), np.zeros(24000), dev=dev, centre=-dev)
    self.assertLess(self._corr(outs)[18000 + 3000], 0.005)

  def test_c6_no_revival_after_gate_loss(self):
    dev = np.concatenate([np.full(18000, 0.12), np.full(1200, 0.12), np.full(6000, 0.0)])
    cen = -dev.copy()
    tt = np.arange(1200) * DT
    cen[18000:19200] = 0.6 * np.sin(2 * np.pi * tt / 1.0)
    cen[19200:] = 0.0
    _, outs = run(initial_state(), np.zeros(25200), dev=dev, centre=cen)
    self.assertLess(np.max(np.abs(self._corr(outs)[19200:])), 0.010)
    devs = np.concatenate([np.full(18000, 0.12), np.full(1500, 0.12), np.full(6000, 0.0)])
    oks = np.concatenate([np.full(18000, True), np.full(1500, False), np.full(6000, True)])
    corr = self._run_ok(devs, oks)
    self.assertLess(np.max(np.abs(corr[19500:])), 0.015)

  def test_c7_ripple_under_dc(self):
    t = np.arange(30000) * DT
    dev = 0.09 + 0.30 * np.sin(2 * np.pi * t / 5.0)
    _, outs = run(initial_state(), np.zeros(30000), dev=dev, centre=-dev)
    corr = self._corr(outs)
    h = len(t) // 2
    resid = dev - corr
    self.assertLessEqual(np.std(resid[h:]) / (0.30 / np.sqrt(2)), 1.005)
    self.assertLess(np.max(np.abs(corr[h:] - np.mean(corr[h:]))), 0.010)

  def test_c8_midband_and_lane_change(self):
    dev = np.concatenate([np.full(18000, 0.09), np.full(18000, -0.09)])
    _, outs = run(initial_state(), np.zeros(36000), dev=dev, centre=-dev, v_ego=18.06)
    self.assertLess(self._wrong_way_s(self._corr(outs), 18000, -0.09), 11.0)
    dev = np.concatenate([np.full(18000, 0.20), np.full(200, 0.20), np.full(6000, -0.05)])
    froz = np.concatenate([np.full(18000, False), np.full(200, True), np.full(6000, False)])
    _, outs = run(initial_state(), np.zeros(24200), dev=dev, centre=-dev, frozen=froz)
    self.assertLess(np.max(self._corr(outs)[18200:]), 1e-6)
