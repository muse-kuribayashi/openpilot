#!/usr/bin/env python3
import math
import unittest

import numpy as np

from openpilot.selfdrive.controls.lib.drive_helpers import MAX_LATERAL_ACCEL_NO_ROLL, MAX_LATERAL_JERK, CurvatureClip, clip_curvature
from openpilot.selfdrive.controls.lib.e2e_lateral_shaping import (FADE_HI, PULL_CAP, PULL_DEADBAND,
                                                                  PULL_LOOKAHEAD, PULL_PD_CAP, PULL_PD_DEADBAND, PULL_PD_FADE_LO, PULL_PD_KP, SETTLE_TIME,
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
    self.assertLess(outs_a[-1], outs_b[-1] - 1.0e-5)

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

  def test_no_step_at_settle_expiry(self):
    # a command that moved during the freeze must not produce a one-frame
    # step when the damping re-engages: the split filter re-seeds on the
    # live command while disengaged (2026-12-12 routes 6c-70 measured
    # stale-residue steps up to 6.97e-4 1/m at settle expiry)
    state = initial_state()
    state, _ = run(state, np.zeros(600))
    # driver steers: command ramps to a new level during freeze + settle
    state, outs_f = run(state, np.linspace(0.0, 5.0e-4, 300), frozen=True)
    state, outs = run(state, np.full(400, 5.0e-4), frozen=False)
    self.assertLess(np.max(np.abs(np.diff(np.r_[outs_f[-1], outs]))), 1.0e-6)
    # and the damping still acts on new fast content afterwards
    t = np.arange(0, 10, DT)
    ks = 5.0e-4 + 2.0e-4 * np.sin(2 * math.pi * 2.0 * t)
    _, outs2 = run(state, ks)
    self.assertLess(np.max(np.abs(outs2[500:] - 5.0e-4)), 0.8 * 2.0e-4)


class TestE2eCentrePull(unittest.TestCase):
  # 2026-12-10 small-authority PD pull (route 61: the round-4 pull was
  # exactly inert on the highway; see PULL_PD_* notes in the lib).
  def test_dc_offset_opposed_both_signs(self):
    _, outs = run(initial_state(), np.zeros(6000), dev=0.40, centre=-0.40)
    self.assertAlmostEqual(outs[-1], -PULL_PD_KP * (0.40 - PULL_PD_DEADBAND), delta=1.0e-6)
    _, outs_neg = run(initial_state(), np.zeros(6000), dev=-0.40, centre=0.40)
    self.assertAlmostEqual(outs_neg[-1], PULL_PD_KP * (0.40 - PULL_PD_DEADBAND), delta=1.0e-6)

  def test_cap_never_exceeded(self):
    _, outs = run(initial_state(), np.zeros(6000), dev=2.0, centre=-2.0)
    self.assertLessEqual(np.max(np.abs(outs)), PULL_PD_CAP + 1.0e-12)
    self.assertAlmostEqual(outs[-1], -PULL_PD_CAP, delta=1.0e-9)

  def test_deadband(self):
    _, outs = run(initial_state(), np.zeros(6000), dev=PULL_PD_DEADBAND - 0.01, centre=0.0)
    self.assertAlmostEqual(outs[-1], 0.0, delta=1.0e-9)

  def test_rate_term_opposes_growing_offset(self):
    t = np.arange(0, 20, DT)
    dev = 0.10 + 0.02 * t
    _, outs = run(initial_state(), np.zeros(len(t)), dev=dev, centre=-dev)
    self.assertLess(outs[-1], -PULL_PD_KP * (dev[-1] - PULL_PD_DEADBAND) * 0.9)

  def test_freeze_cuts_pull(self):
    state, _ = run(initial_state(), np.zeros(6000), dev=0.40, centre=-0.40)
    t = np.arange(0, 3, DT)
    wiggle = 2.0e-4 * np.sin(2 * math.pi * 0.5 * t)
    _, outs = run(state, wiggle, dev=0.40, centre=-0.40, frozen=True)
    np.testing.assert_allclose(outs, wiggle, atol=1e-9)

  def test_guard_closed_no_pull(self):
    _, outs = run(initial_state(), np.zeros(6000), dev=0.40, centre=-0.40, guard_ok=False)
    np.testing.assert_allclose(outs, 0.0, atol=1e-12)

  def test_pd_fade_gentle_curve_and_tight_zero(self):
    # 2026-12-11 route 6b: at the PD fade start a sustained offset gets the
    # full steady P term (the damping fade alone left only ~half there),
    # while at/above FADE_HI the pull is still exactly zero.
    k = PULL_PD_FADE_LO
    _, outs = run(initial_state(), np.full(12000, k), dev=0.40, centre=-0.40)
    self.assertAlmostEqual(outs[-1] - k, -PULL_PD_KP * (0.40 - PULL_PD_DEADBAND), delta=2.0e-6)
    for k_tight in (FADE_HI, 3.0e-3, -3.0e-3):
      _, outs = run(initial_state(), np.full(12000, k_tight), dev=0.40, centre=-0.40)
      self.assertAlmostEqual(outs[-1], k_tight, delta=1.0e-9)


class TestE2eGateOpenEdge(unittest.TestCase):
  # controlsd resets this state on every frame the Experimental/DEC gate
  # is closed (and starts from it at boot), so the first gate-open frame
  # always sees initial_state(). That frame must not step: the input is
  # already clip_curvature-limited against the previous (raw) command,
  # so any attenuation here is a step downstream of the rate limit.
  # Unseeded, the zero state passed only ~0.556x the input on frame one.
  def test_gate_open_first_frame_no_step(self):
    for k in (5.0e-4, -5.0e-4, 1.35e-3, -3.0e-3):
      state, outs = run(initial_state(), [k], guard_ok=False)
      self.assertAlmostEqual(outs[0], k, delta=1.0e-12)
      self.assertAlmostEqual(state[0], abs(k), delta=1.0e-12)  # abs_curv_smooth
      self.assertAlmostEqual(state[1], k, delta=1.0e-12)       # kappa_lp

  def test_gate_open_then_sign_reversal_matches_converged(self):
    # Seeding must leave no memory of zero: one frame after the gate
    # opens on a steady command, a sign reversal (and everything after)
    # behaves exactly as it would had the shaping been running all along.
    k = 5.0e-4
    t = np.arange(0, 10, DT)
    after = np.r_[np.full(200, -k), -k + 2.0e-4 * np.sin(2 * math.pi * 0.5 * t)]
    state_new, _ = run(initial_state(), [k], guard_ok=False)
    state_old, _ = run(initial_state(), np.full(3000, k), guard_ok=False)
    _, outs_new = run(state_new, after, guard_ok=False)
    _, outs_old = run(state_old, after, guard_ok=False)
    np.testing.assert_allclose(outs_new, outs_old, atol=1.0e-12)

  def test_gate_flicker_never_attenuates(self):
    # Gate toggling every frame (reset between frames, as controlsd
    # does while closed): every open frame passes its input exactly.
    for k in np.linspace(-8.0e-4, 8.0e-4, 81):
      _, outs = run(initial_state(), [k], guard_ok=False)
      self.assertAlmostEqual(outs[0], k, delta=1.0e-12)

  def test_gate_open_fade_midrange_is_live_immediately(self):
    # At the fade midpoint the damping must act with the mid fade from
    # the first frames, not the straight-line alpha of a zeroed
    # abs_curv_smooth: a +2e-4 step passes 0.779x (measured).
    k = 1.35e-3  # (FADE_LO + FADE_HI) / 2
    state, outs = run(initial_state(), [k], guard_ok=False)
    self.assertAlmostEqual(outs[0], k, delta=1.0e-12)
    _, outs = run(state, [k + 2.0e-4], guard_ok=False)
    self.assertGreater((outs[0] - k) / 2.0e-4, 0.75)
    self.assertLess((outs[0] - k) / 2.0e-4, 0.80)

  def test_gate_open_in_tight_curve_pull_stays_zero(self):
    # Opening at/above FADE_HI: the seeded abs_curv_smooth keeps the PD
    # fade shut from frame one (unseeded, dev=0.40 leaked at most
    # 5.3e-6 1/m of bias over the first 0.54 s - small; the step this
    # test mainly pins is the damping's), and the command is exact.
    _, outs = run(initial_state(), np.full(300, 3.0e-3), dev=0.40, centre=-0.40)
    np.testing.assert_allclose(outs, 3.0e-3, atol=1.0e-12)

  def test_pd_bias_freeze_return_has_no_step(self):
    # Regression guard (passes with or without the gate-edge seeding):
    # with a PD bias established, a freeze cuts it, and the settle
    # expiry must not step - the bias only ramps back in over its
    # envelope. Freeze *start* is deliberately not asserted here: in
    # controlsd the frozen frame's input is clip_curvature-limited
    # against the previous shaped output, an invariant this pure
    # function cannot see.
    state, outs = run(initial_state(), np.zeros(2000), dev=0.40, centre=-0.40)
    self.assertLess(outs[-1], -5.0e-5)  # bias really established
    state, outs_f = run(state, np.linspace(0.0, 5.0e-4, 300), dev=0.40, centre=-0.40, frozen=True)
    _, outs = run(state, np.full(1500, 5.0e-4), dev=0.40, centre=-0.40)
    self.assertLess(np.max(np.abs(np.diff(np.r_[outs_f[-1], outs]))), 1.0e-6)
    self.assertLess(outs[-1], 5.0e-4 - 5.0e-5)  # and the bias does come back


def run_clip_loop(v, targets, dev=0.0, pull_ok=False, frozens=None, legacy=False, shaping=True):
  # controlsd's wiring at 100 Hz: CurvatureClip, then the shaping
  # downstream. legacy=True replays the pre-2026-12-14 wiring (the shaped
  # command fed back as the clip's previous value) as a reference for the
  # paths that must stay bit-identical; shaping=False is the classic path.
  state = initial_state()
  clip = CurvatureClip()
  desired = 0.0
  rows = []
  for i, target in enumerate(targets):
    if legacy:
      clipped, _ = clip_curvature(v, desired, target, 0.0)
    else:
      clipped, _ = clip.update(v, target, 0.0)
    desired = clipped
    if shaping:
      frozen = False if frozens is None else bool(frozens[i])
      state, desired = e2e_lateral_update(state, clipped, dev, -dev, pull_ok, frozen, DT)
    rows.append((target, clipped, desired))
  return np.array(rows)


class TestClipShapingLoop(unittest.TestCase):
  # 2026-12-14: the rate limit's previous value used to be the previous
  # shaped command, so the damping lag and the centre-pull bias (both
  # downstream) re-consumed the 10 ms jerk allowance every frame and the
  # command stuck for seconds once the limit touched (24% of the clean
  # >=60 km/h gentle-curve time that day, longest 4.1 s, while the model
  # target alone never reached the limit). CurvatureClip holds the clip's
  # own output instead. These tests close the loop the shaping-only tests
  # above cannot see; the ramp cases fail by 5-17e-4 1/m of clip gap under
  # the legacy wiring.

  def test_pull_bias_does_not_stick_the_rate_limit(self):
    # 82 km/h, an established opposing pull bias (~0.9e-4 1/m), then the
    # model target ramps at 3e-4/s - well inside the designed slew, so
    # the clip must pass it exactly, both signs.
    v = 82.0 / 3.6
    for s in (1.0, -1.0):
      targets = np.r_[np.zeros(1000), s * np.minimum(np.arange(1, 801) * DT * 3.0e-4, 1.8e-3)]
      rows = run_clip_loop(v, targets, dev=s * 0.52, pull_ok=True)
      self.assertLess(np.max(np.abs(rows[:, 0] - rows[:, 1])), 1.0e-12)
      # the pull really was established and opposing
      self.assertLess(s * rows[999, 2], -5.0e-5)

  def test_damping_lag_alone_does_not_stick_the_rate_limit(self):
    # 90 km/h, no pull: the damping lag alone used to hold the clip
    # 5.4e-4 1/m behind a 4e-4/s ramp for seconds.
    v = 90.0 / 3.6
    targets = np.minimum(np.arange(1, 801) * DT * 4.0e-4, 1.5e-3)
    rows = run_clip_loop(v, targets)
    self.assertLess(np.max(np.abs(rows[:, 0] - rows[:, 1])), 1.0e-12)

  def test_clip_still_limits_a_real_step(self):
    # The separation must not weaken the limit itself: a huge step is
    # still slew-limited frame by frame and acceleration-bounded, and
    # the shaped command stays within the clip bound plus the pull cap
    # (the range the old wiring could already reach).
    v = 82.0 / 3.6
    frame_limit = MAX_LATERAL_JERK / v ** 2 * DT
    targets = np.r_[np.zeros(1000), np.full(3000, 5.0e-2)]
    rows = run_clip_loop(v, targets, dev=0.52, pull_ok=True)
    self.assertLessEqual(np.max(np.abs(np.diff(rows[:, 1]))), frame_limit + 1.0e-12)
    self.assertLessEqual(np.max(np.abs(rows[:, 1])), MAX_LATERAL_ACCEL_NO_ROLL / v ** 2 + 1.0e-12)
    self.assertLessEqual(np.max(np.abs(rows[:, 2])), MAX_LATERAL_ACCEL_NO_ROLL / v ** 2 + PULL_PD_CAP + 1.0e-12)
    self.assertLessEqual(np.max(np.abs(np.diff(rows[:, 2]))), frame_limit + PULL_PD_CAP)

  def test_classic_path_bit_identical(self):
    # Nothing downstream (Experimental OFF / other cars): exactly the
    # old wiring.
    rng = np.random.default_rng(1)
    targets = np.cumsum(rng.normal(0.0, 2.0e-4, 5000))
    for v in (30.0 / 3.6, 90.0 / 3.6):
      new = run_clip_loop(v, targets, shaping=False)
      old = run_clip_loop(v, targets, shaping=False, legacy=True)
      np.testing.assert_array_equal(new, old)

  def test_low_speed_straight_bit_identical(self):
    # The measured good low-speed behaviour must not move: below the pull
    # band the allowance dwarfs the damping lag, so the loop is exact.
    t = np.arange(0, 60, DT)
    targets = 8.0e-4 * np.sin(2 * math.pi * 0.1 * t) + 3.0e-4 * np.sin(2 * math.pi * 0.5 * t)
    for v in (30.0 / 3.6, 40.0 / 3.6):
      np.testing.assert_array_equal(run_clip_loop(v, targets), run_clip_loop(v, targets, legacy=True))

  def test_state_tracks_while_lateral_inactive(self):
    # controlsd updates the clip every frame, lateral active or not
    # (inactive target = current curvature): engaging afterwards cannot
    # step past one frame's allowance, whatever the shaping last output.
    v = 82.0 / 3.6
    clip = CurvatureClip()
    for target in np.linspace(0.0, 1.0e-3, 500):
      clipped, _ = clip.update(v, target, 0.0)
    self.assertAlmostEqual(clipped, 1.0e-3, delta=1.0e-12)
    engaged, _ = clip.update(v, -2.0e-3, 0.0)
    self.assertLessEqual(abs(engaged - clipped), MAX_LATERAL_JERK / v ** 2 * DT + 1.0e-12)

  def test_freeze_and_return_keeps_clip_on_target(self):
    # Driver intervention cuts the pull bias downstream; the clip state
    # must stay on the raw target through freeze, settle and return.
    v = 82.0 / 3.6
    frozens = np.zeros(4000, dtype=bool)
    frozens[2000:2300] = True
    rows = run_clip_loop(v, np.full(4000, 5.0e-4), dev=0.52, pull_ok=True, frozens=frozens)
    self.assertLess(np.max(np.abs(rows[100:, 0] - rows[100:, 1])), 1.0e-12)
    frame_limit = MAX_LATERAL_JERK / v ** 2 * DT
    self.assertLessEqual(np.max(np.abs(np.diff(rows[:, 2]))), frame_limit + PULL_PD_CAP)


if __name__ == "__main__":
  unittest.main()
