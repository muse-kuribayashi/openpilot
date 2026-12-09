#!/usr/bin/env python3
import unittest

from openpilot.selfdrive.controls.lib.e2e_longitudinal_shaping import (BUILDUP_TAU_BP,
                                                                       BUILDUP_TAU_VALS,
                                                                       CLOSING_GAIN_FLOOR,
                                                                       LAUNCH_CEIL_BP,
                                                                       LAUNCH_CEIL_VALS,
                                                                       LAUNCH_MAX_V,
                                                                       LAUNCH_WINDOW_S,
                                                                       SMALL_COMMAND_MAX,
                                                                       STOP_APPROACH_FLOOR_BP,
                                                                       STOP_APPROACH_FLOOR_VALS,
                                                                       STOP_APPROACH_GAP,
                                                                       STOP_APPROACH_MAX_D_STOP,
                                                                       STOP_APPROACH_MAX_V,
                                                                       SURGE_GAP_ERROR_MAX,
                                                                       StopApproachShaper,
                                                                       FreeAccelBuildup,
                                                                       apply_closing_gain,
                                                                       apply_launch_floor,
                                                                       blend_rescue_active,
                                                                       buildup_tau,
                                                                       gap_error,
                                                                       launch_ceiling,
                                                                       launch_floor_active,
                                                                       stop_approach_floor)

try:
  from openpilot.selfdrive.controls.lib.e2e_longitudinal_shaping import BrakeOnsetShaper
except ImportError:
  BrakeOnsetShaper = None


class TestClosingGainZeroStop(unittest.TestCase):
  def test_strong_command_matches_legacy_behaviour(self):
    # pre-fix arithmetic: max(0.7 - 0.173*2.0, -0.5) = 0.354
    self.assertAlmostEqual(apply_closing_gain(0.7, 2.0), 0.354, places=12)

  def test_strong_command_floor_is_legacy(self):
    # a strong command pulled hard still floors at -0.5, as before
    self.assertEqual(apply_closing_gain(0.65, 10.0), CLOSING_GAIN_FLOOR)

  def test_small_command_zero_stops(self):
    # pre-fix this was max(0.1 - 0.173*5.0, -0.5) = -0.5: a tiny positive
    # command knocked into braking. Now it stops at coasting.
    self.assertEqual(apply_closing_gain(0.1, 5.0), 0.0)

  def test_threshold_boundary_exactly(self):
    # a_ceil == 0.2 exactly: zero-stop floor applies
    self.assertEqual(SMALL_COMMAND_MAX, 0.2)
    self.assertEqual(apply_closing_gain(0.2, 5.0), 0.0)
    # just above the threshold the legacy -0.5 floor applies again
    self.assertEqual(apply_closing_gain(0.21, 5.0), CLOSING_GAIN_FLOOR)

  def test_small_command_partial_pull_down(self):
    # above the floor the gain value passes through unchanged
    self.assertAlmostEqual(apply_closing_gain(0.2, 0.5), 0.2 - 0.173 * 0.5, places=12)

  def test_zero_closing_is_identity(self):
    self.assertAlmostEqual(apply_closing_gain(0.15, 0.0), 0.15, places=12)


class TestGapError(unittest.TestCase):
  def test_reference_point(self):
    # v_ego = 20, v_rel = 0: e = d_rel - (3.0*20 + 6) = d_rel - 66
    self.assertAlmostEqual(gap_error(66.0, 0.0, 20.0), 0.0, places=9)
    self.assertAlmostEqual(gap_error(74.0, 0.0, 20.0), 8.0, places=9)

  def test_faster_lead_increases_error(self):
    # the lead's stopping margin grows with its speed
    self.assertGreater(gap_error(66.0, 2.0, 20.0), gap_error(66.0, 0.0, 20.0))


class TestBlendRescueGate(unittest.TestCase):
  # The shipped gate is the narrowed no-lead-only form (Mo's decision
  # of 2026-12-09 21:37): the lead-present branch (opening gap with
  # e <= +8) does not ship in any form.
  def test_no_lead_always_rescues(self):
    self.assertTrue(blend_rescue_active(False, 0.0, 0.0, 20.0))
    self.assertTrue(blend_rescue_active(False, -3.0, 10.0, 5.0))
    self.assertTrue(blend_rescue_active(False, 2.0, 100.0, 30.0))

  def test_lead_present_opening_small_error_never_rescues(self):
    # the unshipped lead-present branch would have rescued here:
    # v_ego 20, lead opening at +1 m/s, e = 60 - 66 + (21^2-20^2)/5
    # = 2.2 <= +8. The narrowed gate must stay shut.
    self.assertFalse(blend_rescue_active(True, 1.0, 60.0, 20.0))
    # e = 70 - 66 + 8.2 = 12.2 > +8: shut under either form
    self.assertFalse(blend_rescue_active(True, 1.0, 70.0, 20.0))

  def test_lead_present_at_error_boundary_never_rescues(self):
    # v_rel = 0 (not closing), v_ego = 20, d_rel = 74 -> e == +8.0
    # exactly. The old gate rescued on this boundary; the narrowed
    # gate must not, and neither just past it.
    self.assertEqual(SURGE_GAP_ERROR_MAX, 8.0)
    self.assertFalse(blend_rescue_active(True, 0.0, 74.0, 20.0))
    self.assertFalse(blend_rescue_active(True, 0.0, 74.01, 20.0))

  def test_closing_never_rescues(self):
    # closing (v_rel < 0) blocks the rescue even with a tiny gap error
    self.assertFalse(blend_rescue_active(True, -0.1, 66.0, 20.0))
    self.assertFalse(blend_rescue_active(True, -3.0, 30.0, 20.0))

  def test_surge_pool_never_rescues(self):
    # lead present and e > +8 (surge pool): blocked even while opening
    self.assertFalse(blend_rescue_active(True, 1.4, 92.0, 18.47))
    self.assertFalse(blend_rescue_active(True, 0.5, 200.0, 25.0))

  def test_lead_present_never_rescues_any_combination(self):
    # sweep: with a lead present the gate is shut for every v_rel /
    # d_rel / v_ego combination - opening or closing, any gap error
    for v_rel in (-3.0, -0.1, 0.0, 0.5, 1.4, 3.0):
      for d_rel in (10.0, 30.0, 60.0, 66.0, 74.0, 92.0, 200.0):
        for v_ego in (5.0, 11.1, 20.0, 25.0):
          self.assertFalse(blend_rescue_active(True, v_rel, d_rel, v_ego))


class TestLaunchCeiling(unittest.TestCase):
  def test_breakpoints_exact(self):
    for bp, val in zip(LAUNCH_CEIL_BP, LAUNCH_CEIL_VALS):
      self.assertAlmostEqual(launch_ceiling(bp), val, places=12)

  def test_joins_e2e_ceiling_at_window_exit(self):
    # at LAUNCH_MAX_V the launch ceiling meets the e2e table value
    # (interp(3.0, [0,10,...], [0.7,0.75,...]) = 0.715) so the window
    # exit has no ceiling step
    self.assertAlmostEqual(launch_ceiling(LAUNCH_MAX_V), 0.72, places=12)
    self.assertAlmostEqual(launch_ceiling(10.0), LAUNCH_CEIL_VALS[-1], places=12)

  def test_monotone_segments(self):
    self.assertAlmostEqual(launch_ceiling(0.625), 0.825, places=12)
    self.assertAlmostEqual(launch_ceiling(1.625), 0.825, places=12)
    self.assertAlmostEqual(launch_ceiling(2.5), 0.76, places=12)


class TestLaunchFloor(unittest.TestCase):
  def test_raises_to_model_request(self):
    # stack-like command 0.25, model asks 1.1 at v=0.5: floored to the
    # launch ceiling at that speed (interp = 0.82)
    self.assertAlmostEqual(apply_launch_floor(0.25, 1.1, 0.5), 0.82, places=12)

  def test_never_exceeds_model_request(self):
    # model asks less than the ceiling: the floor follows the model
    self.assertAlmostEqual(apply_launch_floor(0.1, 0.45, 0.5), 0.45, places=12)

  def test_never_lowers_command(self):
    # command already above the model's request: untouched
    self.assertAlmostEqual(apply_launch_floor(0.9, 0.45, 0.5), 0.9, places=12)
    # braking commands are never raised above the model request either
    self.assertAlmostEqual(apply_launch_floor(-0.8, -1.2, 0.5), -0.8, places=12)

  def test_ceiling_caps_hard(self):
    # even an extreme model request is capped by the launch ceiling
    self.assertAlmostEqual(apply_launch_floor(0.0, 5.0, 0.0), 0.80, places=12)
    self.assertAlmostEqual(apply_launch_floor(0.0, 5.0, 1.25), 0.85, places=12)


class TestLaunchFloorActive(unittest.TestCase):
  def test_window_required(self):
    self.assertFalse(launch_floor_active(0.0, 1.0, False, 0.0, 0.0, 0.0))
    self.assertTrue(launch_floor_active(LAUNCH_WINDOW_S, 1.0, False, 0.0, 0.0, 0.0))

  def test_speed_bound(self):
    self.assertTrue(launch_floor_active(2.0, LAUNCH_MAX_V - 0.01, False, 0.0, 0.0, 0.0))
    self.assertFalse(launch_floor_active(2.0, LAUNCH_MAX_V, False, 0.0, 0.0, 0.0))
    self.assertFalse(launch_floor_active(2.0, 10.0, False, 0.0, 0.0, 0.0))

  def test_no_lead_always_active_in_window(self):
    self.assertTrue(launch_floor_active(2.0, 0.5, False, -5.0, -3.0, 0.0))

  def test_closing_bypass_boundary(self):
    # v_rel == -0.3 exactly: closing bypass applies (not active)
    self.assertFalse(launch_floor_active(2.0, 1.0, True, -0.3, 0.0, 10.0))
    self.assertTrue(launch_floor_active(2.0, 1.0, True, -0.29, 0.0, 10.0))

  def test_genuine_braking_bypass_boundary(self):
    # a_lead_k == -1.0 exactly: same bypass as items 3)/4) (not active)
    self.assertFalse(launch_floor_active(2.0, 1.0, True, 0.5, -1.0, 10.0))
    self.assertTrue(launch_floor_active(2.0, 1.0, True, 0.5, -0.99, 10.0))

  def test_close_lead_bypass_boundary(self):
    # d_rel == 4.0 exactly: too close (not active)
    self.assertFalse(launch_floor_active(2.0, 1.0, True, 0.5, 0.0, 4.0))
    self.assertTrue(launch_floor_active(2.0, 1.0, True, 0.5, 0.0, 4.1))


class TestStopApproachFloor(unittest.TestCase):
  def test_breakpoints_exact(self):
    for bp, val in zip(STOP_APPROACH_FLOOR_BP, STOP_APPROACH_FLOOR_VALS):
      self.assertAlmostEqual(stop_approach_floor(bp), val)

  def test_midpoint_interpolates(self):
    # d_stop = 3.5 is halfway between 2 (-0.58) and 5 (-0.50)
    self.assertAlmostEqual(stop_approach_floor(3.5), -0.54)

  def test_relaxes_monotonically_with_distance(self):
    vals = [stop_approach_floor(d) for d in STOP_APPROACH_FLOOR_BP]
    self.assertEqual(vals, sorted(vals))


def _stopped_lead(shaper, cmd, v_ego=2.0, d_rel=9.0, a_lead_k=0.0):
  """One frame closing on a stopped lead (v_rel = -v_ego)."""
  return shaper.update(cmd, v_ego, True, -v_ego, d_rel, a_lead_k, False)


class TestStopApproachGate(unittest.TestCase):
  def setUp(self):
    self.shaper = StopApproachShaper()

  def test_cap_binds_on_shallow_command(self):
    # d_rel 9.0 -> d_stop 4.5 -> floor -0.5133; v = 2.0 -> full release factor
    self.assertAlmostEqual(_stopped_lead(self.shaper, -0.2), stop_approach_floor(4.5))

  def test_deeper_command_untouched(self):
    self.assertEqual(_stopped_lead(self.shaper, -0.9), -0.9)

  def test_positive_command_untouched(self):
    self.assertEqual(_stopped_lead(self.shaper, 0.3), 0.3)

  def test_no_lead_untouched(self):
    self.assertEqual(self.shaper.update(-0.2, 2.0, False, 0.0, 9.0, 0.0, False), -0.2)

  def test_moving_lead_untouched(self):
    # v_lead = 2.0 - 1.4 = 0.6 >= 0.5: not a stopped lead
    self.assertEqual(self.shaper.update(-0.2, 2.0, True, -1.4, 9.0, 0.0, False), -0.2)

  def test_speed_ceiling_boundary(self):
    self.assertEqual(_stopped_lead(self.shaper, -0.2, v_ego=STOP_APPROACH_MAX_V + 0.01), -0.2)
    self.assertAlmostEqual(_stopped_lead(self.shaper, -0.2, v_ego=STOP_APPROACH_MAX_V),
                           stop_approach_floor(4.5))

  def test_crawl_release_ramps_to_zero(self):
    # v = 0.55 -> release factor (0.55 - 0.30) / 0.5 = 0.5; d_stop = 0 -> floor -0.68 * 0.5
    out = _stopped_lead(self.shaper, -0.1, v_ego=0.55, d_rel=STOP_APPROACH_GAP)
    self.assertAlmostEqual(out, -0.34)
    # at/below the minimum speed the stage is fully released
    self.assertEqual(_stopped_lead(self.shaper, -0.1, v_ego=0.35, d_rel=STOP_APPROACH_GAP), -0.1)

  def test_distance_bounds(self):
    far = STOP_APPROACH_GAP + STOP_APPROACH_MAX_D_STOP
    self.assertEqual(_stopped_lead(self.shaper, -0.2, d_rel=far + 0.1), -0.2)
    self.assertAlmostEqual(_stopped_lead(self.shaper, -0.2, d_rel=far), stop_approach_floor(12.0))
    # already inside the stop gap: no shaping
    self.assertEqual(_stopped_lead(self.shaper, -0.2, d_rel=STOP_APPROACH_GAP - 0.1), -0.2)


class TestStopApproachLockout(unittest.TestCase):
  def setUp(self):
    self.shaper = StopApproachShaper()

  def test_genuine_braking_locks_out_rest_of_stop(self):
    self.assertEqual(_stopped_lead(self.shaper, -1.8, a_lead_k=-1.3), -1.8)
    # the lead has stopped now, but this stop stays unshaped
    self.assertEqual(_stopped_lead(self.shaper, -0.2), -0.2)
    # standstill re-arms; the next stop is shaped again
    self.assertEqual(_stopped_lead(self.shaper, -0.2, v_ego=0.05), -0.2)
    self.assertAlmostEqual(_stopped_lead(self.shaper, -0.2), stop_approach_floor(4.5))

  def test_strong_command_locks_out(self):
    self.assertEqual(_stopped_lead(self.shaper, -1.6), -1.6)
    self.assertEqual(_stopped_lead(self.shaper, -0.2), -0.2)

  def test_fcw_locks_out(self):
    self.assertEqual(self.shaper.update(-0.2, 2.0, True, -2.0, 9.0, 0.0, True), -0.2)
    self.assertEqual(_stopped_lead(self.shaper, -0.2), -0.2)

  def test_lead_departure_rearms(self):
    self.assertEqual(_stopped_lead(self.shaper, -1.8, a_lead_k=-1.3), -1.8)
    # lead pulls away (v_lead = 2.0 - 0.5 = 1.5 > 1.0): re-arm
    self.assertEqual(self.shaper.update(0.1, 2.0, True, -0.5, 9.0, 0.0, False), 0.1)
    self.assertAlmostEqual(_stopped_lead(self.shaper, -0.2), stop_approach_floor(4.5))

  def test_reset_clears_lockout(self):
    self.assertEqual(_stopped_lead(self.shaper, -1.8, a_lead_k=-1.3), -1.8)
    self.shaper.reset()
    self.assertAlmostEqual(_stopped_lead(self.shaper, -0.2), stop_approach_floor(4.5))


class TestStopApproachSmoothness(unittest.TestCase):
  def test_drel_jitter_bounded_output_steps(self):
    import math
    shaper = StopApproachShaper()
    prev = None
    max_step = 0.0
    for i in range(200):
      d_rel = 5.5 + 0.3 * math.sin(2 * math.pi * i / 20.0)  # +-0.3 m at 1 Hz, 20 Hz frames
      out = shaper.update(-0.25, 2.0, True, -2.0, d_rel, 0.0, False)
      if prev is not None:
        max_step = max(max_step, abs(out - prev))
      prev = out
    self.assertLess(max_step, 0.02)


@unittest.skipUnless(BrakeOnsetShaper is not None, "brake-onset stage not in this tree yet")
class TestStopApproachComposition(unittest.TestCase):
  def _chain(self, onset, stopper, cmd, v_ego, v_rel, d_rel, a_lead_k):
    mid = onset.update(cmd, 0.05, True, a_lead_k, False)
    return stopper.update(mid, v_ego, True, v_rel, d_rel, a_lead_k, False)

  def test_terminal_profile_takes_precedence_over_onset_coast(self):
    onset, stopper = BrakeOnsetShaper(), StopApproachShaper()
    # gentle onset at crawl speed toward a stopped lead: the onset
    # shaper floors at its -0.25 coast, the stop-approach cap then
    # firms the command to Mo's terminal plateau
    self._chain(onset, stopper, 0.1, 2.0, -2.0, 9.0, 0.0)
    out = self._chain(onset, stopper, -0.35, 2.0, -2.0, 9.0, 0.0)
    self.assertAlmostEqual(out, stop_approach_floor(4.5))

  def test_genuine_braking_bit_identical_through_both(self):
    onset, stopper = BrakeOnsetShaper(), StopApproachShaper()
    self.assertEqual(self._chain(onset, stopper, -0.2, 8.0, -8.0, 30.0, -0.2), -0.2)
    self.assertEqual(self._chain(onset, stopper, -1.8, 8.0, -8.0, 30.0, -1.6), -1.8)
    # the crawl after the event stays unshaped by both stages
    self.assertEqual(self._chain(onset, stopper, -0.25, 2.0, -2.0, 9.0, 0.0), -0.25)

class TestBuildupTau(unittest.TestCase):
  def test_table_values(self):
    # the shipped table: Mo's fitted band taus (0.55 / 0.95 / 1.475) x 0.8
    self.assertEqual(BUILDUP_TAU_BP, [3.0, 8.5, 14.0, 20.0])
    self.assertEqual(BUILDUP_TAU_VALS, [0.45, 0.75, 1.15, 1.15])

  def test_breakpoints_exact(self):
    for bp, val in zip(BUILDUP_TAU_BP, BUILDUP_TAU_VALS):
      self.assertAlmostEqual(buildup_tau(bp), val, places=12)

  def test_endpoints_hold(self):
    # below the first and above the last breakpoint the end values hold
    self.assertAlmostEqual(buildup_tau(0.0), BUILDUP_TAU_VALS[0], places=12)
    self.assertAlmostEqual(buildup_tau(40.0), BUILDUP_TAU_VALS[-1], places=12)

  def test_monotone_nondecreasing(self):
    import numpy as np
    taus = [buildup_tau(v) for v in np.arange(0.0, 40.01, 0.25)]
    for a, b in zip(taus, taus[1:]):
      self.assertLessEqual(a, b + 1e-12)


class TestFreeAccelBuildup(unittest.TestCase):
  DT = 0.05

  def _step_response(self, v_ego, a_cmd=1.0, seconds=8.0):
    shaper = FreeAccelBuildup()
    out = []
    for _ in range(int(seconds / self.DT)):
      out.append(shaper.update(a_cmd, v_ego, self.DT))
    return out

  def test_step_response_t50_t90_match_tau_table(self):
    # one-pole step response: t50 = tau * ln 2, t90 = tau * ln 10,
    # within one frame (dt) of the analytic values at each table speed
    import math
    for v_ego, tau in zip(BUILDUP_TAU_BP, BUILDUP_TAU_VALS):
      out = self._step_response(v_ego)
      t50 = next(i * self.DT for i, x in enumerate(out) if x >= 0.5)
      t90 = next(i * self.DT for i, x in enumerate(out) if x >= 0.9)
      self.assertAlmostEqual(t50, tau * math.log(2), delta=self.DT)
      self.assertAlmostEqual(t90, tau * math.log(10), delta=self.DT)

  def test_instant_release_on_downward_step(self):
    shaper = FreeAccelBuildup()
    for _ in range(40):
      shaper.update(1.0, 10.0, self.DT)
    # any downward move passes instantly, to coasting and into braking
    self.assertEqual(shaper.update(0.3, 10.0, self.DT), 0.3)
    self.assertEqual(shaper.update(-0.5, 10.0, self.DT), -0.5)

  def test_output_never_exceeds_command_while_rising(self):
    import numpy as np
    rng = np.random.default_rng(20261209)
    shaper = FreeAccelBuildup()
    cmd = 0.0
    for _ in range(2000):
      cmd = max(0.0, cmd + rng.normal(0.0, 0.05))
      v_ego = float(rng.uniform(2.0, 30.0))
      out = shaper.update(cmd, v_ego, self.DT)
      self.assertLessEqual(out, cmd + 1e-12)

  def test_track_is_identity_and_sets_state(self):
    shaper = FreeAccelBuildup()
    for _ in range(40):
      shaper.update(1.0, 10.0, self.DT)
    self.assertEqual(shaper.track(0.42), 0.42)
    self.assertEqual(shaper.x, 0.42)
    self.assertEqual(shaper.track(-0.3), -0.3)
    self.assertEqual(shaper.x, -0.3)

  def test_track_then_engage_has_no_discontinuity(self):
    # gate closed while the command rises (state tracks), then the gate
    # opens mid-rise: the first engaged output must be within one lag
    # step of the tracked command - no jump up or down
    import math
    shaper = FreeAccelBuildup()
    shaper.track(0.60)
    out = shaper.update(0.65, 8.5, self.DT)
    step = (0.65 - 0.60) * (1.0 - math.exp(-self.DT / buildup_tau(8.5)))
    self.assertAlmostEqual(out, 0.60 + step, places=12)
    self.assertGreater(out, 0.60)
    self.assertLess(out, 0.65)

  def test_equal_command_is_fixed_point(self):
    shaper = FreeAccelBuildup()
    shaper.track(0.5)
    self.assertEqual(shaper.update(0.5, 14.0, self.DT), 0.5)


if __name__ == "__main__":
  unittest.main()
