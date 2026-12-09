#!/usr/bin/env python3
import unittest

from openpilot.selfdrive.controls.lib.e2e_longitudinal_shaping import (CLOSING_GAIN_FLOOR,
                                                                       SMALL_COMMAND_MAX,
                                                                       SURGE_GAP_ERROR_MAX,
                                                                       apply_closing_gain,
                                                                       blend_rescue_active,
                                                                       gap_error)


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


if __name__ == "__main__":
  unittest.main()
