#!/usr/bin/env python3
import math
import unittest

import numpy as np

from openpilot.selfdrive.controls.lib.e2e_longitudinal_shaping import (LEAD_RESCUE_ACCEL_CAP,
                                                                       RESCUE_ENTER_TIME,
                                                                       BlendRescueGate,
                                                                       BUILDUP_TAU_BP,
                                                                       BUILDUP_TAU_VALS,
                                                                       CLOSING_GAIN_FLOOR,
                                                                       CONGESTION_DEADBAND_LEAK,
                                                                       CONGESTION_DEADBAND_W,
                                                                       CONGESTION_ENABLE_DWELL,
                                                                       CONGESTION_FREEZE_A_LEAD_K,
                                                                       CONGESTION_FREEZE_RELEASE_A_LEAD_K,
                                                                       CONGESTION_FREEZE_RELEASE_DWELL,
                                                                       LAUNCH_CEIL_BP,
                                                                       LAUNCH_CEIL_VALS,
                                                                       LAUNCH_MAX_V,
                                                                       LAUNCH_WINDOW_S,
                                                                       LEAD_RESCUE_BUILDUP_TAU_SCALE,
                                                                       ONSET_JERK_DOWN,
                                                                       ONSET_PLATEAU_LEVEL,
                                                                       ONSET_RELEASE_JERK,
                                                                       ONSET_TRAJ_CONFIRM,
                                                                       SMALL_COMMAND_MAX,
                                                                       STOP_APPROACH_FLOOR_BP,
                                                                       STOP_APPROACH_FLOOR_VALS,
                                                                       STOP_APPROACH_GAP,
                                                                       STOP_APPROACH_MAX_D_STOP,
                                                                       STOP_APPROACH_MAX_V,
                                                                       SURGE_GAP_ERROR_MAX,
                                                                       StopApproachShaper,
                                                                       CongestionSyncShaping,
                                                                       FreeAccelBuildup,
                                                                       apply_closing_gain,
                                                                       apply_launch_floor,
                                                                       buildup_tau,
                                                                       gap_error,
                                                                       blend_rescue_active,
                                                                       launch_ceiling,
                                                                       launch_floor_active,
                                                                       stop_approach_floor,
                                                                       A_CRUISE_MAX_VALS_E2E_CLEAR,
                                                                       LeadVRelEvidence,
                                                                       VREL_EVIDENCE_TAU,
                                                                       e2e_clear_road)

try:
  from openpilot.selfdrive.controls.lib.e2e_longitudinal_shaping import BrakeOnsetShaper
except ImportError:
  BrakeOnsetShaper = None

DT = 0.05  # planner cycle [s]


def feed(shaping, cmds, **kw):
  args = dict(lead_status=True, v_ego=5.0, d_rel=15.0, a_lead_k=0.0, should_stop=False)
  args.update(kw)
  return [shaping.update(c, DT, args['lead_status'], args['v_ego'], args['d_rel'],
                         args['a_lead_k'], args['should_stop']) for c in cmds]


def activated(cmd=0.0, **kw):
  s = CongestionSyncShaping()
  feed(s, [cmd] * 20, **kw)
  assert s.active
  return s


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


DT = 0.05  # planner cycle [s]


def step(gate, n, lead=True, v_rel=0.0, d_rel=60.0, v_ego=20.0, a_lead_k=0.0):
  """Step the gate n cycles with constant inputs; return the outputs."""
  return [gate.update(lead, v_rel, d_rel, v_ego, a_lead_k, DT) for _ in range(n)]


def open_gate(test, gate):
  """Drive a fresh gate open with sustained departing evidence."""
  out = step(gate, 9, v_rel=0.8)
  test.assertTrue(all(not o for o in out))  # 0.45 s: not yet
  test.assertTrue(gate.update(True, 0.8, 60.0, 20.0, 0.0, DT))  # 0.50 s: opens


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

  def test_surge_definition_constant(self):
    # the VERIFICATION surge-pool definition is retained for the
    # offline harness even though the gate no longer conditions on it
    self.assertEqual(SURGE_GAP_ERROR_MAX, 8.0)


class TestBlendRescueGateNoLead(unittest.TestCase):
  def test_no_lead_always_rescues(self):
    g = BlendRescueGate()
    self.assertTrue(g.update(False, 0.0, 0.0, 20.0, 0.0, DT))
    self.assertTrue(g.update(False, -3.0, 10.0, 5.0, -2.0, DT))
    self.assertTrue(g.update(False, 2.0, 100.0, 30.0, 0.0, DT))


class TestBlendRescueActiveHelper(unittest.TestCase):
  """blend_rescue_active(): the read-only report of whether the
  rescue is in effect. Regression tests for the b3c02a13b incident
  (the planner imported this name after the stateless original was
  retired by the gate refactor, and the tree reached the car
  unimportable)."""

  def test_no_lead_is_active_regardless_of_gate_state(self):
    g = BlendRescueGate()
    self.assertTrue(blend_rescue_active(g, False))
    # Even mid-cooldown after a safety exit, no lead rescues at once.
    for _ in range(int(RESCUE_ENTER_TIME / DT) + 1):
      g.update(True, 1.0, 40.0, 20.0, 0.0, DT)
    g.update(True, 0.0, 40.0, 20.0, -2.0, DT)  # safety exit -> cooldown
    self.assertTrue(blend_rescue_active(g, False))

  def test_lead_present_follows_the_latch(self):
    g = BlendRescueGate()
    self.assertFalse(blend_rescue_active(g, True))
    # Sustained departing evidence latches the gate on.
    for _ in range(int(RESCUE_ENTER_TIME / DT) + 1):
      g.update(True, 1.0, 40.0, 20.0, 0.0, DT)
    self.assertTrue(g.active)
    self.assertTrue(blend_rescue_active(g, True))
    # A genuine-braking frame exits at once, and the helper follows.
    g.update(True, 0.0, 40.0, 20.0, -2.0, DT)
    self.assertFalse(blend_rescue_active(g, True))

  def test_helper_never_advances_the_state_machine(self):
    g = BlendRescueGate()
    for _ in range(100):
      self.assertFalse(blend_rescue_active(g, True))
    # Entry evidence must still start from zero afterwards.
    self.assertFalse(g.update(True, 1.0, 40.0, 20.0, 0.0, DT))


class TestBlendRescueGateEntry(unittest.TestCase):
  def test_closing_never_rescues(self):
    g = BlendRescueGate()
    self.assertTrue(all(not o for o in step(g, 200, v_rel=-0.5)))
    self.assertTrue(all(not o for o in step(g, 200, v_rel=-3.0)))

  def test_opening_below_depart_threshold_never_rescues(self):
    # v_rel in the hysteresis band (0, +0.5) is not entry evidence
    # inside the far-lead gap, however long it lasts (2026-12-10:
    # beyond 3.5 s the far branch enters at once, see
    # TestBlendRescueGateFarLead)
    g = BlendRescueGate()
    self.assertTrue(all(not o for o in step(g, 200, v_rel=0.49, d_rel=60.0)))

  def test_departing_opens_after_enter_time(self):
    open_gate(self, BlendRescueGate())
    self.assertEqual(RESCUE_ENTER_TIME, 0.5)

  def test_departing_at_surge_pool_error_opens(self):
    # tonight's pullaway geometry (e ~= +40) must open now: the old
    # stateless draft's e <= +8 condition excluded exactly this. The
    # >= 0.6 protection for the surge pool is the adoption cap, not
    # the gate (see TestLeadRescueCap).
    g = BlendRescueGate()
    out = step(g, 10, v_rel=1.4, d_rel=92.0, v_ego=18.47)
    self.assertTrue(out[-1])

  def test_braking_lead_blocks_entry(self):
    # a lead that is braking (even while still faster) is not a
    # departing lead: no entry while a_lead_k < -0.5
    g = BlendRescueGate()
    self.assertTrue(all(not o for o in step(g, 200, v_rel=1.0, a_lead_k=-0.8)))
    # boundary: a_lead_k == -0.5 exactly does count as evidence
    g2 = BlendRescueGate()
    out = step(g2, 10, v_rel=1.0, a_lead_k=-0.5)
    self.assertTrue(out[-1])

  def test_interrupted_evidence_restarts(self):
    # one closing frame wipes the accumulated evidence (no partial
    # credit across a closing frame)
    g = BlendRescueGate()
    step(g, 8, v_rel=0.8)                       # 0.40 s of evidence
    g.update(True, -0.2, 60.0, 20.0, 0.0, DT)   # closing frame
    out = step(g, 9, v_rel=0.8)                 # 0.45 s more: not enough
    self.assertTrue(all(not o for o in out))
    self.assertTrue(g.update(True, 0.8, 60.0, 20.0, 0.0, DT))


class TestBlendRescueGateExit(unittest.TestCase):
  def test_hysteresis_band_holds_state(self):
    # once open, v_rel inside the band (0, +0.5) never closes the gate
    g = BlendRescueGate()
    open_gate(self, g)
    self.assertTrue(all(step(g, 100, v_rel=0.2)))

  def test_exit_needs_sustained_closing_and_dwell(self):
    g = BlendRescueGate()
    open_gate(self, g)
    # closing evidence for 0.35 s (< exit time): still open
    self.assertTrue(all(step(g, 7, v_rel=-0.2)))
    # opening again clears the exit evidence
    self.assertTrue(all(step(g, 5, v_rel=0.3)))
    # now sustained closing: the dwell (1.5 s since entry, ~0.6 s of it
    # already spent) gates the exit, so it must still be open at
    # +0.8 s of closing and closed by +1.0 s
    out = step(g, 16, v_rel=-0.2)   # 0.8 s
    self.assertTrue(out[-1])
    out = step(g, 4, v_rel=-0.2)    # 1.0 s total
    self.assertFalse(out[-1])

  def test_dwell_blocks_early_exit(self):
    # closing from the first active frame: exit_t is satisfied at
    # 0.4 s but the 1.5 s dwell holds the gate until then
    g = BlendRescueGate()
    open_gate(self, g)
    out = step(g, 28, v_rel=-0.2)   # 1.4 s of closing
    self.assertTrue(all(out))
    out = step(g, 4, v_rel=-0.2)    # crosses 1.5 s dwell
    self.assertFalse(out[-1])

  def test_safety_exit_on_lead_braking_ignores_dwell(self):
    g = BlendRescueGate()
    open_gate(self, g)
    self.assertFalse(g.update(True, 0.8, 60.0, 20.0, -1.5, DT))

  def test_safety_exit_on_hard_closing_ignores_dwell(self):
    g = BlendRescueGate()
    open_gate(self, g)
    self.assertFalse(g.update(True, -1.5, 60.0, 20.0, 0.0, DT))

  def test_cooldown_blocks_reentry(self):
    g = BlendRescueGate()
    open_gate(self, g)
    g.update(True, 0.8, 60.0, 20.0, -1.5, DT)  # safety exit -> cooldown
    # departing evidence during the 1.0 s cooldown does not reopen
    self.assertTrue(all(not o for o in step(g, 18, v_rel=0.8)))  # 0.9 s
    # after the cooldown, a fresh 0.5 s of evidence is required
    out = step(g, 11, v_rel=0.8)   # cooldown ends + 0.45 s evidence
    self.assertTrue(all(not o for o in out))
    self.assertTrue(g.update(True, 0.8, 60.0, 20.0, 0.0, DT))


class TestBlendRescueGateFlicker(unittest.TestCase):
  def test_short_absence_freezes_state(self):
    g = BlendRescueGate()
    open_gate(self, g)
    # 0.4 s of lead absence: no-lead rescue covers the frames and the
    # latched state survives, so the returning lead is still rescued
    self.assertTrue(all(step(g, 8, lead=False)))
    self.assertTrue(g.update(True, 0.2, 60.0, 20.0, 0.0, DT))

  def test_long_absence_resets_state(self):
    g = BlendRescueGate()
    open_gate(self, g)
    # 0.6 s of absence: still rescued (no-lead branch) but the lead
    # state is reset - a returning lead must re-prove departing
    self.assertTrue(all(step(g, 12, lead=False)))
    self.assertFalse(g.update(True, 0.8, 60.0, 20.0, 0.0, DT))
    out = step(g, 9, v_rel=0.8)
    self.assertTrue(out[-1])

  def test_reset_clears_state(self):
    g = BlendRescueGate()
    open_gate(self, g)
    g.reset()
    out = step(g, 9, v_rel=0.8)
    self.assertTrue(all(not o for o in out))



class TestBlendRescueGateFarLead(unittest.TestCase):
  def test_far_lead_enters_at_once(self):
    # 100 m at 20 m/s = 5.0 s gap, lead not closing: no sustained
    # evidence needed (flicker bursts could never accumulate it)
    g = BlendRescueGate()
    self.assertTrue(g.update(True, 0.2, 100.0, 20.0, 0.0, DT))

  def test_far_closing_or_braking_never_enters(self):
    g = BlendRescueGate()
    self.assertFalse(g.update(True, -0.6, 100.0, 20.0, 0.0, DT))
    self.assertFalse(g.update(True, 0.2, 100.0, 20.0, -0.8, DT))

  def test_far_branch_speed_separated_from_congestion(self):
    g = BlendRescueGate()
    self.assertFalse(g.update(True, 0.2, 35.0, 7.0, 0.0, DT))

  def test_far_hold_and_safety_exits(self):
    g = BlendRescueGate()
    self.assertTrue(g.update(True, 0.2, 100.0, 20.0, 0.0, DT))
    # v_rel noise at/below 0 does not exit while the gap stays far
    self.assertTrue(all(step(g, 100, v_rel=-0.2, d_rel=100.0, v_ego=20.0)))
    # genuine braking still exits immediately
    self.assertFalse(g.update(True, 0.2, 100.0, 20.0, -1.5, DT))
    g2 = BlendRescueGate()
    self.assertTrue(g2.update(True, 0.2, 100.0, 20.0, 0.0, DT))
    # far vRel noise spike does not exit; real hard closing does
    self.assertTrue(g2.update(True, -1.5, 100.0, 20.0, 0.0, DT))
    self.assertFalse(g2.update(True, -2.6, 100.0, 20.0, 0.0, DT))


class TestLeadRescueCap(unittest.TestCase):
  def test_cap_below_surge_threshold(self):
    # the adoption cap is what makes a >= 0.6 command through the
    # lead-present rescue structurally impossible
    self.assertEqual(LEAD_RESCUE_ACCEL_CAP, 0.55)
    self.assertLess(LEAD_RESCUE_ACCEL_CAP, 0.6)


class TestLeadVRelEvidence(unittest.TestCase):
  def test_far_spike_is_damped_and_sustained_closing_arrives(self):
    f = LeadVRelEvidence()
    # new far lead starts from neutral: a -2.2 one-frame spike (route 6b
    # 20:43:49 shape) moves the evidence only one filter step
    x = f.update(True, -2.2, 94.0, 21.4, 0.0, DT)
    self.assertAlmostEqual(x, -2.2 * (1 - math.exp(-DT / VREL_EVIDENCE_TAU)), places=12)
    self.assertGreater(x, -0.3)
    # sustained real closing reaches the raw level within ~2 s
    for _ in range(40):
      x = f.update(True, -2.2, 94.0, 21.4, 0.0, DT)
    self.assertLess(x, -2.15)

  def test_close_slow_and_braking_snap_to_raw(self):
    f = LeadVRelEvidence()
    f.update(True, 0.5, 90.0, 20.0, 0.0, DT)
    self.assertEqual(f.update(True, -3.0, 40.0, 20.0, 0.0, DT), -3.0)    # gap 2.0 s
    self.assertEqual(f.update(True, -2.0, 30.0, 6.0, 0.0, DT), -2.0)     # congestion speed
    self.assertEqual(f.update(True, -3.5, 90.0, 20.0, -0.4, DT), -3.5)   # braking shoulder
    self.assertEqual(f.update(True, -3.5, 90.0, 20.0, -1.2, DT), -3.5)   # genuine braking

  def test_no_lead_and_reset_clear_state(self):
    f = LeadVRelEvidence()
    for _ in range(20):
      f.update(True, -2.0, 90.0, 20.0, 0.0, DT)
    self.assertEqual(f.update(False, 0.0, 0.0, 20.0, 0.0, DT), 0.0)
    # next far lead is a new vehicle: evidence restarts from neutral
    self.assertGreater(f.update(True, -2.0, 90.0, 20.0, 0.0, DT), -0.3)
    f.reset()
    self.assertGreater(f.update(True, -2.0, 90.0, 20.0, 0.0, DT), -0.3)


class TestClearRoad(unittest.TestCase):
  def test_clear_only_no_lead_or_far_non_closing_rescue(self):
    self.assertTrue(e2e_clear_road(False, False, 0.0, 25.0, 0.0, 0.0))
    self.assertTrue(e2e_clear_road(True, True, 100.0, 25.0, -0.2, 0.0))    # 4.0 s, not closing
    self.assertFalse(e2e_clear_road(True, True, 100.0, 25.0, -0.6, 0.0))   # closing approach
    self.assertFalse(e2e_clear_road(True, True, 75.0, 25.0, 0.5, 0.0))     # 3.0 s following
    self.assertFalse(e2e_clear_road(True, False, 100.0, 25.0, 0.5, 0.0))   # not rescued
    self.assertFalse(e2e_clear_road(True, True, 100.0, 25.0, 0.5, -1.0))   # genuine braking

  def test_clear_table_is_one_small_step_and_below_rescue_cap(self):
    base = [0.7, 0.75, 0.45, 0.30, 0.25, 0.20]
    self.assertEqual(A_CRUISE_MAX_VALS_E2E_CLEAR[:2], base[:2])  # low speed untouched
    for clear, b in zip(A_CRUISE_MAX_VALS_E2E_CLEAR, base):
      self.assertGreaterEqual(clear, b)
      self.assertLessEqual(clear - b, 0.05 + 1e-12)
    self.assertLess(max(A_CRUISE_MAX_VALS_E2E_CLEAR[2:]), LEAD_RESCUE_ACCEL_CAP)


if __name__ == "__main__":
  unittest.main()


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

  def test_lead_rescue_tau_scale_is_point_six(self):
    # 2026-12-11 measured hesitation fix: lead-present rescue only
    self.assertEqual(LEAD_RESCUE_BUILDUP_TAU_SCALE, 0.6)

  def test_scaled_step_response_matches_scaled_tau(self):
    import math
    for v_ego, tau in zip(BUILDUP_TAU_BP, BUILDUP_TAU_VALS):
      shaper = FreeAccelBuildup()
      out = [shaper.update(1.0, v_ego, self.DT, tau_scale=LEAD_RESCUE_BUILDUP_TAU_SCALE)
             for _ in range(int(8.0 / self.DT))]
      t50 = next(i * self.DT for i, x in enumerate(out) if x >= 0.5)
      t90 = next(i * self.DT for i, x in enumerate(out) if x >= 0.9)
      self.assertAlmostEqual(t50, tau * 0.6 * math.log(2), delta=self.DT)
      self.assertAlmostEqual(t90, tau * 0.6 * math.log(10), delta=self.DT)
      # never above the command, monotone rise
      self.assertLessEqual(max(out), 1.0)
      for a, b in zip(out, out[1:]):
        self.assertLessEqual(a, b + 1e-12)

  def test_default_scale_is_bit_identical_to_explicit_one(self):
    # tau_scale=1.0 (the no-lead arm) is the unscaled profile, bit for bit;
    # shared state carried from a rescue rise is a separate, measured effect
    a, b = FreeAccelBuildup(), FreeAccelBuildup()
    for i in range(400):
      cmd = 0.6 if i % 97 < 60 else -0.2
      v = 2.0 + (i % 29)
      self.assertEqual(a.update(cmd, v, self.DT), b.update(cmd, v, self.DT, tau_scale=1.0))

  def test_scaled_downward_move_still_instant(self):
    shaper = FreeAccelBuildup()
    for _ in range(40):
      shaper.update(1.0, 14.0, self.DT, tau_scale=LEAD_RESCUE_BUILDUP_TAU_SCALE)
    self.assertEqual(shaper.update(0.1, 14.0, self.DT, tau_scale=LEAD_RESCUE_BUILDUP_TAU_SCALE), 0.1)
    self.assertEqual(shaper.update(-1.5, 14.0, self.DT, tau_scale=LEAD_RESCUE_BUILDUP_TAU_SCALE), -1.5)

  def test_planner_wiring_scaled_tau_requires_lead_status(self):
    # Wiring, not just the class (2026-12-11 crew review): the planner
    # must derive lead_rescue from lead_one.status AND gate the scaled
    # tau on both, so no no-lead frame can ever get the rescue tau.
    import ast
    from pathlib import Path
    src = (Path(__file__).parents[1] / "lib" / "longitudinal_planner.py").read_text()
    assigns = {}
    for node in ast.walk(ast.parse(src)):
      if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
        assigns.setdefault(node.targets[0].id, []).append(ast.unparse(node.value))
    self.assertIn("bool(lead_one.status)", assigns["lead_rescue"])
    self.assertEqual(assigns["tau_scale"],
                     ["LEAD_RESCUE_BUILDUP_TAU_SCALE if lead_rescue and lead_one.status else 1.0"])


class TestCongestionGate(unittest.TestCase):
  def test_no_lead_never_activates(self):
    s = CongestionSyncShaping()
    out = feed(s, [0.3] * 40, lead_status=False)
    self.assertFalse(s.active)
    self.assertEqual(out, [0.3] * 40)

  def test_speed_boundary(self):
    s = CongestionSyncShaping()
    feed(s, [0.0] * 20, v_ego=8.0)
    self.assertTrue(s.active)  # 8.0 m/s exactly is inside the regime
    s = CongestionSyncShaping()
    feed(s, [0.0] * 20, v_ego=8.01)
    self.assertFalse(s.active)

  def test_drel_boundary(self):
    # at v_ego = 8.0 the gap time at 32 m is 4.0 s, so dRel is the
    # binding condition on this boundary
    s = CongestionSyncShaping()
    feed(s, [0.0] * 20, v_ego=8.0, d_rel=32.0)
    self.assertTrue(s.active)  # 32 m exactly is inside
    s = CongestionSyncShaping()
    feed(s, [0.0] * 20, v_ego=8.0, d_rel=32.01)
    self.assertFalse(s.active)

  def test_gap_time_boundary(self):
    # gap time = dRel / max(v_ego, 1.0) must be < 4.5 s
    s = CongestionSyncShaping()
    feed(s, [0.0] * 20, v_ego=2.0, d_rel=9.0)  # exactly 4.5 s: outside
    self.assertFalse(s.active)
    s = CongestionSyncShaping()
    feed(s, [0.0] * 20, v_ego=2.0, d_rel=8.9)  # 4.45 s: inside
    self.assertTrue(s.active)
    s = CongestionSyncShaping()
    feed(s, [0.0] * 20, v_ego=0.5, d_rel=4.4)  # denominator floored at 1.0: 4.4 s
    self.assertTrue(s.active)

  def test_dwell_boundary(self):
    s = CongestionSyncShaping()
    feed(s, [0.0] * 9)  # 0.45 s of dwell: not yet
    self.assertFalse(s.active)
    feed(s, [0.0] * 1)  # 0.50 s: activates
    self.assertTrue(s.active)
    self.assertEqual(CONGESTION_ENABLE_DWELL, 0.5)

  def test_dwell_resets_when_gate_breaks(self):
    s = CongestionSyncShaping()
    feed(s, [0.0] * 9)
    feed(s, [0.0] * 1, lead_status=False)  # one broken frame restarts the dwell
    feed(s, [0.0] * 9)
    self.assertFalse(s.active)
    feed(s, [0.0] * 1)
    self.assertTrue(s.active)

  def test_release_is_immediate_and_stateless(self):
    s = activated()
    out = feed(s, [-1.0], lead_status=False)
    self.assertEqual(out, [-1.0])
    self.assertFalse(s.active)
    # re-entry needs the full dwell again
    feed(s, [0.0] * 9)
    self.assertFalse(s.active)


class TestCongestionCorridor(unittest.TestCase):
  def test_activation_is_bumpless(self):
    s = CongestionSyncShaping()
    out = feed(s, [0.4] * 10)
    self.assertEqual(out, [0.4] * 10)  # incl. the activation frame itself
    self.assertTrue(s.active)

  def test_constant_command_is_identity(self):
    s = activated(cmd=-0.3)
    out = feed(s, [-0.3] * 100)
    self.assertEqual(out, [-0.3] * 100)

  def test_step_response_offset(self):
    # a genuine -1.5 step: first shaped frame is the command pulled
    # back by exactly w*(1-leak) = 0.1125, the design's synthetic value
    s = activated(cmd=0.0)
    out = feed(s, [-1.5])
    self.assertAlmostEqual(out[0], -1.5 + CONGESTION_DEADBAND_W * (1 - CONGESTION_DEADBAND_LEAK), places=9)
    # and it converges to the command as the trend catches up
    # (tau = 3 s lag: after 20 s the residual offset is ~1.5e-3)
    out = feed(s, [-1.5] * 400)
    self.assertAlmostEqual(out[-1], -1.5, delta=0.002)

  def test_output_never_overshoots_command(self):
    # invariant: |out - cmd| <= w*(1-leak) on every active frame
    rng = np.random.default_rng(7)
    s = activated(cmd=0.0)
    cmds = np.clip(np.cumsum(rng.normal(0, 0.3, 4000)), -2.5, 1.5)
    bound = CONGESTION_DEADBAND_W * (1 - CONGESTION_DEADBAND_LEAK)
    for c in cmds:
      out = s.update(float(c), DT, True, 5.0, 15.0, 0.0, False)
      self.assertLessEqual(abs(out - float(c)), bound + 1e-12)

  def test_mid_band_sine_is_attenuated(self):
    # 0.13 Hz (7.7 s period, the middle of the wobble band), small
    # amplitude: the design fit expects the corridor to cut this band
    # to roughly half or less
    s = activated(cmd=0.0)
    t = np.arange(0, 90, DT)
    cmds = 0.1 * np.sin(2 * np.pi * 0.13 * t)
    outs = np.array(feed(s, cmds.tolist()))
    tail = t > 60
    ratio = np.sqrt(np.mean(outs[tail] ** 2) / np.mean(cmds[tail] ** 2))
    self.assertLess(ratio, 0.6)

  def test_trend_sine_is_preserved(self):
    # 0.045 Hz (22 s period, the traffic-flow trend band): most of
    # the command must survive (design fit: trend gain ~0.70)
    s = activated(cmd=0.0)
    t = np.arange(0, 180, DT)
    cmds = 0.3 * np.sin(2 * np.pi * 0.045 * t)
    outs = np.array(feed(s, cmds.tolist()))
    tail = t > 120
    ratio = np.sqrt(np.mean(outs[tail] ** 2) / np.mean(cmds[tail] ** 2))
    self.assertGreater(ratio, 0.6)
    self.assertLess(ratio, 0.95)


class TestCongestionExemptions(unittest.TestCase):
  def test_genuine_braking_bypasses_and_reanchors(self):
    s = activated(cmd=-0.2)
    out = s.update(-2.0, DT, True, 5.0, 15.0, -1.5, False)
    self.assertEqual(out, -2.0)  # bit-exact bypass
    # trend re-anchored at the braking command: holding it is identity
    out = feed(s, [-2.0] * 5, a_lead_k=-1.5)
    self.assertEqual(out, [-2.0] * 5)
    # and after the lead recovers, deviation is measured from -2.0:
    # the recovery frame itself still passes through (freeze release
    # dwell), exactly the command
    out = s.update(-1.0, DT, True, 5.0, 15.0, 0.0, False)
    self.assertEqual(out, -1.0)
    self.assertGreater(out, -2.0)
    self.assertLessEqual(abs(out - (-1.0)), CONGESTION_DEADBAND_W + 1e-9)

  def test_genuine_braking_boundary(self):
    # aLeadK == -1.0 exactly is genuine braking (same as shapings 2/3)
    s = activated(cmd=0.0)
    out = s.update(-1.8, DT, True, 5.0, 15.0, -1.0, False)
    self.assertEqual(out, -1.8)

  def test_should_stop_freezes_out(self):
    s = activated(cmd=-0.2)
    out = s.update(-1.0, DT, True, 5.0, 15.0, 0.0, True)
    self.assertEqual(out, -1.0)  # stop logic owns the command
    self.assertFalse(s.active)   # state frozen out, dwell restarts after

  def test_reset_clears_state(self):
    s = activated(cmd=0.1)
    s.reset()
    self.assertFalse(s.active)
    out = feed(s, [0.1] * 9)
    self.assertFalse(s.active)
    self.assertEqual(out, [0.1] * 9)


class TestCongestionFreeze(unittest.TestCase):
  """The braking freeze (CONGESTION-DESIGN.md section 10 redesign):
  below aLeadK -0.4 the corridor is frozen to a bit-exact passthrough
  with the trend tracking the command; release needs aLeadK above
  -0.3 sustained for the release dwell."""

  def test_freeze_constants_are_the_approved_values(self):
    self.assertEqual(CONGESTION_FREEZE_A_LEAD_K, -0.4)
    self.assertEqual(CONGESTION_FREEZE_RELEASE_A_LEAD_K, -0.3)
    self.assertEqual(CONGESTION_FREEZE_RELEASE_DWELL, 0.3)

  def test_braking_shoulders_pass_through_bit_exact(self):
    # the G2 event's shape: build-up and recovery shoulders live at
    # aLeadK in (-1.0, -0.4), the core at/below -1.0. Every frame of
    # the episode must be the raw command, bit for bit.
    s = activated(cmd=-0.2)
    episode = [(-0.5, -0.55), (-0.8, -0.75), (-1.1, -0.9), (-1.4, -0.98),   # build-up
               (-1.8, -1.2), (-2.0, -1.21), (-1.9, -1.1),                  # core
               (-1.5, -0.95), (-1.2, -0.8), (-0.9, -0.6), (-0.7, -0.45),   # recovery
               (-0.5, -0.42), (-0.45, -0.35)]                              # hysteresis band
    for cmd, a_lead_k in episode:
      out = s.update(cmd, DT, True, 5.0, 15.0, a_lead_k, False)
      self.assertEqual(out, cmd)
      self.assertTrue(s.frozen)

  def test_freeze_boundary_continuity_constant_command(self):
    # with a constant command, entry, frozen frames, the release
    # frame and the resumed corridor are ALL exactly the command:
    # the freeze cannot introduce a step at either boundary
    s = activated(cmd=-0.3)
    out = feed(s, [-0.3] * 20, a_lead_k=-0.6)   # frozen
    self.assertEqual(out, [-0.3] * 20)
    out = feed(s, [-0.3] * 20, a_lead_k=0.0)    # release + resumed corridor
    self.assertEqual(out, [-0.3] * 20)
    self.assertFalse(s.frozen)

  def test_freeze_tracks_trend_while_frozen(self):
    # the command ramps during the freeze; because the trend tracks
    # it, holding the command after release is still exactly identity
    # (a held stale trend would leave a corridor offset for seconds)
    s = activated(cmd=0.0)
    ramp = [-0.1 * i for i in range(1, 11)]     # 0 -> -1.0 during the freeze
    out = [s.update(c, DT, True, 5.0, 15.0, -0.8, False) for c in ramp]
    self.assertEqual(out, ramp)
    out = feed(s, [-1.0] * 6, a_lead_k=0.0)     # release dwell, then release frame
    self.assertEqual(out, [-1.0] * 6)
    self.assertFalse(s.frozen)
    out = feed(s, [-1.0] * 100)                 # corridor resumed, trend == command
    self.assertEqual(out, [-1.0] * 100)

  def test_freeze_release_needs_sustained_recovery(self):
    s = activated(cmd=-0.3)
    feed(s, [-0.3] * 5, a_lead_k=-0.6)
    self.assertTrue(s.frozen)
    # 0.25 s above the release level is not enough
    feed(s, [-0.3] * 5, a_lead_k=-0.2)
    self.assertTrue(s.frozen)
    # a dip into the hysteresis band restarts the release count, and
    # a command step there still passes through exactly (frozen)
    out = s.update(-0.9, DT, True, 5.0, 15.0, -0.35, False)
    self.assertEqual(out, -0.9)
    self.assertTrue(s.frozen)
    # another 0.25 s above the level: still not enough
    feed(s, [-0.9] * 5, a_lead_k=-0.2)
    self.assertTrue(s.frozen)
    # the frame that completes 0.30 s is the release frame: it still
    # passes through exactly, with the trend anchored at the command
    out = s.update(-0.9, DT, True, 5.0, 15.0, -0.2, False)
    self.assertEqual(out, -0.9)
    self.assertFalse(s.frozen)
    # and the corridor is live again on the next frame: a step to
    # -2.4 from the -0.9 trend is pulled back by exactly w*(1-leak)
    out = s.update(-2.4, DT, True, 5.0, 15.0, 0.0, False)
    self.assertAlmostEqual(out, -2.4 + CONGESTION_DEADBAND_W * (1 - CONGESTION_DEADBAND_LEAK), places=9)

  def test_freeze_no_flap_under_threshold_oscillation(self):
    s = activated(cmd=-0.3)
    # aLeadK dithering across the entry level but never above the
    # release level: the freeze latches once and never releases, so
    # every output is the raw command even as the command moves
    cmds = [-0.3 - 0.01 * (i % 7) for i in range(200)]
    for i, c in enumerate(cmds):
      a_lead_k = -0.45 if i % 2 == 0 else -0.35
      out = s.update(c, DT, True, 5.0, 15.0, a_lead_k, False)
      self.assertEqual(out, c)
    self.assertTrue(s.frozen)
    # dithering across the release level in single frames: the 0.3 s
    # dwell never accumulates, the freeze still never releases
    for i, c in enumerate(cmds):
      a_lead_k = -0.45 if i % 2 == 0 else -0.25
      out = s.update(c, DT, True, 5.0, 15.0, a_lead_k, False)
      self.assertEqual(out, c)
    self.assertTrue(s.frozen)

  def test_freeze_entry_before_activation(self):
    # the regime opens with the lead already braking: passthrough
    # during the enable dwell and after, no shaping state engages
    s = CongestionSyncShaping()
    out = [s.update(-0.8, DT, True, 5.0, 15.0, -0.8, False) for _ in range(20)]
    self.assertEqual(out, [-0.8] * 20)
    self.assertTrue(s.active)      # dwell met; state is the frozen passthrough
    self.assertTrue(s.frozen)
    # recovery releases the freeze and the corridor then shapes
    feed(s, [-0.8] * 6, a_lead_k=0.0)
    self.assertFalse(s.frozen)
    out = s.update(-2.3, DT, True, 5.0, 15.0, 0.0, False)
    self.assertAlmostEqual(out, -2.3 + CONGESTION_DEADBAND_W * (1 - CONGESTION_DEADBAND_LEAK), places=9)

  def test_freeze_cleared_on_regime_exit_and_reset(self):
    s = activated(cmd=-0.3)
    feed(s, [-0.3] * 5, a_lead_k=-0.6)
    self.assertTrue(s.frozen)
    out = s.update(-0.3, DT, False, 5.0, 15.0, -0.6, False)  # lead lost
    self.assertEqual(out, -0.3)
    self.assertFalse(s.frozen)
    self.assertFalse(s.active)
    # re-entry needs the full enable dwell again
    feed(s, [-0.3] * 9, a_lead_k=-0.6)
    self.assertFalse(s.active)
    s = activated(cmd=-0.3)
    feed(s, [-0.3] * 5, a_lead_k=-0.6)
    s.reset()
    self.assertFalse(s.frozen)
    self.assertFalse(s.active)


def feed_onset(shaper, cmds, traj_min=ONSET_TRAJ_CONFIRM - 0.3, **kw):
  args = dict(lead_status=True, a_lead_k=0.0, should_stop=False)
  args.update(kw)
  return [shaper.update(c, DT, args['lead_status'], args['a_lead_k'],
                        args['should_stop'], traj_min) for c in cmds]


def onset_plateau(shaper, level=0.07, frames=20, **kw):
  return feed_onset(shaper, [level] * frames, **kw)


class TestBrakeOnsetGate(unittest.TestCase):
  def test_step_ramped_at_cap(self):
    s = BrakeOnsetShaper()
    onset_plateau(s)
    # event-1 geometry: one-frame step of 0.0685, then a 1.37-jerk descent
    cmds = [0.07 - 0.0685 * k for k in range(1, 13)]
    out = feed_onset(s, cmds)
    self.assertTrue(s.engaged or out[-1] > cmds[-1])
    self.assertAlmostEqual(out[0], 0.07 - ONSET_JERK_DOWN * DT, places=9)
    for a, b in zip(out, out[1:]):
      self.assertGreaterEqual(a - b, -1e-9)          # monotone descent
      self.assertLessEqual(a - b, ONSET_JERK_DOWN * DT + 1e-9)
    for o, c in zip(out, cmds):
      self.assertGreaterEqual(o, c)                  # never deepens

  def test_no_traj_confirm_no_engagement(self):
    s = BrakeOnsetShaper()
    onset_plateau(s, traj_min=0.0)
    cmds = [0.07 - 0.0685 * k for k in range(1, 13)]
    out = feed_onset(s, cmds, traj_min=0.0)
    self.assertEqual(out, cmds)
    self.assertFalse(s.engaged)

  def test_no_plateau_no_engagement(self):
    s = BrakeOnsetShaper()
    feed_onset(s, [0.07] * 3)  # 0.15 s only: below the 0.4 s plateau
    cmds = [0.07 - 0.0685 * k for k in range(1, 13)]
    self.assertEqual(feed_onset(s, cmds), cmds)

  def test_descent_memory_expires(self):
    s = BrakeOnsetShaper()
    onset_plateau(s, traj_min=0.0)          # plateau formed without confirmation
    feed_onset(s, [0.0], traj_min=0.0)      # steep drop begins, still unconfirmed
    feed_onset(s, [0.0] * 6, traj_min=0.0)   # 0.3 s pass: memory (0.2 s) lapses
    out = feed_onset(s, [-0.1], traj_min=-0.9)  # late confirmation cannot engage
    self.assertEqual(out, [-0.1])
    self.assertFalse(s.engaged)

  def test_seep_in_is_identity(self):
    s = BrakeOnsetShaper()
    onset_plateau(s)
    # descent at jerk 0.4 < cap: the release line never binds
    cmds = [0.07 - 0.02 * k for k in range(1, 30)]
    self.assertEqual(feed_onset(s, cmds), cmds)

  def test_crossing_engagement(self):
    s = BrakeOnsetShaper()
    onset_plateau(s)
    out = feed_onset(s, [0.01, -0.01, -0.08, -0.15, -0.22])
    self.assertTrue(s.engaged)
    self.assertAlmostEqual(out[2], out[1] - ONSET_JERK_DOWN * DT, places=9)


class TestBrakeOnsetRelease(unittest.TestCase):
  def _engaged_shaper(self):
    s = BrakeOnsetShaper()
    onset_plateau(s)
    feed_onset(s, [0.07 - 0.0685 * k for k in range(1, 5)])  # holding ~0.1 of offset
    assert s.engaged
    return s

  def test_genuine_braking_blends_out_without_a_step(self):
    s = self._engaged_shaper()
    out = [s.update(-0.87, DT, True, -1.2, False, -0.9) for _ in range(12)]
    steps = [abs(a - b) for a, b in zip([0.07 - 4 * ONSET_JERK_DOWN * DT] + out, out)]
    self.assertLessEqual(max(steps), ONSET_RELEASE_JERK * DT + 1e-9)
    self.assertEqual(out[-1], -0.87)   # fully released within a few frames
    self.assertFalse(s.engaged)

  def test_shoulder_blends_out(self):
    s = self._engaged_shaper()
    out = s.update(-0.30, DT, True, -0.5, False, -0.9)
    self.assertGreater(out, -0.30)     # blended, not instant
    out = [s.update(-0.30, DT, True, -0.5, False, -0.9) for _ in range(5)]
    self.assertEqual(out[-1], -0.30)
    self.assertFalse(s.engaged)

  def test_should_stop_blends_out(self):
    s = self._engaged_shaper()
    out = [s.update(-0.4, DT, True, 0.0, True, -0.9) for _ in range(6)]
    self.assertEqual(out[-1], -0.4)
    self.assertFalse(s.engaged)

  def test_strong_command_blends_out(self):
    s = self._engaged_shaper()
    out = [s.update(-1.6, DT, True, 0.0, False, -0.9) for _ in range(20)]
    steps = [abs(a - b) for a, b in zip(out, out[1:])]
    self.assertLessEqual(max(steps), ONSET_RELEASE_JERK * DT + 1e-9)
    self.assertEqual(out[-1], -1.6)


class TestBrakeOnsetLifecycle(unittest.TestCase):
  def test_catchup_disengages_and_rearm_needs_plateau(self):
    s = BrakeOnsetShaper()
    onset_plateau(s)
    feed_onset(s, [0.07 - 0.0685 * k for k in range(1, 13)])
    feed_onset(s, [-0.75] * 30)  # settled: output catches up, stage disengages
    self.assertFalse(s.engaged)
    # a fresh steep drop with no new plateau cannot re-engage
    cmds = [-0.75 + 0.8, -0.75 + 0.8 - 0.0685, -0.75 + 0.8 - 2 * 0.0685]
    self.assertEqual(feed_onset(s, cmds), cmds)

  def test_max_engage_releases(self):
    s = BrakeOnsetShaper()
    onset_plateau(s)
    feed_onset(s, [0.0])  # crossing engagement
    self.assertTrue(s.engaged)
    # oscillate in the band so catch-up never completes: the 3 s cap
    # must still end the engagement (via the blend)
    cmds = [-0.20, -0.26] * 50
    out = feed_onset(s, cmds)
    self.assertFalse(s.engaged)
    self.assertEqual(out[-1], cmds[-1])

  def test_reset_clears_state(self):
    s = BrakeOnsetShaper()
    onset_plateau(s)
    feed_onset(s, [0.0])
    self.assertTrue(s.engaged)
    s.reset()
    self.assertFalse(s.engaged)
    cmds = [0.07 - 0.0685 * k for k in range(1, 6)]
    self.assertEqual(feed_onset(s, cmds), cmds)

  def test_never_deepens_and_steps_bounded_random(self):
    rng = np.random.default_rng(20261209)
    s = BrakeOnsetShaper()
    prev = None
    cmd = 0.05
    for _ in range(4000):
      cmd = float(np.clip(cmd + rng.normal(0.0, 0.05), -1.8, 0.6))
      traj = float(rng.choice([0.0, -0.9]))
      alk = float(rng.normal(0.0, 0.4))
      holding = s.engaged or s.releasing
      out = s.update(cmd, DT, True, alk, False, traj)
      self.assertGreaterEqual(out, cmd - 1e-12)
      # while the stage is holding (engaged or blending out), its
      # downward steps are bounded by the release rate; in plain
      # passthrough the output follows the input's own steps
      if prev is not None and holding and out < prev:
        self.assertLessEqual(prev - out, ONSET_RELEASE_JERK * DT + 1e-9)
      prev = out



if __name__ == "__main__":
  unittest.main()
