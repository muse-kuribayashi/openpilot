# local mod (2026-12-09): N-BOX only - e2e (Experimental Mode) longitudinal
# shaping helpers: the closing-speed gain with the small-command zero-stop
# (fix 1) and the blend-rescue gate (fix 2). Design source: the G1
# diagnosis of the 2026-12-09 evening e2e drive
# (comma-four-data/drive-20261209-evening/G1-DIAGNOSIS.md), which
# reconstructed the planner's command chain frame-exactly (median and
# p90 absolute error 0.0000 against the recorded aTarget).
#
# Fix 1 - closing-speed gain zero-stop (diagnosis candidate 1).
# The fitted gain (-0.173 * closing, from mo-driving-model/policy_fit.json)
# has no deadband: while following, the closing speed dithers around 0
# and the gain kept knocking small positive commands (about +0.05) across
# zero (command sign reversals 15.8 -> 46.5 /min after the gain in the
# diagnosis pool). The -0.5 floor does not prevent the sign crossing.
# For small commands (a_ceil <= 0.2, the same 0.2 the close-band cap
# uses) the result is now floored at 0.0 instead: the gain can pull a
# small command down to coasting, never into braking. Strong commands
# keep the -0.5 floor, so the verified approach behaviour
# (REBUILD-20261209: share of commands >= 0.6 m/s^2 is 0.00%) is
# untouched - a zero-stopped result is <= 0.2 by construction.
#
# Fix 2 - blend rescue when there is no lead (diagnosis candidate 2,
# narrowed to the no-lead case by Mo's decision of 2026-12-09 21:37).
# The e2e blend min(model, MPC) always adopts the model's command; the
# model plans lead following only and has no notion of recovering to
# the set speed, so with no lead in the way its command sticks at
# coasting level (+0.04) while the MPC asks for a gentle recovery
# (+0.29 median on tonight's no-lead set-speed deficit pool). With no
# lead, the MPC command is therefore adopted instead of the min().
# The diagnosis also proposed a lead-present branch (gap opening,
# vRel >= 0, gap error e <= +8 m in the VERIFICATION surge-pool
# definition - see gap_error below). That branch does NOT ship: on the
# verification drive it structurally excluded its own target window
# (the pullaway window's lead frames sat at e ~= +40, not <= +8), and
# in steady following its stateless flapping around vRel ~= 0 added
# command reversals that halved fix 1's gain. With the branch gone the
# gate is a pure function of lead presence: it can never fire while a
# lead exists, so the surge pool (lead present, e > +8 m) is excluded
# by construction, and no aLeadK exemption is needed - the earlier
# build's recorded concern (the rescue adopting the MPC command in a
# rare opening-but-braking combination) cannot occur at all now.
# The gate remains stateless (evaluated per frame, nothing latches):
# the diagnosis' suggested release-side hysteresis was NOT adopted,
# because a latch can only widen the rescue's footprint in time. The
# standard clip and the e2e accel ceiling still apply downstream of
# the rescue, so a rescued command is capped exactly like a blended
# one.
#
# Both helpers are pure functions so the exact production math can be
# unit-tested and replayed offline. Nothing here runs on the classic
# path: the planner only calls these while its N-BOX + e2e gate is open.

import numpy as np

CLOSING_GAIN = 0.173             # fitted closing-speed gain [1/s] (policy_fit.json)
CLOSING_GAIN_FLOOR = -0.5        # [m/s^2] gain floor for strong commands
SMALL_COMMAND_MAX = 0.2          # [m/s^2] a_ceil at/below this gets the zero-stop floor
# Surge-pool definition (VERIFICATION): a lead present with gap error
# above this is the surge pool. Retained as the reference definition -
# the shipped rescue gate excludes the pool by construction (it never
# fires with a lead present), and the offline harness scores against it.
SURGE_GAP_ERROR_MAX = 8.0        # [m] surge pool: lead present and gap error above this


def apply_closing_gain(a_ceil, closing_speed):
  """Closing-speed gain with the small-command zero-stop (fix 1).

  a_ceil: the command after the e2e ceiling re-clip [m/s^2]. The planner
  only calls this for positive commands while closing on a lead.
  closing_speed: -vRel of the lead [m/s], > 0 while closing.
  Returns max(a_ceil - 0.173 * closing_speed, floor) with floor = 0.0
  when a_ceil <= 0.2 and -0.5 otherwise."""
  floor = 0.0 if a_ceil <= SMALL_COMMAND_MAX else CLOSING_GAIN_FLOOR
  return max(a_ceil - CLOSING_GAIN * closing_speed, floor)


def gap_error(d_rel, v_rel, v_ego):
  """Gap error [m] in the VERIFICATION surge-pool definition:
  (dRel + vLead^2/5) - (vEgo^2/5 + 3.0*vEgo + 6) - the lead's
  stopping-distance margin over the ego's, against a 3.0 s follow gap
  plus 6 m. Positive means the gap is larger than the reference."""
  v_lead = v_ego + v_rel
  return (d_rel + v_lead ** 2 / 5.0) - (v_ego ** 2 / 5.0 + 3.0 * v_ego + 6.0)


def blend_rescue_active(lead_status, v_rel, d_rel, v_ego):
  """Blend-rescue gate (fix 2, no-lead only - Mo's decision of
  2026-12-09 21:37). True exactly when there is no lead: the e2e blend
  may then adopt the MPC command instead of min(model, MPC). Never
  true with a lead present, at any v_rel or gap error - in particular
  never inside the surge pool (lead present, gap error > +8 m), and
  never while closing. v_rel/d_rel/v_ego are accepted (and ignored)
  so the signature still matches the planner call site and the
  offline replay harness unchanged."""
  return not lead_status


# Launch assist (2026-12-09, additional longitudinal stream 3).
# From a commanded stop, the e2e launch inherits two measured lags
# (comma-four-data/drive-20261209-evening/LAUNCH-DESIGN.md): the blend
# follows the MPC's obstacle ramp while the model asks for much more
# (measured model requests 0.5-1.7 m/s^2 at stop-hold releases vs the
# stack's 0.1-0.7), and the 0.7 m/s^2 low-speed clip binds outright
# when the lead departs freely. Mo's own stopped-lead launches realise
# 0.75-0.87 m/s^2 over 0.3-2.5 m/s; the fork's stop-hold resumes
# realise 0.43-0.61 there and reach only about half of Mo's speed
# 2-3 s after moving off. During a short window after a stop release,
# the command is therefore floored at the model's own request, capped
# by a launch ceiling fitted to Mo's stopped-lead launch profile. The
# floor only ever raises the command (every earlier shaping item only
# lowers it), never above the model's request, and it is bypassed
# exactly like items 3)/4) when the lead is genuinely braking, plus
# whenever the lead is closing or too close - so it cannot act in any
# braking or approach situation, and the approach/surge pools (which
# live at speed) are out of reach by construction (v_ego < 3.0).
LAUNCH_WINDOW_S = 4.0            # [s] window after the last standstill stop command
LAUNCH_ARM_MAX_V = 0.5           # [m/s] the window arms only at standstill (== CP.vEgoStopping)
LAUNCH_MAX_V = 3.0               # [m/s] the floor never acts at or above this speed
LAUNCH_MIN_D_REL = 4.0           # [m] with a lead, the floor needs at least this gap
LAUNCH_CEIL_BP = [0., 1.25, 2.0, 3.0]          # [m/s]
LAUNCH_CEIL_VALS = [0.80, 0.85, 0.80, 0.72]    # [m/s^2] Mo's stopped-lead profile; the
                                               # 3.0 point joins the e2e ceiling (0.715)


def launch_ceiling(v_ego):
  """Launch-window accel ceiling [m/s^2] at v_ego [m/s]."""
  return float(np.interp(v_ego, LAUNCH_CEIL_BP, LAUNCH_CEIL_VALS))


def launch_floor_active(window_t, v_ego, lead_status, v_rel, a_lead_k, d_rel):
  """Launch-assist gate. window_t is the planner's remaining launch
  window [s] (armed while a stop is commanded at standstill, decaying
  over LAUNCH_WINDOW_S). True only inside the window, below
  LAUNCH_MAX_V, and - with a lead present - only while the lead is not
  closing (v_rel > -0.3), not genuinely braking (a_lead_k > -1.0, the
  same bypass as items 3)/4)) and not too close (d_rel > 4.0 m, clear
  of the close band)."""
  if window_t <= 0.0 or v_ego >= LAUNCH_MAX_V:
    return False
  if lead_status:
    if v_rel <= -0.3 or a_lead_k <= -1.0 or d_rel <= LAUNCH_MIN_D_REL:
      return False
  return True


def apply_launch_floor(a_cmd, model_cmd, v_ego):
  """Floor the command at the model's own request, capped by the
  launch ceiling: max(a_cmd, min(model_cmd, launch_ceiling(v_ego))).
  Never lowers the command and never exceeds the model's request."""
  return max(a_cmd, min(model_cmd, launch_ceiling(v_ego)))
