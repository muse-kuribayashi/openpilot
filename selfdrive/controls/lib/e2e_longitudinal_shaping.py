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
# Fix 2 - blend rescue (diagnosis candidate 2). The e2e blend
# min(model, MPC) always adopts the model's command; the model plans
# lead following only and has no notion of recovering to the set speed,
# so whenever the road ahead is effectively clear its command sticks at
# coasting level (+0.04) while the MPC asks for a gentle recovery
# (+0.29 median on tonight's no-lead set-speed deficit pool). The
# rescue therefore adopts the MPC command instead of the min() in two
# situations:
#
# (a) No lead (shipped 2026-12-09, Mo's decision 21:37): a pure
#     function of lead presence, stateless.
#
# (b) Lead present but departing (added after the 22:03 full-programme
#     go-ahead): the lead is pulling away - vRel >= +0.5 m/s sustained
#     for 0.5 s with the lead not braking (aLeadK >= -0.5) - so the gap
#     is opening and the only thing holding the ego back is the model's
#     coasting command. The first lead-present draft (stateless,
#     vRel >= 0 with gap error e <= +8 m) failed verification twice
#     over: its e <= +8 condition structurally excluded its own target
#     window (tonight's pullaway window sits at e ~= +40 - a 90 m gap
#     against the 3.0 s reference), and its stateless flapping around
#     vRel ~= 0 switched the command source 721 times in one following
#     pool, halving fix 1's reversal gain. The shipped form is
#     therefore a small state machine (BlendRescueGate below):
#       - the gap error is NOT a gate condition any more. Departing is
#         discriminated from surge risk by the vRel evidence itself
#         plus the rescue accel cap below - measured on tonight's and
#         the exp-study surge pools, vRel alone cannot separate them
#         (the MPC asks >= 0.6 in 15-19% of departing surge frames
#         before the downstream clips), so the separation is made
#         structural instead: a command adopted through the
#         lead-present rescue is capped at LEAD_RESCUE_ACCEL_CAP
#         (0.55 m/s^2) at adoption, and the standard clip and the e2e
#         ceiling table still apply downstream. A >= 0.6 command
#         through this branch is therefore impossible at any speed,
#         which is what the surge-pool guarantee (share >= 0.6 stays
#         0.00%) actually needs. (Above ~48 km/h the e2e ceiling is
#         already below the cap; the cap binds only in the 40-48 km/h
#         band where the ceiling table still allows 0.60-0.68.)
#       - hysteresis and dwell against chattering: entry needs vRel
#         >= +0.5 sustained 0.5 s; exit needs vRel <= 0.0 sustained
#         0.4 s and at least 1.5 s of dwell since entry; re-entry is
#         blocked for 1.0 s after an exit. The 0.5 m/s band between
#         the entry and exit thresholds is the deadband the first
#         draft lacked. Genuine lead braking (aLeadK <= -1.0, the
#         same threshold the shapings below bypass on) and hard
#         closing (vRel <= -1.0) exit immediately, ignoring dwell.
#       - lead flicker: radar lead detection blinks (tonight's window
#         had 12 lead runs, median 3 frames). A lead absence of up to
#         0.5 s freezes the state machine instead of resetting it -
#         the no-lead branch (a) covers those frames with the same
#         MPC adoption, so the command is continuous either way - and
#         a longer absence resets the lead state, so a genuinely new
#         lead has to re-prove it is departing.
#     "Trend" of vRel is realised as this sustained-evidence timing
#     rather than a differentiated signal: at radar noise levels a
#     derivative threshold would re-introduce the chattering the
#     dwell exists to remove. dRel is accepted by update() (and
#     unused) so the call site stays symmetric with the radar state;
#     sustained positive vRel is the gap opening.
#
# The standard clip and the e2e accel ceiling still apply downstream
# of the rescue, so a rescued command is capped exactly like a blended
# one (plus the lead-branch adoption cap above). Nothing here runs on
# the classic path: the planner only steps the gate while its N-BOX +
# e2e gate is open, and resets it otherwise.

import math

import numpy as np

CLOSING_GAIN = 0.173             # fitted closing-speed gain [1/s] (policy_fit.json)
CLOSING_GAIN_FLOOR = -0.5        # [m/s^2] gain floor for strong commands
SMALL_COMMAND_MAX = 0.2          # [m/s^2] a_ceil at/below this gets the zero-stop floor
# Surge-pool definition (VERIFICATION): a lead present with gap error
# above this is the surge pool. Retained as the reference definition
# for the offline harness, which scores the gate's behaviour inside
# the pool; the gate itself no longer uses it as a condition (see the
# fix 2 notes above).
SURGE_GAP_ERROR_MAX = 8.0        # [m] surge pool: lead present and gap error above this

# Fix 2, lead-present branch: adoption cap for the rescued command
# [m/s^2]. Keeps the surge-pool guarantee (share of commands
# >= 0.6 m/s^2 stays 0.00%) structural: the e2e ceiling table alone
# still allows 0.60-0.68 at 40-48 km/h, so a departing lead there
# could otherwise pull an MPC request of 0.6+ through the rescue.
LEAD_RESCUE_ACCEL_CAP = 0.55

# Fix 2, lead-present branch: state-machine thresholds.
RESCUE_VREL_DEPART = 0.5         # [m/s] entry evidence: lead pulling away
RESCUE_VREL_CLOSE = 0.0          # [m/s] exit evidence: gap no longer opening
RESCUE_VREL_HARD_CLOSE = -1.0    # [m/s] immediate exit, ignores dwell
RESCUE_ALEAD_ENTER_MIN = -0.5    # [m/s^2] entry requires the lead not braking
RESCUE_ALEAD_BRAKE = -1.0        # [m/s^2] immediate exit (genuine braking,
                                 # same threshold as the shaping bypasses)
RESCUE_ENTER_TIME = 0.5          # [s] departing evidence needed to enter
RESCUE_EXIT_TIME = 0.4           # [s] closing evidence needed to exit
RESCUE_DWELL_TIME = 1.5          # [s] minimum on-time (normal exits)
RESCUE_COOLDOWN_TIME = 1.0       # [s] minimum off-time before re-entry
RESCUE_FLICKER_TIME = 0.5        # [s] lead absence that only freezes state
# Far-lead branch (2026-12-10 evening, routes 54/61 event replay): a
# distant lead flickers in and out in 0.1-0.3 s bursts, so it can never
# accumulate the 0.5 s departing evidence above; every reappearance
# dropped the command to the model's coasting level (~+0.05) and the
# eventual rescue then stepped it to the ceiling (~+0.30) in one frame
# (route 54 dry, 19:54:37-43: +0.28 -> +0.06 on reappearance, then
# +0.30 <-> -0.01 across flicker). At or beyond this gap the MPC - the
# classic 3.0 s follow planner, which sees the same lead - is adopted
# at once instead, provided the lead is not closing hard or braking.
# The 0.55 adoption cap, e2e ceiling, closing gain and the build-up
# lag (now shared with the lead rescue, see longitudinal_planner)
# still bound and soften the result; genuine braking (aLeadK <= -1.0)
# and hard closing (vRel <= -1.0) exit immediately exactly as before.
# Hysteresis: while the gap stays at/above the exit level, ordinary
# vRel <= 0 evidence does not exit (flicker noise around vRel 0 is
# what caused the cycling); inside it the original exit applies.
RESCUE_FAR_MIN_SPEED = 8.0       # [m/s] congestion regime untouched
RESCUE_FAR_GAP_TIME = 3.5        # [s] immediate-entry gap (dRel / v_ego)
RESCUE_FAR_EXIT_GAP_TIME = 3.2   # [s] above this, no ordinary vRel exit
RESCUE_FAR_VREL_MIN = -0.5       # [m/s] entry requires no real closing
RESCUE_FAR_VREL_HARD_CLOSE = -2.5  # [m/s] hard-closing exit while far: a
                                 # -1.0..-1.7 vRel noise spike at 60-90 m
                                 # (route 61, e.g. 18:40:36 d=79 m) is not
                                 # an emergency - the closing gain already
                                 # pulls the command down 0.173/ (m/s) - but
                                 # the instant -1.0 exit stepped the command
                                 # +0.48 -> -0.08 in one frame, the measured
                                 # 'kills the gained speed' edge. Genuine
                                 # braking (aLeadK <= -1.0) still exits at
                                 # once at any gap; inside the far gap the
                                 # original -1.0 applies unchanged.
_TIME_EPS = 1e-9                 # [s] float-accumulation tolerance on the
                                 # time thresholds (0.05 s cycles sum to
                                 # 0.49999... for a nominal 0.5 s)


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


# Filtered lead-vRel evidence + clear-road ceiling (2026-12-11 evening,
# return/tuning-long/REPORT.md). Frame-exact replay of route 6b
# (max abs error 0.004 m/s^2 over all 476 s of longitudinal control)
# showed the wave's corners are not the MPC: all 12 clean-following
# command steps >0.15 m/s^2 came from single-frame radar vRel jumps
# of 1.1-3.2 m/s at 60-105 m (aLeadK ~0, MPC essentially unchanged),
# fed raw into (a) the closing-speed gain above and (b) the rescue
# gate's hard-closing exit / far entry. In that pool |dvRel| per frame
# has median 0.33 and p90 1.06 m/s - the raw signal at that range is
# mostly noise, while a real approach persists for seconds. The
# shaping stages therefore share one one-pole evidence filter
# (tau 0.4 s) for vRel, but ONLY where the noise lives: v_ego >= 8 m/s,
# gap >= 2.5 s, lead not braking (aLeadK > -0.4, the congestion-freeze
# / brake-onset shoulder). Close, slow or braking-lead frames snap to
# the raw value, a new far lead starts from neutral (0) evidence, and
# the MPC, model, FCW, shouldStop, close-band cap and every aLeadK
# bypass keep seeing raw radar state - this filter can only change
# what the rescue gate and the closing gain believe about vRel.
# Replay (open loop, current chain as base): clean steps 12 -> 0
# (route 6b), 7 -> 0 (63), 10 -> 1 (54), 38 -> 8 (61, the rest real
# braking edges); genuine aLeadK <= -1 frames bit-identical (54),
# congestion bit-identical (61). Honest cost: command band RMS rises
# ~5% because sustained acceleration is no longer cut off, and on
# route 61 one brake onset starts 0.15 m/s^2 higher, so the existing
# onset release line reaches the same braking ~0.08 s later
# (6 frames). Pullaway medians barely move - the tail is the MPC.
VREL_EVIDENCE_TAU = 0.4          # [s] one-pole lag on far-lead vRel evidence
VREL_EVIDENCE_MIN_GAP = 2.5      # [s] closer than this: raw vRel
VREL_EVIDENCE_MIN_SPEED = 8.0    # [m/s] congestion regime untouched
VREL_EVIDENCE_ALK_SNAP = -0.4    # [m/s^2] braking shoulder: raw vRel

# Clear-road accel ceiling, same study: with no lead and >5 km/h below
# set speed the MPC asked +0.85 median on route 6b while the e2e
# ceiling table (0.30 at 20 m/s, 0.25 at 25) held the command at
# +0.24 - the measured set-speed hesitation, binding in 96% of that
# pool. Mo asked for speed maintenance first and a more aggressive
# gap close, so the ceiling rises by one small step (+0.05 at highway
# speed, still far below the classic table's ~0.65 and the 0.55 rescue
# cap) ONLY on a clear road: no lead, or a rescued far lead
# (gap >= 3.5 s) that the filtered evidence says is not closing.
# Following, approach and congestion ceilings are unchanged, and the
# build-up lag still shapes the rise. +0.10 was measured too and left
# unshipped as the next step if this one feels right.
A_CRUISE_MAX_VALS_E2E_CLEAR = [0.7, 0.75, 0.48, 0.35, 0.30, 0.25]
CLEAR_ROAD_GAP = 3.5             # [s] far-lead gap for the clear ceiling
CLEAR_ROAD_VREL_MIN = -0.5       # [m/s] filtered evidence: no real closing


class LeadVRelEvidence:
  """One-pole vRel evidence for the rescue gate + closing gain (see
  above). One instance lives in the planner; stepped every e2e cycle,
  reset with the rescue gate so no state leaks across engagements."""

  def __init__(self):
    self.reset()

  def reset(self):
    self._x = None

  def update(self, lead_status, v_rel, d_rel, v_ego, a_lead_k, dt):
    if not lead_status:
      self._x = None
      return v_rel
    if v_ego >= VREL_EVIDENCE_MIN_SPEED and d_rel / max(v_ego, 0.1) >= VREL_EVIDENCE_MIN_GAP \
        and a_lead_k > VREL_EVIDENCE_ALK_SNAP:
      if self._x is None:
        self._x = 0.0
      self._x += (v_rel - self._x) * (1.0 - math.exp(-dt / VREL_EVIDENCE_TAU))
    else:
      self._x = v_rel
    return self._x


def e2e_clear_road(lead_status, lead_rescue, d_rel, v_ego, v_rel_evidence, a_lead_k):
  """Whether the clear-road ceiling applies: no lead, or a rescued
  far lead that is not closing and not genuinely braking."""
  if not lead_status:
    return True
  return bool(lead_rescue and d_rel / max(v_ego, 0.1) >= CLEAR_ROAD_GAP
              and v_rel_evidence >= CLEAR_ROAD_VREL_MIN and a_lead_k > -1.0)


class BlendRescueGate:
  """Blend-rescue gate (fix 2): decides, per planner cycle, whether
  the e2e blend adopts the MPC command instead of min(model, MPC).

  Stateless for the no-lead case (True at once); a small state machine
  with hysteresis, minimum dwell and re-entry cooldown for the
  lead-present departing case. See the module header for the design
  and the measured reasons behind every threshold. One instance lives
  in the planner; update() is stepped every cycle while the N-BOX +
  e2e gate is open and reset() is called when it closes, so no state
  leaks across mode switches."""

  def __init__(self):
    self.reset()

  def reset(self):
    self._active = False        # lead-present rescue latched on
    self._enter_t = 0.0         # sustained departing evidence [s]
    self._exit_t = 0.0          # sustained closing evidence [s]
    self._dwell_t = 0.0         # time since entry [s]
    self._cooldown_t = 0.0      # remaining re-entry block [s]
    self._absent_t = 0.0        # current lead-absence length [s]

  @property
  def active(self):
    """Whether the lead-present branch is currently latched on. The
    no-lead branch has no latch (it rescues at once), so it is not
    reflected here - see blend_rescue_active()."""
    return self._active

  def update(self, lead_status, v_rel, d_rel, v_ego, a_lead_k, dt):
    """Advance one planner cycle. Returns True when the MPC command
    should be adopted. d_rel / v_ego are accepted for call-site
    symmetry with the radar state; the discrimination runs on v_rel
    and a_lead_k (sustained positive v_rel IS the gap opening)."""
    if not lead_status:
      # No lead: rescue at once (branch (a)). The lead state machine
      # only freezes for a flicker-length absence; a longer one means
      # the next lead is a different vehicle and must re-prove itself.
      self._absent_t += dt
      if self._absent_t > RESCUE_FLICKER_TIME:
        self._active = False
        self._enter_t = 0.0
        self._exit_t = 0.0
        self._dwell_t = 0.0
      return True
    self._absent_t = 0.0
    far = v_ego >= RESCUE_FAR_MIN_SPEED and d_rel / max(v_ego, 1.0) >= RESCUE_FAR_GAP_TIME
    far_hold = v_ego >= RESCUE_FAR_MIN_SPEED and d_rel / max(v_ego, 1.0) >= RESCUE_FAR_EXIT_GAP_TIME

    if self._active:
      # Safety exits ignore the dwell: genuine lead braking and hard
      # closing hand control back to the blend immediately.
      if a_lead_k <= RESCUE_ALEAD_BRAKE or v_rel <= (RESCUE_FAR_VREL_HARD_CLOSE if far_hold else RESCUE_VREL_HARD_CLOSE):
        self._active = False
        self._exit_t = 0.0
        self._cooldown_t = RESCUE_COOLDOWN_TIME
        return False
      self._dwell_t += dt
      if v_rel <= RESCUE_VREL_CLOSE and not far_hold:
        self._exit_t += dt
      else:
        self._exit_t = 0.0
      if self._exit_t >= RESCUE_EXIT_TIME - _TIME_EPS and self._dwell_t >= RESCUE_DWELL_TIME - _TIME_EPS:
        self._active = False
        self._exit_t = 0.0
        self._cooldown_t = RESCUE_COOLDOWN_TIME
        return False
      return True

    if far and v_rel >= RESCUE_FAR_VREL_MIN and a_lead_k >= RESCUE_ALEAD_ENTER_MIN:
      # Far lead: enter at once (flicker bursts cannot accumulate the
      # sustained evidence below, and a cooldown would only re-create
      # the hesitate-then-step cycle). Safety exits above still apply
      # from the next frame on.
      self._active = True
      self._dwell_t = 0.0
      self._exit_t = 0.0
      self._cooldown_t = 0.0
      return True

    # Inactive with a lead: re-entry is blocked during the cooldown,
    # and entry needs sustained departing evidence with the lead not
    # braking. Anything else resets the evidence - no partial credit
    # carries across a closing or braking frame.
    if self._cooldown_t > 0.0:
      self._cooldown_t = max(0.0, self._cooldown_t - dt)
      self._enter_t = 0.0
      return False
    if v_rel >= RESCUE_VREL_DEPART and a_lead_k >= RESCUE_ALEAD_ENTER_MIN:
      self._enter_t += dt
    else:
      self._enter_t = 0.0
    if self._enter_t >= RESCUE_ENTER_TIME - _TIME_EPS:
      self._active = True
      self._dwell_t = 0.0
      self._exit_t = 0.0
      return True
    return False


def blend_rescue_active(gate, lead_status):
  """Whether the blend rescue is in effect for the current lead
  state, given the planner's BlendRescueGate (the state lives in the
  gate, which the planner steps every e2e cycle and resets when the
  gate closes). With no lead the rescue applies at once, exactly like
  gate.update() returning True; with a lead present it applies
  exactly while the gate's state machine is latched on. This is the
  read-only counterpart of update(): it never advances the state
  machine. (The stateless pre-gate helper of the same name, from the
  no-lead-only build, was retired when the gate landed; the planner's
  import of this name was left dangling and broke the b3c02a13b tree
  at import time - incident of 2026-12-10, G1-BUILD.md.)"""
  if not lead_status:
    return True
  return gate.active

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


# Stop-approach shaping (2026-12-09, type-fit stream 3; design and
# measurements: comma-four-data/drive-20261209-evening/STOP-APPROACH.md).
# Mo's manual stops behind a stopped lead (85 clean episodes fitted
# from mo-driving-model/dataset_v2.npz) hold a firm, nearly flat decel
# plateau into the stop: about -0.57 m/s^2 from 20 m out, -0.66 in the
# last 5 m, -0.8 in the last half metre, arriving at 1.86 / 1.19 /
# 0.85 m/s at 5 / 2 / 1 m before the stop point. The fork's engaged
# stops (route 1208am_4c, 9 clean episodes, plus the 1207eve_4a
# stop-hold) command roughly half of that and taper away terminally
# (-0.29 at 10-14 m, -0.19 at 1-2 m, -0.13 in the last metre),
# arriving at only 1.2 / 0.72 / 0.53 m/s - a long, spongy crawl-in.
# In the terminal regime only (lead stopped, ego at crawl speed,
# <= 12 m of travel left to the stop point) the command is therefore
# capped at Mo's plateau, converted from his realised accel to the
# command domain (the car realises about 0.05-0.10 m/s^2 more decel
# than commanded in this regime): the cap can only firm a shallower
# command toward his profile, never deepen one past it, and the
# profile itself stays inside the gentle-braking envelope the G1
# verification already covers.
#
# This is the one shaping stage that can deepen a command, so its
# gate is the narrowest of the set, and it carries the family's
# genuine-braking protection as a lockout rather than a per-frame
# bypass: any frame with the lead genuinely braking (aLeadK <= -1.0,
# as items 3)/4)), a command at/below -1.5, or FCW disarms the stage
# for the remainder of that stop (re-armed at standstill, when the
# lead pulls away, or when the situation dissolves), so the G1/G2
# guard windows - and the tail of any stop that began as genuine
# braking - stay bit-identical by construction, not by window luck.
# Composition with the brake-onset stage (BRAKE-ONSET.md): the onset
# shaper floors gentle braking initiations in the time domain and is
# bypassed by shouldStop; this stage caps the terminal phase in the
# distance domain. This stage must run AFTER the onset stage: in the
# small overlap (a re-crossing onset inside the committed-stop
# regime) the terminal profile takes precedence, because the onset
# coast level (-0.25) is Mo's initiation value at speed, while his
# terminal value is the plateau below. The launch floor cannot
# overlap (it needs a departing or absent lead and only raises
# positive-side commands; this stage needs a stopped lead and only
# touches negative ones), and at standstill this stage is released
# (v_ego <= STOP_APPROACH_MIN_V) so the hold/launch logic owns the
# car.
STOP_APPROACH_GAP = 4.5          # [m] stop-point offset: d_stop = dRel - this
                                 # (measured hold gaps: fork 4.9 m, Mo 4.8 m)
STOP_APPROACH_MAX_V = 3.2        # [m/s] terminal regime speed ceiling
STOP_APPROACH_MIN_V = 0.35       # [m/s] below this the hold/launch logic owns the car
STOP_APPROACH_MAX_D_STOP = 12.0  # [m] travel left to the stop point where the cap ends
STOP_APPROACH_LEAD_STOPPED_V = 0.5   # [m/s] lead slower than this counts as stopped
STOP_APPROACH_REARM_V_LEAD = 1.0     # [m/s] lead faster than this re-arms after a lockout
STOP_APPROACH_GENUINE_A_LEAD_K = -1.0  # aLeadK at/below this locks out (as items 3)/4))
STOP_APPROACH_STRONG_CMD = -1.5      # [m/s^2] commands at/below this lock out
STOP_APPROACH_FLOOR_BP = [0., 2., 5., 8., 12.]              # [m] d_stop breakpoints
STOP_APPROACH_FLOOR_VALS = [-0.68, -0.58, -0.50, -0.45, -0.40]  # [m/s^2] Mo's plateau, command domain


def stop_approach_floor(d_stop):
  """Terminal decel cap [m/s^2] at d_stop [m] of travel left to the
  stop point (piecewise-linear on STOP_APPROACH_FLOOR_BP)."""
  return float(np.interp(d_stop, STOP_APPROACH_FLOOR_BP, STOP_APPROACH_FLOOR_VALS))


class StopApproachShaper:
  """Stateful stop-approach shaping (stage 5). The planner owns one
  instance, steps it once per cycle with the post-stage-4 command as
  the LAST step of the e2e shaping block, and calls reset() whenever
  the planner state resets (or e2e is inactive) - the same contract
  as BrakeOnsetShaper, so no state is ever carried across
  engagements. The only state is the genuine-braking lockout."""

  def __init__(self):
    self.reset()

  def reset(self):
    self._locked_out = False

  def update(self, cmd, v_ego, lead_status, v_rel, d_rel, a_lead_k, fcw):
    """Shape one frame. cmd: command after the earlier stages
    [m/s^2]; v_ego [m/s]; lead_status / v_rel / d_rel / a_lead_k:
    leadOne fields; fcw: the planner's FCW flag. Returns the shaped
    command: identical to cmd unless the terminal gate is open, and
    never shallower than Mo's plateau while it is."""
    cmd = float(cmd)
    v_lead = v_ego + v_rel

    # Genuine-braking family protection: full pass-through, and the
    # stage stays disarmed for the rest of this stop.
    if fcw or (lead_status and a_lead_k <= STOP_APPROACH_GENUINE_A_LEAD_K) \
        or cmd <= STOP_APPROACH_STRONG_CMD:
      self._locked_out = True
      return cmd

    if self._locked_out:
      if (not lead_status) or v_lead > STOP_APPROACH_REARM_V_LEAD \
          or v_ego < 0.1 or v_ego > 4.0:
        self._locked_out = False
      else:
        return cmd

    if not lead_status or cmd >= 0.0:
      return cmd
    if v_lead >= STOP_APPROACH_LEAD_STOPPED_V:
      return cmd
    if not (STOP_APPROACH_MIN_V < v_ego <= STOP_APPROACH_MAX_V):
      return cmd
    d_stop = d_rel - STOP_APPROACH_GAP
    if d_stop < 0.0 or d_stop > STOP_APPROACH_MAX_D_STOP:
      return cmd

    # Release the cap smoothly into standstill so the final hold is
    # never a jolt: full authority above 0.8 m/s, none at 0.3 m/s.
    release = float(np.clip((v_ego - 0.30) / 0.5, 0.0, 1.0))
    return min(cmd, stop_approach_floor(d_stop) * release)

# Free-acceleration build-up (2026-12-09, 型-fitting stream 型2).
# With no lead, the blend rescue (fix 2) fixed the LEVEL of the
# set-speed recovery (deficit-pool median +0.04 -> +0.29 on the
# 2026-12-09 evening drive) but not its SHAPE: the adopted MPC command
# reaches its episode level within a frame or two (a step), while Mo's
# own free-acceleration build-ups approach their level exponentially -
# a single one-pole lag fits his aligned profiles at every speed band
# (comma-four-data/drive-20261209-evening/FREE-ACCEL.md: pooled shape
# RMS 0.096 for the lag vs 0.113 for a cascaded two-pole; the fork's
# step shape scores 0.308). The lag constant grows with onset speed
# (fitted 0.55 / 0.95 / 1.475 s at 2-6 / 6-11 / 11-17 m/s); the table
# below is the fit x 0.8, rounded, which removes the powertrain /
# longcontrol lag (~0.2-0.3 s) already inside his realised-accel fit
# so it is not double-counted on the command. Above 20 m/s the table
# holds the 11-17 value: there are effectively no full free build-ups
# at >= 17 m/s in 372 min of manual data (extrapolation, flagged in
# the design doc). The shaper can only lower or delay a positive
# command - never raise one - and the planner only calls it with no
# lead, a positive command, v_ego >= 2.0 (launch/creep is the launch
# assist's territory), a real set-speed deficit (>= 0.5 m/s) and no
# shouldStop, so the surge pool and all following behaviour are
# excluded by construction, and the step-1 ceiling upstream is
# untouched: this shapes the approach to the level, never the level.
BUILDUP_TAU_BP = [3.0, 8.5, 14.0, 20.0]        # [m/s]
BUILDUP_TAU_VALS = [0.45, 0.75, 1.15, 1.15]    # [s]
# Lead-present rescue scale (2026-12-11, drive-20261211/ANALYSIS.md
# sections 4/7). The table above is Mo's measured NO-LEAD free-accel
# profile; applying it unchanged to a lead-present rescue (2026-12-10)
# stacked a second lag on top of the MPC's own rise: in 9 measured
# pullaway events (route 63) the MPC alone reached +0.2 m/s^2 in a
# median 1.30 s, the final command in 2.75 s (p75 4.90 s) - the
# hesitation Mo reported. Open-loop replay of the recorded chain
# (256.3 s clean pool, crew-fix census): scale 0.7 gives +0.2 median
# 2.25 s (misses the pre-set <=2.2 s), 0.5 gives 2.05 s but command
# steps >0.15 rise 7 -> 8 (1.64 -> 1.87/min; the pre-set "about
# 1.6/min" was already exceeded by the current build, so it is read
# honestly as "no more than current", not quietly widened), and 0.6
# gives 2.10 s (p75 2.55 s) with steps still 7, jerk p95
# 0.311 -> 0.320 and reversals 19 -> 21. All counted steps are
# downward command drops, enlarged because the rise got higher first,
# so the 7-vs-8 margin is one threshold crossing, not proof of zero
# cost. 0.6 keeps 93% of the 0.5 median gain at lower cost.
# Exclusivity, honestly: the tau scale itself only ever applies with
# a lead present (planner sets lead_rescue = bool(lead_one.status)),
# but the build-up state is shared, so a faster rescue rise carries
# into the first no-lead frames after the lead disappears: 70 of 282
# no-lead gate frames in route 63 (3 runs, max +0.0084 m/s^2 at 0.6).
# The no-lead tau, ceiling, rescue cap, closing gain and every
# downward/braking move are untouched.
LEAD_RESCUE_BUILDUP_TAU_SCALE = 0.6


def buildup_tau(v_ego):
  """Free-accel build-up lag constant [s] at v_ego [m/s]."""
  return float(np.interp(v_ego, BUILDUP_TAU_BP, BUILDUP_TAU_VALS))


class FreeAccelBuildup:
  """One-pole build-up lag for positive no-lead commands (型2).
  Rising commands approach through the lag; any downward move passes
  instantly. While the gate is closed the state tracks a command every
  cycle, so engagement never starts from a stale value; with a lead
  present the planner tracks the no-rescue shadow chain's output
  instead of the final command, which keeps the tracked state - and
  so the rise after the lead disappears - independent of the blend
  rescue (G1-BUILD.md section 11)."""
  def __init__(self):
    self.x = 0.0

  def update(self, a_cmd, v_ego, dt, tau_scale=1.0):
    if a_cmd <= self.x:
      self.x = a_cmd
    else:
      tau = buildup_tau(v_ego) * tau_scale
      self.x += (a_cmd - self.x) * (1.0 - math.exp(-dt / tau))
    return self.x

  def track(self, a_cmd):
    self.x = a_cmd
    return a_cmd


# Congestion sync shaping (2026-12-09, additional longitudinal stream 1;
# design and measurements: comma-four-data/drive-20261209-evening/
# CONGESTION-DESIGN.md). In low-speed following the fork answers the
# lead's mid-band wobble (5-12 s period) at about twice Mo's gain
# (measured G 0.76 vs Mo's 0.38, acceleration-domain CSD), while its
# trend following is already close to his (0.86 vs 0.80). A linear
# filter cannot separate bands only ~3x apart without taxing the
# trend, so the shaping is a nonlinear corridor around a slow trend
# of the command itself: deviations within +/-0.15 m/s^2 of the trend
# leak through at 1/4, larger deviations pass with only the corridor
# width as a transient offset (0.15 * (1 - 0.25) = 0.1125 m/s^2,
# decaying with the trend's tau = 3.0 s). A genuine command step
# therefore reaches the car essentially undelayed, while small wobble
# is damped - Mo's "fast but small reaction, full response to real
# movement" shape. The output always lies between the trend and the
# raw command, so the shaping can never exceed the command it was
# given in either direction: the ceiling (item 1), the closing gain
# (item 3) and the close-band cap (item 4) upstream keep their
# guarantees. The regime gate (lead present, v_ego <= 8.0 m/s,
# dRel <= 32 m, gap time < 4.5 s, no shouldStop) is speed-separated
# from the surge pool (>= 40 km/h), so the shaping is structurally
# inert there.
#
# Braking freeze (redesign, CONGESTION-DESIGN.md section 10). The
# first implementation exempted only aLeadK <= -1.0 (bypass +
# re-anchor, as items 3)/4)) and FAILED the G2 guard-window gate:
# the 2026-12-08 morning genuine-braking event builds up and recovers
# through aLeadK in (-1.0, -0.4) at congestion-regime speeds, and the
# corridor's trend lag perturbed exactly those shoulders (59 frames,
# max 0.1125 m/s^2) - weaker on the way in, stronger on the way out.
# The exemption claim "bit-identical by construction" was falsified
# for the shoulders, so the freeze replaces it: whenever aLeadK is
# below -0.4 the corridor is frozen - the output IS the raw command
# and the trend tracks the command frame by frame (which subsumes
# the old <= -1.0 bypass + re-anchor). The freeze releases only after
# aLeadK has recovered above -0.3 for a 0.3 s dwell (hysteresis band
# -0.4..-0.3, so an aLeadK dithering around either threshold cannot
# flap the state), and the release frame itself passes through with
# the trend anchored at the command. Both boundaries are therefore
# bumpless by construction: on every frozen frame and on the release
# frame the output equals the raw command exactly, and the corridor
# resumes from a zero deviation. Regime exit (lead lost / too fast /
# too far / shouldStop) and planner resets clear the freeze with the
# rest of the state.
CONGESTION_MAX_SPEED = 8.0       # [m/s] regime gate: ego speed at/below this
CONGESTION_MAX_D_REL = 32.0      # [m] regime gate: lead distance at/below this
CONGESTION_MAX_GAP_TIME = 4.5    # [s] regime gate: gap time (dRel / max(v_ego, 1)) below this
CONGESTION_ENABLE_DWELL = 0.5    # [s] gate conditions must hold this long before activation
CONGESTION_TREND_TAU = 3.0       # [s] first-order trend lag on the command
CONGESTION_DEADBAND_W = 0.15     # [m/s^2] corridor half-width around the trend
CONGESTION_DEADBAND_LEAK = 0.25  # [-] fraction of an in-corridor deviation that passes
CONGESTION_FREEZE_A_LEAD_K = -0.4        # [m/s^2] freeze entry: aLeadK below this
CONGESTION_FREEZE_RELEASE_A_LEAD_K = -0.3  # [m/s^2] freeze exit needs aLeadK above this
CONGESTION_FREEZE_RELEASE_DWELL = 0.3      # [s] ... sustained this long


class CongestionSyncShaping:
  """Congestion sync shaping (stateful, one instance per planner).
  See the section header above and CONGESTION-DESIGN.md.

  update() is called once per planner cycle with the command after
  items 1-4 and returns the shaped command. While the regime gate is
  closed the command passes through untouched and no state is kept
  (the trend is re-initialised on the next activation, so engagement
  is bumpless). While shouldStop stands the stop logic owns the
  regime: the gate stays closed and the shaping is frozen out. While
  the braking freeze is latched (aLeadK < -0.4, release above -0.3
  after a dwell) the command passes through untouched and the trend
  tracks it, so genuine-braking build-ups, cores and recoveries are
  all bit-identical."""

  def __init__(self):
    self.reset()

  def reset(self):
    self._trend = None      # trend of the command [m/s^2], None while inactive
    self._dwell = 0.0       # [s] regime conditions continuously satisfied
    self._active = False
    self._frozen = False    # braking freeze latched (aLeadK < -0.4 seen)
    self._freeze_release = 0.0  # [s] aLeadK continuously above the release level

  @property
  def active(self):
    return self._active

  @property
  def frozen(self):
    return self._frozen

  def update(self, a_cmd, dt, lead_status, v_ego, d_rel, a_lead_k, should_stop):
    gap_time = d_rel / max(v_ego, 1.0)
    gate_open = (lead_status and v_ego <= CONGESTION_MAX_SPEED and d_rel <= CONGESTION_MAX_D_REL
                 and gap_time < CONGESTION_MAX_GAP_TIME and not should_stop)
    if not gate_open:
      # Lead lost / too fast / too far / stopping: release immediately
      # and keep no state, exactly as the design specifies.
      self.reset()
      return a_cmd

    self._dwell += dt

    # (dwell sums dt in floating point: 10 x 0.05 lands a hair under
    # 0.5, hence the nanosecond-scale tolerance on the comparison)
    dwell_met = self._dwell >= CONGESTION_ENABLE_DWELL - 1e-9

    # Braking freeze: latch below -0.4 (this subsumes the genuine-
    # braking core at aLeadK <= -1.0), release only above -0.3 held
    # for the release dwell. The band between the two levels is the
    # hysteresis: while frozen, any frame at/below -0.3 restarts the
    # release count, so threshold dithering cannot flap the state.
    if a_lead_k < CONGESTION_FREEZE_A_LEAD_K:
      self._frozen = True
      self._freeze_release = 0.0
    elif self._frozen:
      if a_lead_k > CONGESTION_FREEZE_RELEASE_A_LEAD_K:
        self._freeze_release += dt
        if self._freeze_release >= CONGESTION_FREEZE_RELEASE_DWELL - 1e-9:
          self._frozen = False
          self._freeze_release = 0.0
          # Release frame: pass through with the trend anchored at
          # the command, exactly like activation - the corridor
          # resumes next frame from a zero deviation.
          if dwell_met:
            self._active = True
            self._trend = a_cmd
          return a_cmd
      else:
        self._freeze_release = 0.0

    if self._frozen:
      # Frozen: the output is the raw command and the trend tracks it
      # frame by frame, so the state is continuous across the exit
      # boundary (no stale-trend step when the corridor resumes).
      if dwell_met:
        self._active = True
        self._trend = a_cmd
      return a_cmd

    if not self._active:
      if not dwell_met:
        return a_cmd
      # Activation: initialise the trend at the current command, so
      # this frame's output equals the command (bumpless).
      self._active = True
      self._trend = a_cmd
      return a_cmd

    # Corridor around the trend: the trend tracks the command with a
    # first-order lag (same discretisation as the design's fit), small
    # deviations leak at CONGESTION_DEADBAND_LEAK, large ones pass
    # with only the corridor width held back.
    self._trend += (dt / (CONGESTION_TREND_TAU + dt)) * (a_cmd - self._trend)
    dev = a_cmd - self._trend
    if abs(dev) <= CONGESTION_DEADBAND_W:
      dev_out = CONGESTION_DEADBAND_LEAK * dev
    else:
      dev_out = (1.0 if dev > 0.0 else -1.0) * (CONGESTION_DEADBAND_LEAK * CONGESTION_DEADBAND_W
                                                + abs(dev) - CONGESTION_DEADBAND_W)
    return self._trend + dev_out


# Brake-onset shaping, round 2 (2026-12-09, additional longitudinal
# stream 2; design, round-1 failure analysis and measurements:
# comma-four-data/drive-20261209-evening/BRAKE-ONSET.md sections 6-7).
# Round 1 (a coast floor + proportional ramp triggered at the -0.30
# crossing) passed every safety gate but failed its purpose: the
# peak jerk of a gentle onset sits one phase earlier than the
# trigger, in the single-frame step with which the command leaves
# its positive plateau (route 54 event 1: +0.079 -> +0.011 in one
# frame, jerk 1.37 m/s^2/s, while the zero crossing itself is
# gentle), and on slow seep-in onsets the floor + ramp only delayed
# the build-up (t90 1.7 -> 2.25 s). Round 2 therefore shapes the
# step itself: a release line out = max(cmd, prev_out - J*dt) that
# caps the command's downward jerk at ONSET_JERK_DOWN (0.60, Mo's
# measured onset class ~0.52) from the first steep frame on.
#
# The release line is a hold, and a hold is only safe if it engages
# on real onsets: in following, the raw command is a jittery pulse
# signal whose downward edges are dither, not onsets (the fix-1
# lesson), and every ungated variant measured here raised the
# following-pool reversal rate (14.9 -> 15.6..20.2 /min) with
# hundreds of touched frames. Engagement therefore requires ALL of:
# a sustained positive plateau (cmd >= +0.03 for >= 0.4 s - event 1
# sat at +0.065..+0.079 for seconds), a descent beginning inside
# that plateau (a >= 0.045 single-frame drop, or the zero crossing
# itself, remembered for 0.2 s), and the planner's own look-ahead
# confirming a real onset: the minimum of the MPC accel trajectory
# at/below ONSET_TRAJ_CONFIRM. On route 54 the trajectory minimum
# at event 1's step frame is -0.813 while all 20 plateau+steep
# points that do NOT develop into an onset sit at >= -0.302 - a
# clean separation (with an n=1 caveat on the positive side, see
# BRAKE-ONSET.md section 7). With the gate, the whole route's
# footprint is 24 frames around the one genuine steep onset.
#
# While engaged the output never goes below the raw command (this
# stage never deepens), and a descent gentler than the cap - a
# seep-in onset - passes bit-identical by construction, so round
# 1's double-delay cannot recur. Engagement ends by catch-up (the
# output equals the command for ONSET_CATCHUP_TIME) or after
# ONSET_MAX_ENGAGE_S. The genuine-braking family ends it too, but
# through a blend, not round 1's instant release (which stepped
# the output by 0.62 in one frame, jerk ~12): the held offset is
# released at ONSET_RELEASE_JERK, so no single-frame step exists
# anywhere, entries included - the same boundary-continuous
# discipline as the congestion freeze. The blend triggers are the
# family exemptions (lead genuinely braking aLeadK <= -1.0,
# command <= -1.5, shouldStop) plus the shoulder aLeadK <= -0.4
# (the congestion freeze's level): if the lead starts braking for
# real while an onset is being shaped, the shaping gets out of the
# way within a few frames instead of sitting on the build-up.
ONSET_PLATEAU_LEVEL = 0.03       # [m/s^2] plateau: command at/above this
ONSET_PLATEAU_TIME = 0.4         # [s] ... sustained this long arms an onset
ONSET_STEEP_DROP = 0.045         # [m/s^2] single-frame drop that starts a descent
ONSET_TRAJ_CONFIRM = -0.50       # [m/s^2] MPC trajectory min at/below this confirms
ONSET_DESCENT_MEMORY = 0.2       # [s] a begun descent stays engageable this long
ONSET_JERK_DOWN = 0.60           # [m/s^2/s] downward jerk cap while engaged
ONSET_RELEASE_JERK = 2.0         # [m/s^2/s] exemption blend-out rate
ONSET_CATCHUP_TIME = 0.3         # [s] output == command this long ends engagement
ONSET_MAX_ENGAGE_S = 3.0         # [s] hard cap on one engagement
ONSET_SHOULDER_A_LEAD_K = -0.4   # aLeadK at/below this blends out (freeze level)
ONSET_GENUINE_A_LEAD_K = -1.0    # aLeadK at/below this blends out (as items 3)/4))
ONSET_STRONG_COMMAND = -1.5      # [m/s^2] commands at/below this blend out


class BrakeOnsetShaper:
  """Stateful brake-onset shaping (round 2). The planner owns one
  instance, steps it once per cycle with the post-congestion
  command, and calls reset() whenever the planner state resets (or
  e2e is inactive), so no state is ever carried across engagements.

  update(cmd, dt, lead_status, a_lead_k, should_stop, traj_min):
  traj_min is the minimum of the planner's current MPC accel
  trajectory [m/s^2] - its own look-ahead, used only as the onset
  confirmation. It defaults to +inf (no look-ahead available: the
  stage can then never confirm an onset and stays inert, which is
  also how the offline guard-window replay treats the classic-
  recorded exp grids). Returns the shaped command, always >= cmd."""

  def __init__(self):
    self.reset()

  def reset(self):
    self._engaged = False
    self._releasing = False
    self._prev_out = None
    self._prev_cmd = None
    self._caught = 0.0
    self._plateau_t = 0.0
    self._engaged_t = 0.0
    self._descent_t = float('inf')

  @property
  def engaged(self):
    return self._engaged

  @property
  def releasing(self):
    return self._releasing

  def _release_frame(self, cmd, dt):
    # Blend the held offset out at ONSET_RELEASE_JERK; the frame the
    # line reaches the command, the stage disengages completely.
    out = max(cmd, self._prev_out - ONSET_RELEASE_JERK * dt)
    if out <= cmd:
      self._releasing = False
      self._engaged = False
      out = cmd
    self._prev_out = out
    self._prev_cmd = cmd
    self._plateau_t = dt if cmd >= ONSET_PLATEAU_LEVEL else 0.0
    self._descent_t = float('inf')
    return out

  def update(self, cmd, dt, lead_status, a_lead_k, should_stop, traj_min=float('inf')):
    cmd = float(cmd)
    if self._prev_out is None:
      self._prev_out = cmd
      self._prev_cmd = cmd
      self._plateau_t = dt if cmd >= ONSET_PLATEAU_LEVEL else 0.0
      return cmd

    hard_exempt = (lead_status and a_lead_k <= ONSET_GENUINE_A_LEAD_K) \
      or cmd <= ONSET_STRONG_COMMAND or should_stop
    if self._engaged and not self._releasing:
      if hard_exempt or (lead_status and a_lead_k <= ONSET_SHOULDER_A_LEAD_K) \
          or self._engaged_t > ONSET_MAX_ENGAGE_S:
        self._releasing = True
    if self._releasing:
      return self._release_frame(cmd, dt)
    if hard_exempt:
      self._prev_out = cmd
      self._prev_cmd = cmd
      self._plateau_t = dt if cmd >= ONSET_PLATEAU_LEVEL else 0.0
      self._descent_t = float('inf')
      return cmd

    if not self._engaged:
      plateau_ok = self._plateau_t >= ONSET_PLATEAU_TIME - 1e-9
      steep = plateau_ok and (self._prev_cmd - cmd) >= ONSET_STEEP_DROP \
        and self._prev_cmd >= ONSET_PLATEAU_LEVEL
      crossing = plateau_ok and self._prev_cmd > 0.0 and cmd <= 0.0
      if steep or crossing:
        self._descent_t = 0.0
      else:
        self._descent_t += dt
      if self._descent_t <= ONSET_DESCENT_MEMORY and traj_min <= ONSET_TRAJ_CONFIRM:
        self._engaged = True
        self._caught = 0.0
        self._engaged_t = 0.0
        self._descent_t = float('inf')
      else:
        self._plateau_t = self._plateau_t + dt if cmd >= ONSET_PLATEAU_LEVEL else 0.0
        self._prev_out = cmd
        self._prev_cmd = cmd
        return cmd

    self._engaged_t += dt
    out = max(cmd, self._prev_out - ONSET_JERK_DOWN * dt)
    if out == cmd:
      self._caught += dt
      if self._caught >= ONSET_CATCHUP_TIME - 1e-9:
        self._engaged = False
        self._plateau_t = 0.0
    else:
      self._caught = 0.0
    self._plateau_t = self._plateau_t + dt if cmd >= ONSET_PLATEAU_LEVEL else 0.0
    self._prev_out = out
    self._prev_cmd = cmd
    return out
