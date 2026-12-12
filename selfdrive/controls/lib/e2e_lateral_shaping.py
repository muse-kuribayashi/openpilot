import math

# local mod (2026-12-09): N-BOX only - e2e (Experimental Mode) lateral shaping.
#
# Design source: Mo's measured manual lateral signature
# (comma-four-data/mo-driving-model/LATERAL-SIGNATURE.md):
#   - No habitual lateral offset exists in his manual driving (median
#     -0.016 m, route-to-route spread is lane-model artefact).
#   - His deadbanded steering sign-reversal rate on straights is ~6/min
#     (median) vs ~15/min for the assisted stack he rejected; his |dkappa|
#     p95 at 0.1 s steps is 4.3e-4 1/m. The damping below targets that
#     order of command quietness.
#   - His sway band (period 5-25 s) RMS is 0.057 m in the city and
#     0.077 m in the suburbs (offline-undecidable for this shaping, see
#     REBUILD-20261209/E2E-LATERAL.md; the decidable targets are the
#     command-side reversal rate and |dkappa| p95).
#
# Round 3 (2026-12-09, Mo's choice): DAMPING ONLY. The centre-pull
# component of rounds 1-2 was removed entirely: two independent replay
# harnesses (command-side counterfactual and production-identical
# closed-loop) both showed the pull worsening the steering reversal rate
# (pooled 2.81 -> 3.18 and 3.41 -> 3.57 /min) - its slow feedback added
# zero crossings and a low-frequency oscillation component, in a regime
# where the classic command is already quieter than Mo's manual driving.
# What remains is a single component, downstream of clip_curvature in
# controlsd and active only while the caller-side gate (N-BOX +
# Experimental Mode, DEC semantics mirrored from
# LongitudinalPlanner.is_e2e) is open:
#   Fast-component damping: the desired curvature is split by a one-pole
#   low-pass (tau = 0.8 s); the fast residue is scaled by alpha = 0.55 on
#   straights, fading back to 1.0 as the smoothed |curvature| grows, so
#   genuine curve commands pass through untouched.
#
# The curvature fade (fully open <= 7e-4, fully closed >= 2e-3, on the
# 0.5 s-smoothed |desired curvature|) is wider than the retired classic
# anchor's (which closed at 5.33e-4) because Mo's ideal includes tracing
# gentle curves, but it still closes well before tight curves.
#
# Freezes (alpha forced to 1.0, i.e. the command passes through exactly):
# driver steering intervention and lane change in progress, plus a 1 s
# settle after either ends, so the shaping never fights the driver and
# never re-engages with a step.
#
# Round 4 (2026-12-09 night, Mo's approval): a BAND-LIMITED gentle
# centre-pull is added alongside the round-3 damping, aimed at the
# highway wander / offset-dwell measured on route 54 the same night
# (drive-20261209-evening/LAT-DIAGNOSIS.md). That diagnosis showed the
# wander energy sits at periods >= 25 s (< 0.04 Hz), far from the
# reversal band, and that the bias episodes are the model path sitting
# parallel-shifted against the perceived centre (the car follows the
# path faithfully). The rounds 1-2 pull failed because it smoothed dev
# with a single tau = 3.5 s pole (gain ~0.41 at 0.1 Hz, ~0.22 at
# 0.2 Hz), importing sway-band content into the command. This pull is
# built to not repeat that:
#   - Two cascaded one-poles, tau = 4.0 s each (per-pole corner
#     ~0.04 Hz): combined gain 0.50 at 0.04 Hz, 0.14 at 0.1 Hz,
#     0.04 at 0.2 Hz - it acts on the >25 s band only. At the 25-30 s
#     band edge the causal lag is ~90 degrees, so the correction is
#     in quadrature there (measured: <= +4% offset RMS at a
#     cap-saturating amplitude, zero at realistic amplitudes); the
#     genuine correction is at >= 45 s (RMS ratio 0.96 / 0.85 / 0.68
#     at 45 / 60 / 90 s), where tonight's wander energy sits.
#   - Deadband +-0.09 m on the filtered offset (the diagnosis'
#     +-0.08-0.10 m range): the normal wobble of the centre estimate
#     commands nothing.
#   - Authority cap: the offset correction at the lookahead never
#     exceeds +-0.12 m (diagnosis range +-0.10-0.15 m; the middle-low
#     pick, because the pull target is the *perceived* centre, part of
#     whose motion may be perception error).
#   - Centre-stability gate: an exponentially-weighted std of the
#     perceived centre at the lookahead (tau = 5 s) must stay
#     <= 0.18 m, with hysteresis (re-enable below 0.15 m) so a centre
#     hovering at the boundary cannot chatter the gate. The Ebina
#     re-draw cluster measured 0.22-0.33 m vs 0.05-0.14 m in normal
#     driving - both thresholds sit inside that measured gap - so an
#     unstable centre stops the learning and collapses the pull
#     envelope: the pull disables itself exactly in the situation
#     where the centre cannot be trusted. Lane-probability collapse
#     is already covered by the guard in path_deviation_and_guard
#     (probs > 0.5 required).
#   - Learning happens only while the guard holds, the centre is
#     stable, the driver is not intervening, and at a rate scaled by
#     the curvature fade (round-1 style); the bias is multiplied by
#     the same fade, so curve-entry transients see little authority
#     and tight curves none. The envelope ramps in over ~10 s and out
#     over ~2 s; a freeze cuts the bias immediately and zeroes the
#     envelope, so re-engagement after a freeze + settle is gradual.
#   - Highway band only (pull_ok additionally requires v >= 80 km/h,
#     composed by the caller): the pull's targets - wander, dwell,
#     the pre-registered A/B yardsticks - are highway phenomena. On
#     tonight's route the counterfactual at 50-80 km/h chased scene
#     oscillation instead (bias swinging the full +-cap within
#     minutes) and added reversal-proxy counts (suburban bias-active
#     sections 4 -> 14), while at >= 80 km/h the reversal proxy was
#     unchanged (0.72 -> 0.72 /min). Below 80 km/h the pull is inert
#     and the build is the round-3 damping alone.
#   - The applied bias is slew-rate limited to 2.5e-4 /s while
#     active (a full-cap swing takes ~10 s), capping its 0.1 s-step
#     |dkappa| contribution at 2.5e-5, the order of the highway
#     command's own p95; typical corrections (0.05-0.11 m at
#     45-60 s periods) need 1.4-2.7e-4 /s and pass essentially
#     unclipped. While the gate is closed it unwinds faster
#     (1.0e-3 /s): a slow decay tail below the speed floor was the
#     only source of added reversal-proxy counts in the target band
#     on tonight's route. A centre-stability trip cuts the applied
#     bias immediately (the envelope still decays normally), so an
#     Ebina-type re-draw never inherits a stale correction while
#     the centre is untrusted.
# The damping still does not consume dev / guard_ok (engaging it on
# guard flicker would inject transients, round-3 reasoning); only the
# pull does. Sway improvement itself is NOT offline-judgeable (rounds
# 1-3): the verdict is the on-road A/B against the pre-registered
# metrics in LAT-DIAGNOSIS.md section 4. Nothing here ever runs on the
# classic path: controlsd only calls this while the e2e gate is open,
# and resets the state otherwise.

LP_TAU = 0.8             # [s] one-pole split for the fast component (corner ~0.2 Hz, top of the sway band)
ALPHA_MIN = 0.55         # fast-component scale on straights (alpha -> 1.0 in curves)
CURV_SMOOTH_TAU = 0.5    # [s] smoothing of |curvature| feeding the fade
FADE_LO = 7.0e-4         # [1/m] shaping fully open at/below this smoothed |curvature|
FADE_HI = 2.0e-3         # [1/m] shaping fully closed at/above this smoothed |curvature|
SETTLE_TIME = 1.0        # [s] damping stays off this long after a freeze ends
PULL_LOOKAHEAD = 10.0    # [m] lookahead of path_deviation_and_guard and of the centre-pull
PROB_MIN = 0.5           # both ego lane-line probabilities must exceed this
WIDTH0_RANGE = (2.0, 5.5)    # [m] plausible lane width at 0 m
WIDTH10_RANGE = (2.4, 5.0)   # [m] plausible lane width at 10 m
WIDTH_STEP_MAX = 1.2         # [m] |width(10 m) - width(0 m)|, rejects forks/merges
PULL_TAU = 4.0               # [s] per-pole tau of the two-pole band limit on dev (per-pole corner ~0.04 Hz)
PULL_DEADBAND = 0.09         # [m] filtered offset below this commands no pull
PULL_CAP = 0.12              # [m] max offset correction applied at the lookahead
CENTRE_STAB_TAU = 5.0        # [s] EW time constant of the perceived-centre mean/variance
CENTRE_STD_MAX = 0.18        # [m] centre EW std above this disables the pull (Ebina cluster: 0.22-0.33)
CENTRE_STD_REENABLE = 0.15   # [m] centre EW std below this re-enables it (normal driving: <= 0.14)
PULL_ENV_IN_TAU = 10.0       # [s] pull envelope ramp-in
PULL_ENV_OUT_TAU = 2.0       # [s] pull envelope ramp-out
PULL_MIN_SPEED = 60.0 / 3.6  # [m/s] the pull acts only at/above this speed (highway band)
PULL_SLEW = 2.5e-4           # [1/m/s] slew-rate limit of the applied pull bias while active
PULL_SLEW_OUT = 1.0e-3       # [1/m/s] faster unwind while the gate is closed (see e2e_pull_update)
# 2026-12-10 route 61/54 evidence: the round-4 pull above was exactly 0.0
# over the whole 18:43-18:54 highway window (v>=80 km/h only, centre-std
# gate tripped by ordinary curve transitions, two tau=4 s poles). The
# dangerous 18:48:41-18:50:30 oscillation (8.4 s, latOff RMS 0.378 m,
# +0.92/-0.76 m, lane probs median 0.96) was the model command itself
# not centring; steering tracked it (best lag 0.1 s). Replacement is a
# small-authority PD on the same dev, capped at 1/16 of the old pull's
# curvature cap: sign verified from logs (y+ = right, dev>0 = path right
# of centre, so the correction is negative curvature).
PULL_PD_TAU = 1.2            # [s] one-pole on dev
PULL_PD_RATE_TAU = 0.8       # [s] one-pole on dev rate
# Route63 straight >=60 filtered deviation median was -0.109 m, right at the
# old 0.10 m deadband edge, so typical offset got almost no P term. 0.07 adds
# at most Kp*0.03 = 0.06e-4 1/m before fade/env/cap; cap, fade and gates are
# unchanged. Closed-loop improvement is not yet proven on the car.
PULL_PD_DEADBAND = 0.07      # [m]
PULL_PD_KP = 2.0e-4          # [1/m per m]
PULL_PD_KD = 4.0e-4          # [1/m per m/s]
PULL_PD_CAP = 1.5e-4         # [1/m] hard authority cap (old pull: 2.4e-3)
PULL_PD_ENV_IN_TAU = 2.0     # [s]
PULL_PD_ENV_OUT_TAU = 0.7    # [s]
# 2026-12-11 route 6b: the remaining gentle-curve offset is path-side
# (dev at 10 m tracks the actual offset, corr 0.98-0.99; actual vs desired
# curvature error ~0), but the shared damping fade removed most of the PD
# exactly there (fade median 0.20 in the -0.40 m R~570 m episode, applied
# |bias| 0.11e-4 vs 0.66e-4 unfaded; gentle >=60 km/h |lat|>0.2 m: 0.19 vs
# 0.52e-4). The PD therefore gets its own fade start, while the zero point
# stays FADE_HI: tight curves (>= 2.0e-3 1/m) still get exactly no pull,
# the damping fade, cap, gains, deadband and all gates are unchanged, and
# straights (already fade 1.0) are untouched.
PULL_PD_FADE_LO = 1.3e-3     # [1/m] PD pull fully open at/below this smoothed |curvature| (zero at FADE_HI)


def initial_state():
  # (abs_curv_smooth, kappa_lp, settle_timer, pull_state)
  # pull_state = (lp1, lp2, env, centre_mean, centre_var, centre_stable, bias_out)
  # abs_curv_smooth = NaN marks the damping filters unseeded: controlsd
  # resets to this state on every gate-closed frame (and boots from it),
  # so e2e_lateral_update seeds them on the live command on the first
  # gate-open frame instead of stepping toward zero (see there).
  return (float('nan'), 0.0, 0.0, (0.0, 0.0, 0.0, 0.0, 0.0, True, 0.0))


def _interp_y(xs, ys, xq):
  # Linear interpolation of a model XY curve at xq. NaN when the curve is unusable.
  if len(xs) < 2 or len(xs) != len(ys):
    return float('nan')
  if xq <= xs[0]:
    return float(ys[0])
  for i in range(1, len(xs)):
    if xq <= xs[i]:
      if xs[i] <= xs[i - 1]:
        return float(ys[i])
      return float(ys[i - 1] + (ys[i] - ys[i - 1]) * (xq - xs[i - 1]) / (xs[i] - xs[i - 1]))
  return float(ys[-1])


def path_deviation_and_guard(model_v2, lat_active, standstill, v_ego):
  """Deviation of the model path from the perceived lane centre at the
  lookahead, the perceived centre itself, plus the guard, computed from
  the live model exactly as in the offline verification. Returns
  (dev, centre, guard_ok); dev and centre are NaN when the lane
  geometry is unusable. The round-3 damping does not consume the
  result; the round-4 centre-pull does (centre feeds its stability
  gate)."""
  dev = float('nan')
  centre = float('nan')
  probs_ok = False
  width_ok = False
  if len(model_v2.laneLineProbs) >= 3:
    probs_ok = model_v2.laneLineProbs[1] > PROB_MIN and model_v2.laneLineProbs[2] > PROB_MIN
  if len(model_v2.laneLines) >= 3:
    ll1, ll2 = model_v2.laneLines[1], model_v2.laneLines[2]
    y1_0, y2_0 = _interp_y(ll1.x, ll1.y, 0.0), _interp_y(ll2.x, ll2.y, 0.0)
    y1_10, y2_10 = _interp_y(ll1.x, ll1.y, PULL_LOOKAHEAD), _interp_y(ll2.x, ll2.y, PULL_LOOKAHEAD)
    path_10 = _interp_y(model_v2.position.x, model_v2.position.y, PULL_LOOKAHEAD)
    if all(math.isfinite(v) for v in (y1_0, y2_0, y1_10, y2_10, path_10)):
      w0, w10 = abs(y1_0 - y2_0), abs(y1_10 - y2_10)
      width_ok = (WIDTH0_RANGE[0] <= w0 <= WIDTH0_RANGE[1] and
                  WIDTH10_RANGE[0] <= w10 <= WIDTH10_RANGE[1] and
                  abs(w10 - w0) <= WIDTH_STEP_MAX)
      centre = (y1_10 + y2_10) / 2.0
      dev = path_10 - centre
  guard_ok = (lat_active and probs_ok and width_ok and math.isfinite(dev) and
              not standstill and v_ego > 0.5)
  return dev, centre, guard_ok


def e2e_pull_update(pull_state, dev, centre, pull_ok, frozen_eff, fade, dt):
  """Small-authority PD centre-pull (2026-12-10, see PULL_PD_* notes).
  pull_state = (dev_filt, rate_filt, env, centre_mean, centre_var,
                stable, bias_out); the centre statistics are kept for
  state-shape compatibility but no longer gate the pull - the std gate
  tripped on ordinary curve transitions and made the round-4 pull
  exactly inert on route 61. Lane probability / width guarding is in
  pull_ok (path_deviation_and_guard), driver/lane-change freezes cut
  the bias immediately, and the curvature fade removes authority in
  tight curves. Returns (new_pull_state, bias [1/m])."""
  ef, rf, env, c_mean, c_var, stable, out = pull_state
  if math.isfinite(centre):
    a_s = 1.0 - math.exp(-dt / CENTRE_STAB_TAU)
    delta = centre - c_mean
    c_mean += a_s * delta
    c_var = (1.0 - a_s) * (c_var + a_s * delta * delta)
    stable = math.sqrt(max(c_var, 0.0)) <= CENTRE_STD_MAX
  active = pull_ok and not frozen_eff and math.isfinite(dev)
  if frozen_eff:
    env = 0.0
    rf = 0.0
    if math.isfinite(dev):
      ef = dev
    out = 0.0
    return (ef, rf, env, c_mean, c_var, stable, out), out
  if active:
    prev = ef
    ef += (dev - ef) * (1.0 - math.exp(-dt / PULL_PD_TAU))
    rate = (ef - prev) / dt if dt > 0 else 0.0
    rf += (rate - rf) * (1.0 - math.exp(-dt / PULL_PD_RATE_TAU))
    env += (1.0 - env) * (1.0 - math.exp(-dt / PULL_PD_ENV_IN_TAU))
  else:
    env += (0.0 - env) * (1.0 - math.exp(-dt / PULL_PD_ENV_OUT_TAU))
    rf += (0.0 - rf) * (1.0 - math.exp(-dt / PULL_PD_ENV_OUT_TAU))
  excess = math.copysign(max(0.0, abs(ef) - PULL_PD_DEADBAND), ef)
  out = -(PULL_PD_KP * excess + PULL_PD_KD * rf) * fade * env
  out = min(max(out, -PULL_PD_CAP), PULL_PD_CAP)
  return (ef, rf, env, c_mean, c_var, stable, out), out


def e2e_lateral_update(state, kappa_in, dev, centre, pull_ok, frozen, dt):
  """One step of the e2e lateral shaping (round-3 damping + round-4
  band-limited centre-pull). Pure function of its inputs so the exact
  production math can be replayed offline against logged data.

  state = (abs_curv_smooth, kappa_lp, settle_timer, pull_state)
  kappa_in: desired curvature after clip_curvature [1/m]
  dev / centre: from path_deviation_and_guard; pull_ok: the pull's
    gate composed by the caller (guard AND v >= PULL_MIN_SPEED). The
    damping consumes none of them; the pull does.
  frozen: driver steering or lane change - the damping disengages (the
    command passes through exactly) and stays off for SETTLE_TIME
    after; the pull bias is cut immediately and its envelope zeroed.
  Returns (new_state, kappa_out)."""
  abs_curv_smooth, kappa_lp, settle_timer, pull_state = state

  if not math.isfinite(abs_curv_smooth):
    # First frame after a reset (the Experimental/DEC gate opening, or
    # boot): seed the split filter and the fade smoothing on the live
    # command, the same re-seed the freeze path below does. kappa_in is
    # already clip_curvature-limited against the previous (raw) command,
    # so the old zero state - first output ~0.556x the input, fade wide
    # open even in a tight curve - was a step downstream of that rate
    # limit. The pull state stays zeroed: its envelope ramps in from 0.
    abs_curv_smooth = abs(kappa_in)
    kappa_lp = kappa_in

  abs_curv_smooth += (abs(kappa_in) - abs_curv_smooth) * (1.0 - math.exp(-dt / CURV_SMOOTH_TAU))
  fade = min(max((FADE_HI - abs_curv_smooth) / (FADE_HI - FADE_LO), 0.0), 1.0)

  if frozen:
    settle_timer = SETTLE_TIME
  elif settle_timer > 0.0:
    settle_timer = max(0.0, settle_timer - dt)
  frozen_eff = frozen or settle_timer > 0.0

  # Fast-component damping: split the command, scale only the fast residue.
  kappa_lp += (kappa_in - kappa_lp) * (1.0 - math.exp(-dt / LP_TAU))
  if frozen_eff:
    # While the damping is disengaged (driver steering / lane change and
    # the settle after it), keep the split filter on the live command.
    # Otherwise kappa_lp lags kappa_in through the freeze and the alpha
    # switch at settle expiry applies that stale residue in one 10 ms
    # frame, downstream of clip_curvature's rate limit (measured
    # 2026-12-12, routes 6c-70: steps up to 6.97e-4 1/m, 1.16x the clip
    # frame limit, with PID torque jumping e.g. +0.04 -> -1.00).
    # The pull already re-seeds its filter the same way when frozen.
    kappa_lp = kappa_in
  alpha = 1.0 if frozen_eff else 1.0 - (1.0 - ALPHA_MIN) * fade
  kappa_out = kappa_lp + alpha * (kappa_in - kappa_lp)

  # PD pull fade: later start than the damping fade, same zero at FADE_HI.
  pull_fade = min(max((FADE_HI - abs_curv_smooth) / (FADE_HI - PULL_PD_FADE_LO), 0.0), 1.0)
  pull_state, bias = e2e_pull_update(pull_state, dev, centre, pull_ok, frozen_eff, pull_fade, dt)
  kappa_out += bias

  return (abs_curv_smooth, kappa_lp, settle_timer, pull_state), kappa_out


# ---------------------------------------------------------------------------
# G2 lane-perception guard (2026-12-09 night, Mo's approval with the
# design's recommended defaults; design + detector counterfactual in
# comma-four-data/drive-20261209-evening/G2-GUARD-DESIGN.md).
#
# Purpose, exactly one failure mode: the Ebina event of 2026-12-09
# 20:00:51-20:02:20. Both ego lane-line probabilities collapsed (min
# 0.02); when perception recovered it re-drew the lane pair shifted by
# ~1.1 m, and the car faithfully followed the wrong centre for a 78 s /
# 1,950 m core (latOff median +0.73 m) with latActive never dropping
# and no departure warning - the existing safety nets do not see this
# failure mode at all. The guard detects "re-acquisition onto a centre
# that disagrees with the pre-collapse geometry" and stops the blind
# following: the lateral target switches to the frozen pre-collapse
# reference centre, commands clamped to the pre-collapse 5 s command
# envelope, with a dedicated voice alert.
#
# Detector (streaming form of the design's counterfactual detector;
# the constants are the design's, unchanged):
#   - A reference offset (median latOff = -centre(0 m) over confident
#     samples, pmin >= 0.70 with latActive, in the 8 s before the
#     collapse) is kept while perception is confident.
#   - ARM: pmin < 0.30 sustained >= 0.4 s, with a reference present,
#     median speed over the collapse >= 25 km/h and latActive >= 90%
#     over the collapse.
#   - Re-acquisition: pmin >= 0.70 sustained 1.0 s within 20 s.
#   - FIRE at the first of re-acquisition +4/+5/+6 s where all hold:
#     |settled offset| >= 0.50 m, |settled - reference| >= 0.55 m, no
#     driver steering since the collapse, < 0.5 s of blinker in the
#     settled window, latActive >= 90% since the collapse, and >= 60%
#     of samples since re-acquisition at pmin >= 0.5. The settled
#     offset is the median latOff over pmin >= 0.5 samples from
#     re-acquisition +1 s to the decision point.
#   - After a FIRE, collapses starting within 60 s of the
#     re-acquisition are the same episode and do not re-arm.
# Clean recoveries onto the same lane pair (route 54, 19:52) fail the
# two geometry conditions by a wide margin, and ordinary lane changes
# and curves never arm (no probability collapse) - see the design doc
# section 2.3 for the separation logic.
#
# Response (design section 3, approved defaults):
#   - HOLD (10 s): follow the frozen reference centre. The correction
#     is the curvature that cancels the measured centre jump at the
#     10 m lookahead (same point-match as the centre-pull), and the
#     resulting command is clamped to the pre-collapse 5 s command
#     envelope, so the guard can never command a steering motion the
#     car was not already making before the collapse. One alert.
#   - Exits, always, in priority order: driver steering or blinker
#     releases instantly (the guard always loses to the driver);
#     disengagement ends the episode; re-validation (live centre back
#     within 0.30 m of the frozen reference for 5 s - the dwell was
#     raised from the design's 2 s after the route-54 replay showed
#     the wrong centre itself wobbling through the band for 2.95 s
#     mid-event; see G2-GUARD-BUILD.md) blends back to live
#     perception over 1.5 s.
#   - DECAY (10-15 s, if unresolved): the guard's authority over the
#     live command decays 1.0 -> 0.25 while the reference hold
#     continues; alerts repeat. The reduced authority (0.25) is held
#     until a forced smooth hand-back blends it to zero over
#     27-30 s. Past 30 s total the guard no longer touches the
#     command (a perception that stays stable, confident and
#     self-consistent that long is more likely a real lane
#     reconfiguration than a stuck glitch, and frozen-geometry
#     extrapolation risk dominates), but the alert keeps repeating
#     until the driver steers, changes lanes, disengages, or
#     perception re-validates.
#   - No longitudinal coupling in v1 (approved default).
#
# CAVEAT - ONE POSITIVE SAMPLE: the detector constants were measured
# on exactly one positive event (Ebina, 2026-12-09). The separation
# margins against every other logged event are measured and wide, but
# generalisation to a second, different event is UNPROVEN. The
# constants are a measured starting point, not a statistical
# guarantee. Treat any future fire or near-miss as new evidence and
# re-measure before retuning.
#
# The guard lives on the same foundation as the rest of the e2e
# lateral shaping: controlsd only calls it inside the N-BOX +
# Experimental Mode gate (DEC on disables it, like the shaping), the
# classic path never enters, and the E2eLaneGuard param (default on)
# disables it immediately when set off. Its state is reset whenever
# the gate is closed.

GUARD_P_CONF = 0.70          # confident perception (reference / re-acquisition)
GUARD_P_ARM = 0.30           # probability collapse threshold
GUARD_ARM_DUR = 0.4          # [s] below GUARD_P_ARM to arm
GUARD_REF_BACK = 8.0         # [s] reference look-back window
GUARD_REF_MIN_CONF = 1.5     # [s] of confident samples required for a reference
GUARD_REC_SUSTAIN = 1.0      # [s] at >= GUARD_P_CONF to declare re-acquisition
GUARD_REC_TIMEOUT = 20.0     # [s] after the collapse to wait for re-acquisition
GUARD_EVAL_START = 1.0       # settled window starts re-acquisition + this
GUARD_EVAL_ENDS = (4.0, 5.0, 6.0)  # [s] sliding decision points after re-acquisition
GUARD_SETTLED_MIN = 0.50     # [m] |settled latOff| required to fire
GUARD_SHIFT_MIN = 0.55       # [m] |settled - reference| required to fire
GUARD_V_MIN = 25.0 / 3.6     # [m/s] median speed over the collapse to arm
GUARD_EPISODE_MERGE = 60.0   # [s] collapses starting within this of a fire's re-acquisition are the same episode
GUARD_ENV_BACK = 5.0         # [s] pre-collapse command envelope window
GUARD_FIT_XS = (0.0, 3.0, 6.0, 10.0, 15.0, 20.0)  # [m] centre-line fit lookaheads
GUARD_FIT_EW_TAU = 1.0       # [s] EW smoothing of the confident centre-line fit
GUARD_HOLD_TIME = 10.0       # [s] full-authority hold after a fire
GUARD_DECAY_TIME = 5.0       # [s] authority decay after the hold (1.0 -> GUARD_AUTHORITY_FLOOR)
GUARD_AUTHORITY_FLOOR = 0.25 # residual authority held until the hand-back
GUARD_HANDBACK_END = 30.0    # [s] total: forced smooth hand-back completes here
GUARD_HANDBACK_TIME = 3.0    # [s] hand-back blend length (ends at GUARD_HANDBACK_END)
GUARD_REVAL_DIST = 0.30      # [m] live centre within this of the reference counts as re-validated
GUARD_REVAL_TIME = 5.0       # [s] of re-validation before the smooth return (design 2 s, raised on replay evidence - see header)
GUARD_REVAL_BLEND = 1.5      # [s] smooth return blend after re-validation
GUARD_ALERT_PULSE = 0.5      # [s] alert request pulse length (soundd plays the phrase to completion)
GUARD_ALERT_PERIOD = 8.0     # [s] alert repeat period while unresolved past the hold (phrase is ~6.3 s)
GUARD_HIST_TIME = 30.0       # [s] of signal history kept (reference + envelope windows, long collapses)


def _solve3(A, b):
  # Solve a 3x3 linear system by Cramer's rule; None when singular.
  (a, b1, c), (d, e, f), (g, h, i) = A
  det = a * (e * i - f * h) - b1 * (d * i - f * g) + c * (d * h - e * g)
  if abs(det) < 1e-12:
    return None
  x = (b[0] * (e * i - f * h) - b1 * (b[1] * i - f * b[2]) + c * (b[1] * h - e * b[2])) / det
  y = (a * (b[1] * i - f * b[2]) - b[0] * (d * i - f * g) + c * (d * b[2] - b[1] * g)) / det
  z = (a * (e * b[2] - b[1] * h) - b1 * (d * b[2] - b[1] * g) + b[0] * (d * h - e * g)) / det
  return (x, y, z)


def _fit_quadratic(xs, ys):
  # Least-squares quadratic y ~ c0 + slope*x + (curv/2)*x^2 over the
  # given points; returns (c0, slope, curv) or None.
  n = len(xs)
  if n < 3:
    if n == 2 and xs[1] > xs[0]:
      slope = (ys[1] - ys[0]) / (xs[1] - xs[0])
      return (float(ys[0]), slope, 0.0)
    return None
  sx = sum(xs)
  sx2 = sum(x * x for x in xs)
  sx3 = sum(x ** 3 for x in xs)
  sx4 = sum(x ** 4 for x in xs)
  sy = sum(ys)
  sxy = sum(x * y for x, y in zip(xs, ys))
  sx2y = sum(x * x * y for x, y in zip(xs, ys))
  sol = _solve3(((n, sx, sx2), (sx, sx2, sx3), (sx2, sx3, sx4)), (sy, sxy, sx2y))
  if sol is None:
    return None
  c0, slope, quad = sol
  return (c0, slope, 2.0 * quad)


def centre_line_fit(model_v2):
  """Quadratic fit of the perceived lane centre (offset, slope,
  curvature) over GUARD_FIT_XS, from modelV2 lane lines exactly as in
  the offline analysis (centre = midpoint of laneLines[1] and [2]).
  Returns (c0, slope, curv) or None when the lane geometry is
  unusable."""
  if len(model_v2.laneLines) < 3:
    return None
  ll1, ll2 = model_v2.laneLines[1], model_v2.laneLines[2]
  ys = []
  for x in GUARD_FIT_XS:
    y1 = _interp_y(ll1.x, ll1.y, x)
    y2 = _interp_y(ll2.x, ll2.y, x)
    if not (math.isfinite(y1) and math.isfinite(y2)):
      return None
    ys.append((y1 + y2) / 2.0)
  w0 = abs(_interp_y(ll1.x, ll1.y, 0.0) - _interp_y(ll2.x, ll2.y, 0.0))
  w10 = abs(_interp_y(ll1.x, ll1.y, PULL_LOOKAHEAD) - _interp_y(ll2.x, ll2.y, PULL_LOOKAHEAD))
  if not (WIDTH0_RANGE[0] <= w0 <= WIDTH0_RANGE[1] and WIDTH10_RANGE[0] <= w10 <= WIDTH10_RANGE[1]):
    return None
  return _fit_quadratic(GUARD_FIT_XS, ys)


def centre_offset(model_v2):
  """Lateral offset of the perceived lane centre at 0 m in the
  detector's sign convention: the negative midpoint of laneLines[1]
  and [2] at x = 0, exactly as the offline analysis extracted it
  (latOff = -c_0). NaN when the lane lines are unusable. This - not
  the quadratic fit's intercept - is the quantity the guard's
  reference / settled / re-validation thresholds were measured on:
  on the Ebina replay the fit intercept extrapolated back to the
  reference within ~3 s of the fire while the raw centre stayed
  shifted for the whole event (see G2-GUARD-BUILD.md)."""
  if len(model_v2.laneLines) < 3:
    return float('nan')
  ll1, ll2 = model_v2.laneLines[1], model_v2.laneLines[2]
  y1 = _interp_y(ll1.x, ll1.y, 0.0)
  y2 = _interp_y(ll2.x, ll2.y, 0.0)
  if not (math.isfinite(y1) and math.isfinite(y2)):
    return float('nan')
  return -(y1 + y2) / 2.0


def _fit_at(fit, x):
  c0, slope, curv = fit
  return c0 + slope * x + 0.5 * curv * x * x


def _median(vals):
  s = sorted(vals)
  n = len(s)
  if n == 0:
    return float('nan')
  return s[n // 2] if n % 2 == 1 else 0.5 * (s[n // 2 - 1] + s[n // 2])


def guard_initial_state():
  return {
    't': 0.0,
    'hist': [],        # (t, lat_off, pmin, lat_act) for the reference window
    'cmd_hist': [],    # (t, kappa) final commands, for the envelope snapshot
    'run': None,       # in-progress probability collapse
    'cands': [],       # armed collapses awaiting re-acquisition / evaluation
    'suppress_until': -1.0,
    'fit_ew': None,    # EW-smoothed confident centre-line fit (the reference geometry)
    'episode': None,   # active response episode
  }


def _guard_new_candidate(state, run):
  """Close out a collapse run: qualify it as an armed candidate using
  the pre-collapse reference, or drop it. Mirrors the design detector's
  arm qualification exactly."""
  t_arm = run['t0']
  ref_vals = [lo for (tt, lo, pm, la) in state['hist']
              if t_arm - GUARD_REF_BACK <= tt <= t_arm - 0.5 and pm >= GUARD_P_CONF and la > 0.5
              and math.isfinite(lo)]
  ref_dur = len(ref_vals) * run['dt']
  if ref_dur < GUARD_REF_MIN_CONF:
    return
  if _median(run['v']) < GUARD_V_MIN:
    return
  if run['lata_sum'] / max(1, run['n']) < 0.9:
    return
  env_vals = [k for (tt, k) in state['cmd_hist'] if t_arm - GUARD_ENV_BACK <= tt <= t_arm]
  env = (min(env_vals), max(env_vals)) if len(env_vals) >= 10 else (-math.inf, math.inf)
  state['cands'].append({
    't_arm': t_arm, 'ref': _median(ref_vals), 'env': env,
    'fit_ref': tuple(state['fit_ew']) if state['fit_ew'] is not None else None,
    't_run_end': state['t'],
    'steer_any': run['steer_any'], 'lata_sum': run['lata_sum'], 'lata_n': run['n'],
    'conf_run': 0.0, 'rec_t': None,
    'blk_time': 0.0, 'ok_n': 0, 'rec_n': 0, 'settled': [],
    'fit_live': None, 'next_eval': 0,
  })


def _guard_fire(state, cand):
  """Start the response episode from a fired candidate."""
  fit_ref = cand['fit_ref']
  fit_live = cand['fit_live']
  kappa_corr = 0.0
  if fit_ref is not None and fit_live is not None:
    jump = _fit_at(fit_live, PULL_LOOKAHEAD) - _fit_at(fit_ref, PULL_LOOKAHEAD)
    kappa_corr = -jump * (2.0 / (PULL_LOOKAHEAD * PULL_LOOKAHEAD))
  state['episode'] = {
    't_fire': state['t'], 'kappa_corr': kappa_corr, 'env': cand['env'],
    'fit_ref': fit_ref, 'ref_off': cand['ref'], 'reval': 0.0, 'blend': None,
  }
  state['suppress_until'] = cand['rec_t'] + GUARD_EPISODE_MERGE
  state['cands'] = [c for c in state['cands'] if c['t_arm'] > state['suppress_until']]


def _guard_authority(elapsed):
  """Authority of the guard over the live command, by time since the
  fire: full through the hold, decaying over the decay window to the
  floor, held at the floor, then the forced hand-back blends it to
  zero, completing at GUARD_HANDBACK_END."""
  if elapsed < GUARD_HOLD_TIME:
    return 1.0
  if elapsed < GUARD_HOLD_TIME + GUARD_DECAY_TIME:
    f = (elapsed - GUARD_HOLD_TIME) / GUARD_DECAY_TIME
    return 1.0 - (1.0 - GUARD_AUTHORITY_FLOOR) * f
  if elapsed < GUARD_HANDBACK_END - GUARD_HANDBACK_TIME:
    return GUARD_AUTHORITY_FLOOR
  if elapsed < GUARD_HANDBACK_END:
    f = (elapsed - (GUARD_HANDBACK_END - GUARD_HANDBACK_TIME)) / GUARD_HANDBACK_TIME
    return GUARD_AUTHORITY_FLOOR * (1.0 - f)
  return 0.0


def e2e_guard_update(state, lat_off, pmin, blinker, steering_pressed, lat_active, v_ego, fit, kappa_live, kappa_cmd_prev, dt):
  """One step of the G2 lane-perception guard. Pure function of its
  inputs so the exact production math can be replayed offline.

  lat_off: -centre(0 m) of the perceived lane [m] (NaN if unusable)
  pmin: min of the two ego lane-line probabilities
  blinker / steering_pressed / lat_active: driver and engagement state
  v_ego: ego speed [m/s]
  fit: centre_line_fit(model_v2) or None
  kappa_live: the shaped desired curvature to guard [1/m]
  kappa_cmd_prev: the final desired curvature actually output on the
    previous frame (buffered for the pre-collapse envelope snapshot)
  Returns (new_state, kappa_out, alert_on). When no episode is active
  kappa_out is kappa_live exactly and alert_on is False."""
  t = state['t'] + dt
  state['t'] = t

  # --- history buffers (reference window + command envelope) ---
  state['hist'].append((t, lat_off, pmin, 1.0 if lat_active else 0.0))
  state['cmd_hist'].append((t, kappa_cmd_prev))
  while state['hist'] and state['hist'][0][0] < t - GUARD_HIST_TIME:
    state['hist'].pop(0)
  while state['cmd_hist'] and state['cmd_hist'][0][0] < t - GUARD_HIST_TIME:
    state['cmd_hist'].pop(0)

  # --- reference geometry: EW of the centre-line fit while perception
  # is confident and nothing is pending. Collapse frames (pmin below
  # the confidence threshold) never update it, and it freezes while a
  # candidate or an episode exists, so the post-recovery (possibly
  # wrong) centre can never leak into the reference. ---
  if fit is not None and pmin >= GUARD_P_CONF and not state['cands'] and state['episode'] is None:
    if state['fit_ew'] is None:
      state['fit_ew'] = tuple(fit)
    else:
      a = 1.0 - math.exp(-dt / GUARD_FIT_EW_TAU)
      state['fit_ew'] = tuple(e + (f - e) * a for e, f in zip(state['fit_ew'], fit))

  # --- collapse run tracking ---
  if pmin < GUARD_P_ARM:
    if state['run'] is None:
      state['run'] = {'t0': t, 'dt': dt, 'v': [], 'lata_sum': 0.0, 'n': 0, 'steer_any': False}
    run = state['run']
    run['v'].append(v_ego)
    run['lata_sum'] += 1.0 if lat_active else 0.0
    run['n'] += 1
    run['steer_any'] = run['steer_any'] or steering_pressed
  elif state['run'] is not None:
    run = state['run']
    state['run'] = None
    if run['n'] * run['dt'] >= GUARD_ARM_DUR and run['t0'] > state['suppress_until']:
      _guard_new_candidate(state, run)

  # --- armed candidates: re-acquisition + evaluation ---
  fired = None
  for cand in list(state['cands']):
    cand['steer_any'] = cand['steer_any'] or steering_pressed
    cand['lata_sum'] += 1.0 if lat_active else 0.0
    cand['lata_n'] += 1
    if cand['rec_t'] is None:
      if pmin >= GUARD_P_CONF:
        cand['conf_run'] += dt
        if cand['conf_run'] >= GUARD_REC_SUSTAIN:
          cand['rec_t'] = t - GUARD_REC_SUSTAIN + dt
      else:
        cand['conf_run'] = 0.0
      if cand['rec_t'] is None and t > cand['t_run_end'] + GUARD_REC_TIMEOUT:
        state['cands'].remove(cand)
      continue
    # evaluation phase
    if fit is not None:
      cand['fit_live'] = tuple(fit)
    cand['rec_n'] += 1
    if pmin >= 0.5:
      cand['ok_n'] += 1
    if t >= cand['rec_t'] + GUARD_EVAL_START:
      if blinker:
        cand['blk_time'] += dt
      if pmin >= 0.5 and math.isfinite(lat_off):
        cand['settled'].append(lat_off)
    if cand['next_eval'] < len(GUARD_EVAL_ENDS) and t >= cand['rec_t'] + GUARD_EVAL_ENDS[cand['next_eval']]:
      settled = _median(cand['settled']) if len(cand['settled']) >= 5 else float('nan')
      shift = settled - cand['ref']
      lata_frac = cand['lata_sum'] / max(1, cand['lata_n'])
      frac_ok = cand['ok_n'] / max(1, cand['rec_n'])
      if (math.isfinite(settled) and abs(settled) >= GUARD_SETTLED_MIN and abs(shift) >= GUARD_SHIFT_MIN
              and not cand['steer_any'] and cand['blk_time'] < 0.5 and lata_frac >= 0.9 and frac_ok >= 0.6):
        fired = cand
        state['cands'].remove(cand)
        break
      cand['next_eval'] += 1
      if cand['next_eval'] >= len(GUARD_EVAL_ENDS):
        state['cands'].remove(cand)
  if fired is not None:
    _guard_fire(state, fired)

  # --- response episode ---
  ep = state['episode']
  if ep is None:
    return state, kappa_live, False

  # Exits that end the episode instantly: the guard always loses to
  # the driver, and to disengagement.
  if steering_pressed or blinker or not lat_active:
    state['episode'] = None
    return state, kappa_live, False

  elapsed = t - ep['t_fire']
  authority = _guard_authority(elapsed)

  # Re-validation: the live centre agrees with the frozen reference
  # again. Judged on lat_off, the same measured quantity the detector
  # fired on - not on the fit intercept (see centre_offset).
  if math.isfinite(lat_off) and abs(lat_off - ep['ref_off']) <= GUARD_REVAL_DIST:
    ep['reval'] += dt
  else:
    ep['reval'] = 0.0
  if ep['reval'] >= GUARD_REVAL_TIME:
    if authority <= 0.0:
      state['episode'] = None
      return state, kappa_live, False
    if ep['blend'] is None:
      ep['blend'] = 0.0
  if ep['blend'] is not None:
    ep['blend'] += dt
    authority *= max(0.0, 1.0 - ep['blend'] / GUARD_REVAL_BLEND)
    if ep['blend'] >= GUARD_REVAL_BLEND:
      state['episode'] = None
      return state, kappa_live, False

  target = min(max(kappa_live + ep['kappa_corr'], ep['env'][0]), ep['env'][1])
  kappa_out = kappa_live + authority * (target - kappa_live)

  # Alert: one pulse at the fire; past the hold, a pulse every
  # GUARD_ALERT_PERIOD while the episode is unresolved (the phrase is
  # ~6.3 s; soundd plays each started phrase to completion).
  if elapsed < GUARD_ALERT_PULSE:
    alert_on = True
  elif elapsed >= GUARD_HOLD_TIME:
    alert_on = (elapsed - GUARD_HOLD_TIME) % GUARD_ALERT_PERIOD < GUARD_ALERT_PULSE
  else:
    alert_on = False
  return state, kappa_out, alert_on
