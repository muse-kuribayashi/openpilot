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
PULL_MIN_SPEED = 80.0 / 3.6  # [m/s] the pull acts only at/above this speed (highway band)
PULL_SLEW = 2.5e-4           # [1/m/s] slew-rate limit of the applied pull bias while active
PULL_SLEW_OUT = 1.0e-3       # [1/m/s] faster unwind while the gate is closed (see e2e_pull_update)


def initial_state():
  # (abs_curv_smooth, kappa_lp, settle_timer, pull_state)
  # pull_state = (lp1, lp2, env, centre_mean, centre_var, centre_stable, bias_out)
  return (0.0, 0.0, 0.0, (0.0, 0.0, 0.0, 0.0, 0.0, True, 0.0))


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
  """One step of the band-limited centre-pull (round 4). Pure function,
  also used standalone by the offline counterfactual harness.

  pull_state = (lp1, lp2, env, centre_mean, centre_var, centre_stable,
                bias_out)
  dev: path - perceived centre at the lookahead [m] (NaN if unusable)
  centre: perceived centre at the lookahead [m] (NaN if unusable)
  pull_ok: the pull's gate - the lane guard from
    path_deviation_and_guard AND v >= PULL_MIN_SPEED, composed by the
    caller (the damping's guard semantics stay untouched)
  frozen_eff: driver steering / lane change, or the settle after them
  fade: curvature fade in [0, 1] from the damping path
  Returns (new_pull_state, bias) with bias the curvature offset [1/m]
  to add to the (damped) desired curvature."""
  lp1, lp2, env, c_mean, c_var, stable, out = pull_state

  # Centre stability: exponentially-weighted mean/variance of the
  # perceived centre. Updated whenever the centre is finite; a re-draw
  # (Ebina signature) spikes the std within seconds. The gate latches
  # with hysteresis so a borderline centre cannot chatter it.
  if math.isfinite(centre):
    a_s = 1.0 - math.exp(-dt / CENTRE_STAB_TAU)
    delta = centre - c_mean
    c_mean += a_s * delta
    c_var = (1.0 - a_s) * (c_var + a_s * delta * delta)
    c_std = math.sqrt(max(c_var, 0.0))
    if c_std > CENTRE_STD_MAX:
      stable = False
    elif c_std < CENTRE_STD_REENABLE:
      stable = True
  else:
    stable = False

  active = pull_ok and stable and not frozen_eff

  # Learning: two cascaded one-poles on dev, at a rate scaled by the
  # curvature fade, only while active. Otherwise the poles hold.
  if active and fade > 0.0 and math.isfinite(dev):
    a_p = 1.0 - math.exp(-dt * fade / PULL_TAU)
    lp1 += (dev - lp1) * a_p
    lp2 += (lp1 - lp2) * a_p

  # Envelope: ramps in slowly while active, out faster when not; a
  # freeze zeroes it so the re-engagement after the settle is gradual.
  if frozen_eff:
    env = 0.0
  else:
    tau_env = PULL_ENV_IN_TAU if active else PULL_ENV_OUT_TAU
    env += ((1.0 if active else 0.0) - env) * (1.0 - math.exp(-dt / tau_env))

  # Applied bias: the deadbanded, capped correction, tracked through
  # a slew-rate limit. It is cut immediately - no slew - when the
  # envelope is gone (freeze) or when the centre is unstable: an
  # Ebina-type re-draw never inherits a stale correction while its
  # centre cannot be trusted. While the gate is closed the output
  # unwinds at the faster PULL_SLEW_OUT: on tonight's route a slow
  # tail below the speed floor (bias built at >= 80 km/h decaying
  # through 69-80 km/h) was the only source of added reversal-proxy
  # counts in the city/suburban target band, and a gate that flickers
  # should sag the authority, not hold it.
  if env <= 0.0 or not stable:
    out = 0.0
  else:
    excess = math.copysign(max(0.0, abs(lp2) - PULL_DEADBAND), lp2)
    corr = min(max(excess, -PULL_CAP), PULL_CAP)
    target = -corr * (2.0 / (PULL_LOOKAHEAD * PULL_LOOKAHEAD)) * fade * env
    step = (PULL_SLEW if active else PULL_SLEW_OUT) * dt
    out += min(max(target - out, -step), step)
  return (lp1, lp2, env, c_mean, c_var, stable, out), out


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

  abs_curv_smooth += (abs(kappa_in) - abs_curv_smooth) * (1.0 - math.exp(-dt / CURV_SMOOTH_TAU))
  fade = min(max((FADE_HI - abs_curv_smooth) / (FADE_HI - FADE_LO), 0.0), 1.0)

  if frozen:
    settle_timer = SETTLE_TIME
  elif settle_timer > 0.0:
    settle_timer = max(0.0, settle_timer - dt)
  frozen_eff = frozen or settle_timer > 0.0

  # Fast-component damping: split the command, scale only the fast residue.
  kappa_lp += (kappa_in - kappa_lp) * (1.0 - math.exp(-dt / LP_TAU))
  alpha = 1.0 if frozen_eff else 1.0 - (1.0 - ALPHA_MIN) * fade
  kappa_out = kappa_lp + alpha * (kappa_in - kappa_lp)

  pull_state, bias = e2e_pull_update(pull_state, dev, centre, pull_ok, frozen_eff, fade, dt)
  kappa_out += bias

  return (abs_curv_smooth, kappa_lp, settle_timer, pull_state), kappa_out
