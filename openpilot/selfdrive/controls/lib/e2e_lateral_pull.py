import math

from openpilot.selfdrive.controls.lib.mpx_tune import tune as _tune

# Muse Pilot X (2026-12-23): v7-fixed candidate for band-limited centre-pull.
#
# Built directly on e2e_lateral_pull_v7_candidate.py after the W2 adversarial
# red-team audit (verdict: ship-with-fixes). Preserves all legacy exported
# constants and public function signatures while closing all 4 holes caught
# by W2:
#   1. CENTRE_NAN_GRACE = 0.25 s (CE-4): brief 1-20 frame centre=NaN dropouts
#      no longer trip stable=False and cause an instant step cut to 0.0.
#   2. NOGATE_GRACE = 0.60 s + PULL_ENV_IN_TAU = 10.0 s (CE-5): brief <=600 ms
#      dashed-line pull_ok dropouts hold poles and envelope instead of
#      bleeding ~84% of DC authority.
#   3. Clamp BOTH lp_dc AND lp_gate to +-DC_STATE_CAP = +-0.14 m (CE-2):
#      completes the windup fix (1.0 -> 0.0 return drops 47.3 s -> 21.8 s;
#      0.40 -> 0.03 >5 cm drops 96.6 s -> 11.1 s).
#   4. Quadratic envelope env_eff = env * env with PULL_ENV_IN_TAU = 10.0 s:
#      gentler post-freeze attack cuts C9 sawtooth 0.55 cm -> 0.15 cm and pushes
#      coupled torque-gate relaxation oscillation out of the 2-5 s band
#      (K=300/500: 5.50/3.82 s -> 8.04/6.20 s; route8c Blk#5 >0.5 cm cuts 11 -> 1).

CURV_SMOOTH_TAU = 0.5    # [s] smoothing of |curvature| feeding the fade
FADE_LO = 7.0e-4         # [1/m] shaping fully open at/below this smoothed |curvature|
FADE_HI = 2.0e-3         # [1/m] shaping fully closed at/above this smoothed |curvature|
DC_FADE_LO = 3.0e-4      # [1/m] v7 (Item 2): DC learning fully open at/below this (R >= 3333 m)
DC_FADE_HI = 1.0e-3      # [1/m] v7 (Item 2): DC learning fully closed at/above this (R <= 1000 m)
SETTLE_TIME = 1.0        # [s] pull stays off this long after a freeze ends
PULL_LOOKAHEAD = 10.0    # [m] lookahead of path_deviation_and_guard and of the centre-pull
PROB_MIN = 0.5           # both ego lane-line probabilities must exceed this
WIDTH0_RANGE = (2.0, 5.5)    # [m] plausible lane width at 0 m
WIDTH10_RANGE = (2.4, 5.0)   # [m] plausible lane width at 10 m
WIDTH_STEP_MAX = 1.2         # [m] |width(10 m) - width(0 m)|, rejects forks/merges
PULL_TAU = 4.0               # [s] per-pole tau of the two-pole band limit on dev (per-pole corner ~0.04 Hz)
DC_TAU = 45.0                # [s] time constant of the steady-component (DC) pole
DC_GATE_TAU = 13.0           # [s] v7: 1-pole passive gate for eff_dc (phase lag < 90 deg, fixes CE-1)
DC_DEADBAND = 0.02           # [m] deadband for the DC component only
DC_GAIN = 0.90               # [-] Drive+5: 0.80 -> 0.90, stronger steady correction (route 94 left-hug 12-13 cm)
DC_CAP = 0.07                # [m] Drive+5: 0.06 -> 0.07 (total PULL_CAP stays 0.12 m)
DC_DECAY_TAU_UNSTAB = 8.0    # [s] lp decay while centre is unstable (redraw class)
DC_DECAY_TAU_NOGATE = 15.0   # [s] lp decay while stable but pull not permitted
PULL_DEADBAND = 0.07         # [m] Drive+5: 0.09 -> 0.07, AC path was mostly dead vs 21 cm weave sigma
PULL_CAP = 0.12              # [m] max offset correction applied at the lookahead
DC_STATE_CAP = PULL_CAP + DC_DEADBAND  # [m] v7-fixed (CE-2): windup clamp on lp_dc AND lp_gate (0.14 m)
CENTRE_STAB_TAU = 5.0        # [s] EW time constant of the perceived-centre mean/variance
CENTRE_STD_MAX = 0.18        # [m] centre EW std above this disables the pull (Ebina cluster: 0.22-0.33)
CENTRE_STD_REENABLE = 0.15   # [m] centre EW std below this re-enables it (normal driving: <= 0.14)
CENTRE_NAN_GRACE = 0.25      # [s] v7-fixed (CE-4): ignore <=250 ms centre=NaN dropouts before tripping unstable
NOGATE_GRACE = 0.60          # [s] v7-fixed (CE-5): hold poles/env during <=600 ms dashed-line pull_ok dropouts
PULL_ENV_IN_TAU = 6.0        # [s] Drive+5: 10 -> 6, env^2 attack starved authority between freezes
PULL_ENV_OUT_TAU = 2.0       # [s] pull envelope ramp-out
PULL_MIN_SPEED = 50.0 / 3.6  # [m/s] the pull's gate opens at/above this speed (widened 2026-12-19, plan D)
PULL_FULL_SPEED = 70.0 / 3.6  # [m/s] Drive+6: 80 -> 70, full authority at commute highway speed (Neon deep analysis: 65-75 km/h left-hug residual was ramp-starved at 0.667)
PULL_SLEW = 2.5e-4           # [1/m/s] slew-rate limit of the applied pull bias while active
PULL_SLEW_OUT = 1.0e-3       # [1/m/s] faster unwind while the gate or fade is closed
FREEZE_SLEW_OUT = 3.0e-3     # [1/m/s] Drive+6: 2.0 -> 3.0e-3 per Neon replay (cap bias zeroes in 0.40 s, jerk 4.15 -> 1.41 m/s^3)
FREEZE_WIPE_TIME = 2.5       # [s] freeze (incl. settle) shorter than this holds learned poles (env still zeroes)
FREEZE_HOLD_TIME = 0.25      # [s] Drive+5: 0.5 -> 0.25; torque gate already filters resting hands, cut sooner on real grabs
FREEZE_TORQUE_MIN = 1850.0   # [raw counts] Drive+7: 1700 -> 1850; with the 0.25 s debounce the freeze duty replayed at 21.2% (route94), 1850 restores ~12% (Neon round-4)


def initial_state():
  # (abs_curv_smooth, settle_timer, pull_state)
  # pull_state = (lp1, lp2, env, c_mean, c_var, stable, out, lp_dc, frz_t, lp_gate, nan_t, nogate_t)
  return (0.0, 0.0, (0.0, 0.0, 0.0, 0.0, 0.0, True, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0))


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
  geometry is unusable."""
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


def e2e_pull_update(pull_state, dev, centre, pull_ok, frozen_eff, fade, dt, fade_learn=None, fade_dc=None):
  """One step of the v7-fixed band-limited centre-pull. Pure function,
  also used standalone by the offline counterfactual harness.

  pull_state = (lp1, lp2, env, c_mean, c_var, stable, out, lp_dc, frz_t, lp_gate, nan_t, nogate_t)
  dev: path - perceived centre at the lookahead [m] (NaN if unusable)
  centre: perceived centre at the lookahead [m] (NaN if unusable)
  pull_ok: lane guard AND v >= PULL_MIN_SPEED, composed by the caller
  frozen_eff: driver steering / lane change, or the settle after them
  fade: curvature * speed fade in [0, 1] applied to output
  fade_learn: curvature fade in [0, 1] applied to lp1/lp2/lp_gate learning
  fade_dc: narrower DC curvature fade in [0, 1] applied to lp_dc learning
  Returns (new_pull_state, bias) with bias the curvature offset [1/m]."""
  lp1, lp2, env, c_mean, c_var, stable, out, lp_dc, frz_t, lp_gate, nan_t, nogate_t = pull_state

  # Centre stability (Fix 1 / CE-4): brief centre=NaN dropouts (< CENTRE_NAN_GRACE)
  # hold the previous stability latch instead of cutting out to 0.0 instantaneously.
  if math.isfinite(centre):
    nan_t = 0.0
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
    nan_t += dt
    if nan_t >= CENTRE_NAN_GRACE:
      stable = False

  active = pull_ok and stable and not frozen_eff
  if pull_ok:
    nogate_t = 0.0
  else:
    nogate_t += dt
  brief_dropout = (not pull_ok) and stable and (not frozen_eff) and (nogate_t <= NOGATE_GRACE)

  if fade_learn is None:
    fade_learn = fade
  if fade_dc is None:
    fade_dc = fade_learn

  # Learning (Fix 3 / CE-2): clamp BOTH lp_dc AND lp_gate to +-DC_STATE_CAP (+-0.14 m)
  # so sustained wide offsets cannot leave a stale windup inside the passive gate.
  if active and fade > 0.0 and math.isfinite(dev):
    a_p = 1.0 - math.exp(-dt * fade_learn / _tune("PullTau"))
    lp1 += (dev - lp1) * a_p
    lp2 += (lp1 - lp2) * a_p
    a_g = 1.0 - math.exp(-dt * fade_learn / DC_GATE_TAU)
    lp_gate = min(max(lp_gate + (dev - lp_gate) * a_g, -DC_STATE_CAP), DC_STATE_CAP)
    if fade_dc > 0.0:
      a_dc = 1.0 - math.exp(-dt * fade_dc / DC_TAU)
      lp_dc = min(max(lp_dc + (dev - lp_dc) * a_dc, -DC_STATE_CAP), DC_STATE_CAP)

  # Freeze / inactive decay (Fix 2 / CE-5):
  # Short freezes (< FREEZE_WIPE_TIME) hold learned poles while zeroing env = 0.0.
  # Brief dashed-line pull_ok dropouts (<= NOGATE_GRACE) hold poles and env.
  if frozen_eff:
    frz_t += dt
    if frz_t >= FREEZE_WIPE_TIME:
      lp1 = 0.0
      lp2 = 0.0
      lp_dc = 0.0
      lp_gate = 0.0
    env = 0.0
  else:
    frz_t = 0.0
    if not active and not brief_dropout:
      td = DC_DECAY_TAU_UNSTAB if not stable else DC_DECAY_TAU_NOGATE
      dk = math.exp(-dt / td)
      lp1 *= dk
      lp2 *= dk
      lp_dc *= dk
      lp_gate *= dk
    if not brief_dropout:
      tau_env = _tune("PullEnvInTau") if active else PULL_ENV_OUT_TAU
      env += ((1.0 if active else 0.0) - env) * (1.0 - math.exp(-dt / tau_env))

  # Applied bias (Fix 4 / quadratic envelope env*env):
  # Immediate zero on freeze / empty envelope / unstable centre.
  # Otherwise apply passive 1-pole DC gate, conservative DC authority,
  # same-sign phantom-free AC subtraction, quadratic envelope attack, and
  # fast unwind when inactive (beyond brief_dropout) or faded out (CE-3).
  if frozen_eff or not stable or env <= 0.0:
    # Drive+5/G1: shape the freeze and unstable-centre cuts (Neon round-7: not-stable instant zero was a 0.69 m/s^2 worst-case step). The bias used to step to zero in one
    # frame when the freeze fired (route 94 snap steps); slew it out fast
    # instead so the wheel is not kicked, while still yielding to the
    # driver within ~0.25 s at typical bias magnitudes.
    step = FREEZE_SLEW_OUT * dt
    out += min(max(0.0 - out, -step), step)
  else:
    s_gate = lp_gate if lp_dc >= 0.0 else -lp_gate
    eff_dc = math.copysign(min(abs(lp_dc), max(0.0, s_gate)), lp_dc)
    ex_dc_raw = math.copysign(max(0.0, abs(eff_dc) - DC_DEADBAND), eff_dc)
    _dc_cap = _tune("DcCap")
    ex_dc = min(max(ex_dc_raw * _tune("DcGain"), -_dc_cap), _dc_cap)
    s_lp2 = lp2 if lp_dc >= 0.0 else -lp2
    dc_for_ac = math.copysign(min(abs(eff_dc), max(0.0, s_lp2)), lp_dc)
    lp_ac = lp2 - dc_for_ac
    ex_ac = math.copysign(max(0.0, abs(lp_ac) - _tune("PullDeadband")), lp_ac)
    _pull_cap = _tune("PullCap")
    corr = min(max(ex_dc + ex_ac, -_pull_cap), _pull_cap)
    env_eff = env * env
    target = -corr * (2.0 / (PULL_LOOKAHEAD * PULL_LOOKAHEAD)) * fade * env_eff
    unwinding = ((not active) and (not brief_dropout)) or (fade <= 0.0)
    step = (PULL_SLEW_OUT if unwinding else PULL_SLEW) * dt
    out += min(max(target - out, -step), step)
  return (lp1, lp2, env, c_mean, c_var, stable, out, lp_dc, frz_t, lp_gate, nan_t, nogate_t), out


def centre_pull_update(state, kappa_in, dev, centre, pull_ok, frozen, dt, v_ego=None):
  """One step of the v7-fixed centre-pull alone. Pure function of its inputs.

  state = (abs_curv_smooth, settle_timer, pull_state)
  kappa_in: desired curvature after update_desired_curvature [1/m]
  dev / centre: from path_deviation_and_guard; pull_ok: caller gate
  frozen: driver steering or lane change
  v_ego: ego speed [m/s] for the speed-authority ramp (None => 1.0)
  Returns (new_state, kappa_out)."""
  abs_curv_smooth, settle_timer, pull_state = state

  abs_curv_smooth += (abs(kappa_in) - abs_curv_smooth) * (1.0 - math.exp(-dt / CURV_SMOOTH_TAU))
  fade_curve = min(max((FADE_HI - abs_curv_smooth) / (FADE_HI - FADE_LO), 0.0), 1.0)
  fade_dc = min(max((DC_FADE_HI - abs_curv_smooth) / (DC_FADE_HI - DC_FADE_LO), 0.0), 1.0)
  fade = fade_curve
  if v_ego is not None:
    fade *= min(max((v_ego - _tune("PullMinSpeedKph") / 3.6) / ((_tune("PullFullSpeedKph") - _tune("PullMinSpeedKph")) / 3.6), 0.0), 1.0)

  if frozen:
    settle_timer = SETTLE_TIME
  elif settle_timer > 0.0:
    settle_timer = max(0.0, settle_timer - dt)
  frozen_eff = frozen or settle_timer > 0.0

  pull_state, bias = e2e_pull_update(pull_state, dev, centre, pull_ok, frozen_eff, fade, dt,
                                     fade_learn=fade_curve, fade_dc=fade_dc)
  return (abs_curv_smooth, settle_timer, pull_state), kappa_in + bias
