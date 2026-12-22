import math

# Muse Pilot X (2026-12-18): band-limited centre-pull, ported alone from
# the current Muse Pilot's e2e lateral shaping (round 4,
# selfdrive/controls/lib/e2e_lateral_shaping.py at mp-nbox-202612,
# commits 6411c5608 + d4097a64d lineage). The math, constants and gate
# semantics below are verbatim from that production code; only the
# round-3 fast-component damping and the G2 lane guard are left out
# (see LATERAL-TOPPING-PREP-20261218.md for the split and reasons).
#
# What this does: when the model path sits slowly shifted away from the
# perceived lane centre (wander / offset dwell at periods >= ~25 s), a
# small curvature bias nudges it back. Two cascaded one-poles
# (tau = 4.0 s each) band-limit the correction so it cannot act on the
# sway band or faster; a +-0.09 m deadband, a +-0.12 m authority cap at
# the 10 m lookahead, a centre-stability gate (an unstable perceived
# centre disables the pull and cuts the applied bias at once), a slew
# limit on the applied bias, and the caller's gates (lane guard ok,
# v >= PULL_MIN_SPEED with the authority ramped up to full at
# PULL_FULL_SPEED, no driver steering / lane change) bound it further.
# The bias is added to the desired curvature after
# update_desired_curvature, exactly where the current fork adds its
# shaping after clip_curvature; every downstream limit (lateral
# accel / jerk / curvature in the torque controller path and the panda
# safety limits) is unchanged and still applies after it.
#
# Nothing here runs unless controlsd's gate is open (N-BOX +
# LatCenterPullEnabled param, default "0"); with the gate closed the
# caller resets the state and passes the curvature through untouched.

CURV_SMOOTH_TAU = 0.5    # [s] smoothing of |curvature| feeding the fade
FADE_LO = 7.0e-4         # [1/m] shaping fully open at/below this smoothed |curvature|
FADE_HI = 2.0e-3         # [1/m] shaping fully closed at/above this smoothed |curvature|
SETTLE_TIME = 1.0        # [s] pull stays off this long after a freeze ends
PULL_LOOKAHEAD = 10.0    # [m] lookahead of path_deviation_and_guard and of the centre-pull
PROB_MIN = 0.5           # both ego lane-line probabilities must exceed this
WIDTH0_RANGE = (2.0, 5.5)    # [m] plausible lane width at 0 m
WIDTH10_RANGE = (2.4, 5.0)   # [m] plausible lane width at 10 m
WIDTH_STEP_MAX = 1.2         # [m] |width(10 m) - width(0 m)|, rejects forks/merges
PULL_TAU = 4.0               # [s] per-pole tau of the two-pole band limit on dev (per-pole corner ~0.04 Hz)
DC_TAU = 45.0                # [s] time constant of the steady-component (DC) pole
DC_DEADBAND = 0.02           # [m] deadband for the DC component only
DC_DECAY_TAU_UNSTAB = 8.0    # [s] lp decay while centre is unstable (redraw class)
DC_DECAY_TAU_NOGATE = 15.0   # [s] lp decay while stable but pull not permitted
PULL_DEADBAND = 0.09         # [m] filtered offset below this commands no pull
PULL_CAP = 0.12              # [m] max offset correction applied at the lookahead
CENTRE_STAB_TAU = 5.0        # [s] EW time constant of the perceived-centre mean/variance
CENTRE_STD_MAX = 0.18        # [m] centre EW std above this disables the pull (Ebina cluster: 0.22-0.33)
CENTRE_STD_REENABLE = 0.15   # [m] centre EW std below this re-enables it (normal driving: <= 0.14)
PULL_ENV_IN_TAU = 10.0       # [s] pull envelope ramp-in
PULL_ENV_OUT_TAU = 2.0       # [s] pull envelope ramp-out
PULL_MIN_SPEED = 50.0 / 3.6  # [m/s] the pull's gate opens at/above this speed (widened 2026-12-19, plan D)
PULL_FULL_SPEED = 80.0 / 3.6  # [m/s] at/above this speed the pull has full authority, exactly as before;
                             # between PULL_MIN_SPEED and here the authority ramps linearly from 0
                             # (the 50-80 km/h band was where the current fork's counterfactual
                             # showed the pull swinging to its cap, so it enters with reduced,
                             # speed-proportional authority instead of the full step)
PULL_SLEW = 2.5e-4           # [1/m/s] slew-rate limit of the applied pull bias while active
PULL_SLEW_OUT = 1.0e-3       # [1/m/s] faster unwind while the gate is closed (see e2e_pull_update)
FREEZE_TORQUE_MIN = 1700.0   # [raw counts] v6 caller gate: steeringPressed only
                             # freezes the pull when the driver torque is at least
                             # this large. 2026-12-22 evening route measurement:
                             # |torque| while NOT pressed maxed at 598 (the
                             # interface's own pressed threshold sits ~650-700),
                             # pressed-time p50 was 1148 (hands-resting reaction
                             # to the system's own steering), band p99 was 2027.
                             # 1700 keeps only genuine-grab-class torque (~top
                             # 5%) as a freeze; lane changes still freeze via
                             # laneChangeState regardless of torque.
FREEZE_WIPE_TIME = 2.5       # [s] v6: a freeze (incl. settle) shorter than this holds the
                             # learned state (EPS-torque chatter class, 2026-12-22 route:
                             # raw episodes median 0.58 s); a longer one wipes it
                             # (genuine lane change / sustained driver steering class).
FREEZE_HOLD_TIME = 0.5       # [s] caller-side freeze persistence: the raw driver-steering /
                             # lane-change condition must hold continuously this long before
                             # it freezes the pull (candidate L3, 2026-12-19; see controlsd.
                             # On the 2026-12-18 evening drive the raw flag flickered at a
                             # ~0.4 s median episode and was asserted ~69% of the >=80 km/h
                             # lat-active time, zeroing the envelope on every flicker.)


def initial_state():
  # (abs_curv_smooth, settle_timer, pull_state)
  # pull_state = (lp1, lp2, env, centre_mean, centre_var, centre_stable, bias_out)
  return (0.0, 0.0, (0.0, 0.0, 0.0, 0.0, 0.0, True, 0.0, 0.0, 0.0))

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

def e2e_pull_update(pull_state, dev, centre, pull_ok, frozen_eff, fade, dt, fade_learn=None):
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
  lp1, lp2, env, c_mean, c_var, stable, out, lp_dc, frz_t = pull_state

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
  if fade_learn is None:
    fade_learn = fade

  # Learning: two cascaded one-poles on dev, at a rate scaled by the
  # curvature fade, only while active. Otherwise the poles hold.
  if active and fade > 0.0 and math.isfinite(dev):
    a_p = 1.0 - math.exp(-dt * fade_learn / PULL_TAU)
    lp1 += (dev - lp1) * a_p
    lp2 += (lp1 - lp2) * a_p
    a_dc = 1.0 - math.exp(-dt * fade_learn / DC_TAU)
    lp_dc += (dev - lp_dc) * a_dc

  wiped = False
  if frozen_eff:
    frz_t += dt
    if frz_t >= FREEZE_WIPE_TIME:
      lp1 = 0.0
      lp2 = 0.0
      lp_dc = 0.0
      wiped = True
  else:
    frz_t = 0.0
    if not active:
      td = DC_DECAY_TAU_UNSTAB if not stable else DC_DECAY_TAU_NOGATE
      dk = math.exp(-dt / td)
      lp1 *= dk
      lp2 *= dk
      lp_dc *= dk

  # Envelope: ramps in slowly while active, out faster when not; a
  # freeze zeroes it so the re-engagement after the settle is gradual.
  if frozen_eff:
    if wiped:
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
  if frozen_eff or env <= 0.0 or not stable:
    out = 0.0
  else:
    s_lp2 = lp2 if lp_dc >= 0.0 else -lp2
    eff_dc = lp_dc * min(max(s_lp2 / DC_DEADBAND, 0.0), 1.0)
    ex_dc = math.copysign(max(0.0, abs(eff_dc) - DC_DEADBAND), eff_dc)
    lp_ac = lp2 - eff_dc
    ex_ac = math.copysign(max(0.0, abs(lp_ac) - PULL_DEADBAND), lp_ac)
    corr = min(max(ex_dc + ex_ac, -PULL_CAP), PULL_CAP)
    target = -corr * (2.0 / (PULL_LOOKAHEAD * PULL_LOOKAHEAD)) * fade * env
    step = (PULL_SLEW if active else PULL_SLEW_OUT) * dt
    out += min(max(target - out, -step), step)
  return (lp1, lp2, env, c_mean, c_var, stable, out, lp_dc, frz_t), out

def centre_pull_update(state, kappa_in, dev, centre, pull_ok, frozen, dt, v_ego=None):
  """One step of the centre-pull alone. Mirrors the pull half of the
  current fork's e2e_lateral_update: the curvature fade and the freeze
  settle are computed exactly as there, then e2e_pull_update produces
  the bias that is added to kappa_in. Pure function of its inputs.

  state = (abs_curv_smooth, settle_timer, pull_state)
  kappa_in: desired curvature after update_desired_curvature [1/m]
  dev / centre: from path_deviation_and_guard; pull_ok: the pull's
    gate composed by the caller (guard AND v >= PULL_MIN_SPEED).
  frozen: driver steering or lane change - the applied bias is cut
    immediately, the envelope zeroed, and the pull stays off for
    SETTLE_TIME afterwards.
  v_ego: ego speed [m/s] for the speed-authority ramp (plan D,
    2026-12-19). The ramp multiplies the curvature fade, so it throttles
    both the learning rate and the applied bias through the existing
    path - no new action route. v_ego=None (the default) means a ramp
    of exactly 1.0, bit-identical to the pre-widening behaviour; at
    v >= PULL_FULL_SPEED the ramp is also exactly 1.0.
  Returns (new_state, kappa_out)."""
  abs_curv_smooth, settle_timer, pull_state = state

  abs_curv_smooth += (abs(kappa_in) - abs_curv_smooth) * (1.0 - math.exp(-dt / CURV_SMOOTH_TAU))
  fade = min(max((FADE_HI - abs_curv_smooth) / (FADE_HI - FADE_LO), 0.0), 1.0)
  fade_curve = fade
  if v_ego is not None:
    fade *= min(max((v_ego - PULL_MIN_SPEED) / (PULL_FULL_SPEED - PULL_MIN_SPEED), 0.0), 1.0)

  if frozen:
    settle_timer = SETTLE_TIME
  elif settle_timer > 0.0:
    settle_timer = max(0.0, settle_timer - dt)
  frozen_eff = frozen or settle_timer > 0.0

  pull_state, bias = e2e_pull_update(pull_state, dev, centre, pull_ok, frozen_eff, fade, dt, fade_learn=fade_curve)
  return (abs_curv_smooth, settle_timer, pull_state), kappa_in + bias
