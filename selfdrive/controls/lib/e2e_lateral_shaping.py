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
# dev / guard_ok are still accepted (and controlsd still computes them
# via path_deviation_and_guard below) to keep the controlsd interface and
# the offline replay harness identical to rounds 1-2, but the
# damping-only shape does not consume them: with no pull there is nothing
# for the lane geometry to gate, and engaging/disengaging the damping on
# guard flicker would itself inject transients. Nothing here ever runs
# on the classic path: controlsd only calls this while the e2e gate is
# open, and resets the state otherwise.

LP_TAU = 0.8             # [s] one-pole split for the fast component (corner ~0.2 Hz, top of the sway band)
ALPHA_MIN = 0.55         # fast-component scale on straights (alpha -> 1.0 in curves)
CURV_SMOOTH_TAU = 0.5    # [s] smoothing of |curvature| feeding the fade
FADE_LO = 7.0e-4         # [1/m] shaping fully open at/below this smoothed |curvature|
FADE_HI = 2.0e-3         # [1/m] shaping fully closed at/above this smoothed |curvature|
SETTLE_TIME = 1.0        # [s] damping stays off this long after a freeze ends
PULL_LOOKAHEAD = 10.0    # [m] lookahead of path_deviation_and_guard (interface compat)
PROB_MIN = 0.5           # both ego lane-line probabilities must exceed this
WIDTH0_RANGE = (2.0, 5.5)    # [m] plausible lane width at 0 m
WIDTH10_RANGE = (2.4, 5.0)   # [m] plausible lane width at 10 m
WIDTH_STEP_MAX = 1.2         # [m] |width(10 m) - width(0 m)|, rejects forks/merges


def initial_state():
  # (abs_curv_smooth, kappa_lp, settle_timer)
  return (0.0, 0.0, 0.0)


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
  lookahead, plus the guard, computed from the live model exactly as in
  the offline verification. Returns (dev, guard_ok); dev is NaN when the
  lane geometry is unusable. Kept for the controlsd interface and the
  replay harness; the damping-only shaping does not consume the result."""
  dev = float('nan')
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
      dev = path_10 - (y1_10 + y2_10) / 2.0
  guard_ok = (lat_active and probs_ok and width_ok and math.isfinite(dev) and
              not standstill and v_ego > 0.5)
  return dev, guard_ok


def e2e_lateral_update(state, kappa_in, dev, guard_ok, frozen, dt):
  """One step of the e2e lateral shaping (damping only, round 3). Pure
  function of its inputs so the exact production math can be replayed
  offline against logged data.

  state = (abs_curv_smooth, kappa_lp, settle_timer)
  kappa_in: desired curvature after clip_curvature [1/m]
  dev / guard_ok: accepted for interface compatibility with rounds 1-2
    (see module header); not consumed by the damping-only shape.
  frozen: driver steering or lane change - damping disengages (the
    command passes through exactly) and stays off for SETTLE_TIME after.
  Returns (new_state, kappa_out)."""
  abs_curv_smooth, kappa_lp, settle_timer = state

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

  return (abs_curv_smooth, kappa_lp, settle_timer), kappa_out
