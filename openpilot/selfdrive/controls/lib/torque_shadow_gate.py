"""Pre-flight shadow gate before ever switching N-BOX from LatControlPID to LatControlTorque.

Evaluates lateralTorqueParameters (torqued) samples offline; fails closed on low
useParams, left/right curve imbalance, non-finite values, or missing friction.
"""
import math
import numpy as np

MIN_VALID_SAMPLES = 3000
MIN_USE_PARAMS_FRAC = 0.80
MIN_FRICTION = 0.01
MAX_ABS_OFFSET = 0.10
MAX_OFFSET_STD = 0.05
MIN_SIDE_FRAC = 0.30


def evaluate_torque_readiness(samples: list[dict]) -> tuple[bool, list[str], dict]:
  """Each sample dict: use_params(bool), factor, offset, friction, ay."""
  reasons: list[str] = []
  n_total = len(samples)
  if n_total == 0:
    return False, ["no_samples"], {"n_total": 0, "n_valid": 0}

  use_cnt = 0
  factors, offsets, frictions, ays = [], [], [], []
  for s in samples:
    if bool(s.get("use_params", False)):
      use_cnt += 1
      f = float(s.get("factor", float("nan")))
      o = float(s.get("offset", float("nan")))
      fr = float(s.get("friction", float("nan")))
      ay = float(s.get("ay", 0.0))
      if all(math.isfinite(v) for v in (f, o, fr, ay)):
        factors.append(f)
        offsets.append(o)
        frictions.append(fr)
        ays.append(ay)

  use_frac = use_cnt / n_total
  n_valid = len(factors)
  if n_valid < MIN_VALID_SAMPLES:
    reasons.append(f"insufficient_valid_samples:{n_valid}<{MIN_VALID_SAMPLES}")
  if use_frac < MIN_USE_PARAMS_FRAC:
    reasons.append(f"low_use_params:{use_frac:.3f}<{MIN_USE_PARAMS_FRAC}")
  if not factors:
    return False, reasons, {"n_total": n_total, "n_valid": 0, "use_frac": round(use_frac, 4)}

  f_med = float(np.median(factors))
  o_med = float(np.median(offsets))
  o_std = float(np.std(offsets))
  fr_med = float(np.median(frictions))
  ay_arr = np.asarray(ays, dtype=float)
  curve_mask = np.abs(ay_arr) >= 0.3
  n_curve = int(np.sum(curve_mask))
  left_frac = float(np.sum(ay_arr <= -0.3) / n_curve) if n_curve > 0 else 0.0
  right_frac = float(np.sum(ay_arr >= 0.3) / n_curve) if n_curve > 0 else 0.0

  if f_med <= 0.0:
    reasons.append(f"invalid_lat_accel_factor:{f_med:.4f}")
  if fr_med < MIN_FRICTION:
    reasons.append(f"low_friction:{fr_med:.4f}<{MIN_FRICTION}")
  if abs(o_med) > MAX_ABS_OFFSET:
    reasons.append(f"high_offset_bias:{o_med:+.4f}")
  if o_std > MAX_OFFSET_STD:
    reasons.append(f"unstable_offset_std:{o_std:.4f}>{MAX_OFFSET_STD}")
  if n_curve == 0 or left_frac < MIN_SIDE_FRAC or right_frac < MIN_SIDE_FRAC:
    reasons.append(f"lr_imbalance:L={left_frac:.2f},R={right_frac:.2f}")

  stats = {
    "n_total": n_total,
    "n_valid": n_valid,
    "use_frac": round(use_frac, 4),
    "factor_med": round(f_med, 4),
    "offset_med": round(o_med, 4),
    "offset_std": round(o_std, 4),
    "friction_med": round(fr_med, 4),
    "left_frac": round(left_frac, 3),
    "right_frac": round(right_frac, 3),
  }
  return len(reasons) == 0, reasons, stats
