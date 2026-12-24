"""BluePilot-derived small-authority curvature-domain LaneCenterTrim for N-BOX.

Upstream of update_desired_curvature() so ISO jerk, lateral-accel, and non-finite
guards apply automatically. Default OFF via LaneCenterTrimEnabled.
"""
import math
import numpy as np

# Continuous confidence blend (BluePilot / StarPilot)
_WIDTH_BP = (2.4, 2.8, 3.75, 4.25)
_WIDTH_V = (0.0, 0.81, 0.81, 0.59)
_STD_BP = (0.3, 0.5)
_STD_V = (0.81, 0.0)
_CONF_BP = (0.6, 0.8)
_CONF_V = (0.0, 1.0)

# N-BOX hardened bounds (1/26 of BluePilot's 0.004 cap)
_SPEED_RAMP_BP = (0.0, 50.0 / 3.6, 70.0 / 3.6)
_SPEED_RAMP_V = (0.0, 0.0, 1.0)
_LOOKAHEAD_MIN_M = 8.0
_LOOKAHEAD_MAX_M = 35.0
_MAX_RAW_CORRECTION = 1.5e-4       # 1/m hard ceiling
_SMOOTH_TAU_S = 1.0                # s
_CORRECTION_ROC_PER_10MS = 2.5e-6  # 2.5e-4 /s at 100 Hz DT_CTRL=0.01


class LaneCenterTrim:
  def __init__(self):
    self._correction = 0.0

  def reset(self) -> None:
    self._correction = 0.0

  @property
  def correction(self) -> float:
    return self._correction

  def _laneline_blend(self, model, lookahead: float) -> tuple[float, float]:
    try:
      lls, probs, stds = model.laneLines, model.laneLineProbs, model.laneLineStds
      if len(lls) < 3 or len(probs) < 3 or len(stds) < 3:
        return 0.0, 0.0
      lx, ly = np.asarray(lls[1].x, dtype=float), np.asarray(lls[1].y, dtype=float)
      rx, ry = np.asarray(lls[2].x, dtype=float), np.asarray(lls[2].y, dtype=float)
      if lx.size < 2 or lx.size != ly.size or rx.size < 2 or rx.size != ry.size:
        return 0.0, 0.0
      if not (np.isfinite(lx).all() and np.isfinite(ly).all() and np.isfinite(rx).all() and np.isfinite(ry).all()):
        return 0.0, 0.0
      if not (np.all(np.diff(lx) > 0) and np.all(np.diff(rx) > 0)):
        return 0.0, 0.0
      if not all(math.isfinite(float(v)) for v in (probs[1], probs[2], stds[1], stds[2])):
        return 0.0, 0.0
      left = float(np.interp(lookahead, lx, ly))
      right = float(np.interp(lookahead, rx, ry))
      width = right - left
      w_tol = float(np.interp(width, _WIDTH_BP, _WIDTH_V))
      s_tol = float(np.interp(max(float(stds[1]), float(stds[2])), _STD_BP, _STD_V))
      conf = min(float(probs[1]), float(probs[2]), w_tol, s_tol)
      scale = float(np.clip(np.interp(conf, _CONF_BP, _CONF_V), 0.0, 1.0))
      return scale, 0.5 * (left + right)
    except Exception:
      return 0.0, 0.0

  def _raw_correction(self, model, v_ego: float, offset: float) -> tuple[bool, float]:
    try:
      px, py = np.asarray(model.position.x, dtype=float), np.asarray(model.position.y, dtype=float)
      if px.size < 2 or px.size != py.size or not (np.isfinite(px).all() and np.isfinite(py).all() and np.all(np.diff(px) > 0)):
        return False, 0.0
      la = float(np.clip(v_ego, _LOOKAHEAD_MIN_M, _LOOKAHEAD_MAX_M))
      model_y = float(np.interp(la, px, py))
    except Exception:
      return False, 0.0
    scale, center_y = self._laneline_blend(model, la)
    target_y = model_y * (1.0 - scale) + center_y * scale
    err = (target_y + offset) - model_y
    return True, float(2.0 * err / (la * la))

  def update(self, kappa_cmd: float, model, v_ego: float, enabled: bool, offset: float = 0.0,
             gain: float = 0.50, lat_active: bool = True, lane_change: bool = False, dt: float = 0.01) -> float:
    if not enabled or not lat_active or lane_change or model is None or not math.isfinite(kappa_cmd):
      self.reset()
      return kappa_cmd if math.isfinite(kappa_cmd) else 0.0
    if not (math.isfinite(v_ego) and math.isfinite(offset) and math.isfinite(gain) and dt > 0.0):
      self.reset()
      return kappa_cmd
    sf = float(np.interp(v_ego, _SPEED_RAMP_BP, _SPEED_RAMP_V))
    if sf <= 0.0:
      self.reset()
      return kappa_cmd
    ok, raw = self._raw_correction(model, v_ego, offset)
    if not ok:
      self.reset()
      return kappa_cmd
    target = float(np.clip(raw, -_MAX_RAW_CORRECTION, _MAX_RAW_CORRECTION)) * float(np.clip(gain, 0.0, 1.0)) * sf
    alpha = 1.0 - math.exp(-dt / _SMOOTH_TAU_S)
    filt = alpha * target + (1.0 - alpha) * self._correction
    roc = _CORRECTION_ROC_PER_10MS * (dt / 0.01)
    self._correction = float(np.clip(filt, self._correction - roc, self._correction + roc))
    return kappa_cmd + self._correction
