"""Standalone StarPilot HighwayCorrectionGain for Muse Pilot X (default OFF via HcgEnabled).

Straight-only jitter attenuation: tracks baseline (1.5 s) and curve level (3.0 s),
automatically releases via predicted lateral accel (1.5 / 2.0 s lookahead) and a
2.0 s peak-hold envelope before curves. Zero centering bias -> zero self-excited weave.
"""
from collections import deque
import math
import numpy as np

from openpilot.common.realtime import DT_CTRL

BASELINE_TAU = 1.5
CURVE_LEVEL_TAU = 3.0
SPEED_OFF = 50.0 / 3.6
SPEED_ON = 65.0 / 3.6
LAT_ACCEL_ON = 0.25
LAT_ACCEL_OFF = 0.60
CURVE_LEVEL_BLEND = (0.15, 0.35)
PREDICTION_HORIZONS = (1.5, 2.0)
PREDICTED_CURVE_ON = 0.20
PREDICTED_CURVE_OFF = 0.45
CURVE_DEVIATION_ON = 0.12
CURVE_DEVIATION_OFF = 0.30
TIGHT_CURVE_ON = 1.5
TIGHT_CURVE_OFF = 2.0
ENVELOPE_HOLD = 2.0
ENVELOPE_RELEASE_RATE = 0.3
BYPASS_FADE_RATE = 2.0
DEFAULT_GAIN = 0.50


def _smoothstep(x: float, lo: float, hi: float) -> float:
  t = min(max((x - lo) / (hi - lo), 0.0), 1.0)
  return t * t * (3.0 - 2.0 * t)


class _Envelope:
  def __init__(self):
    self.frame = 0
    self.peaks: deque[tuple[int, float]] = deque()
    self.value = 0.0

  def update(self, x: float) -> float:
    self.frame += 1
    while self.peaks and self.peaks[-1][1] <= x:
      self.peaks.pop()
    self.peaks.append((self.frame, x))
    hold_frames = max(1, int(ENVELOPE_HOLD / DT_CTRL))
    while self.peaks[0][0] <= self.frame - hold_frames:
      self.peaks.popleft()
    self.value = max(self.peaks[0][1], self.value - ENVELOPE_RELEASE_RATE * DT_CTRL)
    return self.value


class HighwayCorrectionGain:
  def __init__(self):
    self.alpha = DT_CTRL / (BASELINE_TAU + DT_CTRL)
    self.alpha_curve = DT_CTRL / (CURVE_LEVEL_TAU + DT_CTRL)
    self._pred_model = None
    self._pred_cache = None
    self.reset()

  def reset(self, curvature: float = 0.0) -> None:
    k = curvature if math.isfinite(curvature) else 0.0
    self.baseline = k
    self.curve_level = k
    self.envelope = _Envelope()
    self.pred_envelope = _Envelope()
    self.bypass_weight = 0.0
    self.weight = 0.0

  def predict(self, model) -> tuple[float, ...] | None:
    if model is not self._pred_model:
      self._pred_model = model
      try:
        t = np.asarray(model.position.t, dtype=float)
        vx = np.asarray(model.velocity.x, dtype=float)
        yr = np.asarray(model.orientationRate.z, dtype=float)
        if len(t) >= 2 and len(t) == len(vx) == len(yr) and t[-1] >= PREDICTION_HORIZONS[-1]:
          self._pred_cache = tuple(float(np.interp(h, t, vx) * np.interp(h, t, yr)) for h in PREDICTION_HORIZONS)
        else:
          self._pred_cache = None
      except Exception:
        self._pred_cache = None
    return self._pred_cache

  def update(self, curvature: float, v_ego: float, lat_active: bool, gain: float = DEFAULT_GAIN,
             bypass: bool = False, predicted: tuple[float, ...] | None = None) -> float:
    if not lat_active or not math.isfinite(curvature) or not math.isfinite(v_ego):
      self.reset(curvature)
      return curvature if math.isfinite(curvature) else 0.0

    self.baseline += self.alpha * (curvature - self.baseline)
    self.curve_level += self.alpha_curve * (curvature - self.curve_level)

    v2 = v_ego * v_ego
    lvl = abs(self.curve_level) * v2
    in_curve = _smoothstep(lvl, *CURVE_LEVEL_BLEND)
    ref = in_curve * self.curve_level
    env = self.envelope.update(abs(curvature - ref) * v2)

    if predicted:
      gate = 1.0 - _smoothstep(env, LAT_ACCEL_ON, LAT_ACCEL_OFF)
      dev = max(abs(p - ref * v2) for p in predicted)
      on = LAT_ACCEL_ON + in_curve * (PREDICTED_CURVE_ON - LAT_ACCEL_ON)
      off = LAT_ACCEL_OFF + in_curve * (PREDICTED_CURVE_OFF - LAT_ACCEL_OFF)
      gate *= 1.0 - _smoothstep(self.pred_envelope.update(dev), on, off)
    else:
      on = LAT_ACCEL_ON + in_curve * (CURVE_DEVIATION_ON - LAT_ACCEL_ON)
      off = LAT_ACCEL_OFF + in_curve * (CURVE_DEVIATION_OFF - LAT_ACCEL_OFF)
      gate = 1.0 - _smoothstep(env, on, off)
    gate *= 1.0 - _smoothstep(lvl, TIGHT_CURVE_ON, TIGHT_CURVE_OFF)

    step = BYPASS_FADE_RATE * DT_CTRL
    self.bypass_weight += min(max((0.0 if bypass else 1.0) - self.bypass_weight, -step), step)
    self.weight = self.bypass_weight * _smoothstep(v_ego, SPEED_OFF, SPEED_ON) * gate
    k = 1.0 - self.weight * (1.0 - min(max(gain, 0.1), 1.0))
    if k >= 1.0:
      return curvature
    return self.baseline + k * (curvature - self.baseline)
