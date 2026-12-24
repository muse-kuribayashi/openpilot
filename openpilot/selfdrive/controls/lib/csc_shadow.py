"""Muse Pilot X CSC shadow logger (read-only, zero control authority, +0 subscribers).

Uses N-BOX comfort lateral-accel prior calibrated from route94 instead of stock
CurveSpeed's 2.8 m/s^2 fixed threshold. No liveLocationKalman dependency.
Enable explicitly via Params CscShadowEnabled=1 (default 0 / OFF).
"""
import json
import math
import os
import time
import numpy as np

from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY

# N-BOX comfort curve prior [kappa (1/m)] -> [lateral accel (m/s^2)]
PRIOR_X = (0.001, 0.003, 0.01, 0.03, 0.1)
PRIOR_Y = (1.35, 1.60, 1.95, 2.30, 2.55)
APPROACH_DECEL = 0.3     # m/s^2 envelope decel (StarPilot target.py)
MIN_SPEED = 25.0 / 3.6   # m/s
MAX_LAT_ACCEL = 3.0      # m/s^2 safety ceiling
LOG_PATH = "/data/csc_shadow.jsonl"
FLUSH_EVERY_S = 5.0
MAX_BUF = 200
MAX_FILE_BYTES = 5 * 1024 * 1024


def comfort_ay(kappa: float) -> float:
  return float(np.interp(abs(kappa), PRIOR_X, PRIOR_Y))


def evaluate_csc_target(xs, vx, yr, v_cruise: float) -> tuple[float, float, float]:
  """Return (best_v_mps, binding_dist_m, k_max) without modifying inputs."""
  best_v = float(v_cruise)
  bind_d = 0.0
  k_max = 0.0
  if len(xs) < 2 or len(xs) != len(vx) or len(xs) != len(yr):
    return best_v, bind_d, k_max
  for d, v, w in zip(xs, vx, yr):
    d = float(d)
    v = float(v)
    w = float(w)
    if d < 0.0 or v < 3.0 or not (math.isfinite(d) and math.isfinite(v) and math.isfinite(w)):
      continue
    k = min(abs(w) / v, 0.05)
    if k > k_max:
      k_max = k
    if k < 0.0008:
      continue
    ay = min(comfort_ay(k), MAX_LAT_ACCEL)
    v_apex = max(MIN_SPEED, math.sqrt(ay / k))
    v_allow = math.sqrt(v_apex * v_apex + 2.0 * APPROACH_DECEL * d)
    if v_allow < best_v:
      best_v = v_allow
      bind_d = d
  return best_v, bind_d, k_max


class CscShadowLogger:
  def __init__(self, params=None, log_path: str = LOG_PATH, max_file_bytes: int = MAX_FILE_BYTES):
    self._params = params
    self._log_path = log_path
    self._max_file_bytes = max_file_bytes
    self._enabled = False
    self._last_param_t = -1e9
    self._last_flush_t = -1e9
    self._buf = []

  def _get_params(self):
    if self._params is None:
      try:
        from openpilot.common.params import Params
        self._params = Params()
      except Exception:
        self._params = False
    return self._params or None

  def _flush(self, now: float) -> None:
    if not self._buf:
      return
    self._last_flush_t = now
    if os.path.exists(self._log_path) and os.path.getsize(self._log_path) > self._max_file_bytes:
      os.replace(self._log_path, self._log_path + ".old")
    with open(self._log_path, "a") as f:
      f.write("\n".join(json.dumps(x) for x in self._buf) + "\n")
    self._buf.clear()

  def observe(self, sm, v_ego: float, v_cruise: float, now: float | None = None) -> None:
    try:
      t_now = time.monotonic() if now is None else now
      if t_now - self._last_param_t >= 5.0:
        self._last_param_t = t_now
        p = self._get_params()
        self._enabled = bool(p.get_bool("CscShadowEnabled")) if p is not None else False
      if not self._enabled or v_ego < MIN_SPEED:
        return
      m = sm["modelV2"]
      xs = np.asarray(m.position.x, dtype=float)
      vx = np.asarray(m.velocity.x, dtype=float)
      yr = np.asarray(m.orientationRate.z, dtype=float)
      best_v, bind_d, k_max = evaluate_csc_target(xs, vx, yr, v_cruise)
      cs = sm["carState"]
      roll = float(sm["vehicleParameters"].roll)
      ay_act = float(cs.vEgo * (yr[0] if len(yr) else 0.0) - ACCELERATION_DUE_TO_GRAVITY * roll)
      if best_v < v_cruise - 1.5 or cs.brakePressed or cs.gasPressed:
        self._buf.append({
          "t": int(sm.logMonoTime["modelV2"]),
          "v": round(float(v_ego), 2),
          "vc": round(float(v_cruise), 2),
          "v_csc": round(best_v, 2),
          "d_bind": round(bind_d, 1),
          "k_max": round(k_max, 5),
          "ay_act": round(ay_act, 3),
          "brk": int(cs.brakePressed),
          "gas": int(cs.gasPressed),
          "en": int(sm["selfdriveState"].enabled),
        })
        if len(self._buf) > MAX_BUF:
          self._buf = self._buf[-MAX_BUF:]
      if self._buf and (t_now - self._last_flush_t >= FLUSH_EVERY_S):
        self._flush(t_now)
    except Exception:
      self._buf.clear()
