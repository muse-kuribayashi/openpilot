"""Lightweight a808752d0 Round-3 high-frequency lateral damping (default OFF via Round3DampEnabled).

Splits desired curvature with one-pole LP_TAU=0.8 s; scales the fast residue by
ALPHA_MIN=0.55 on straights, smoothly fading back to 1.0 in curves (7e-4..2e-3 1/m).
Zero centering bias; unseeded first frame snaps to live command to avoid step jumps.
"""
import math

LP_TAU = 0.8
ALPHA_MIN = 0.55
CURV_SMOOTH_TAU = 0.5
FADE_LO = 7.0e-4
FADE_HI = 2.0e-3
SETTLE_TIME = 1.0


class Round3Damping:
  def __init__(self):
    self.reset()

  def reset(self):
    self.abs_curv_s = float("nan")
    self.kappa_lp = 0.0
    self.settle_timer = 0.0

  def update(self, kappa: float, active: bool, frozen: bool, dt: float) -> float:
    if not active or not math.isfinite(kappa) or dt <= 0.0:
      self.reset()
      return kappa if math.isfinite(kappa) else 0.0
    if not math.isfinite(self.abs_curv_s):
      self.abs_curv_s = abs(kappa)
      self.kappa_lp = kappa
      self.settle_timer = 0.0
      return kappa
    if frozen:
      self.abs_curv_s = abs(kappa)
      self.kappa_lp = kappa
      self.settle_timer = SETTLE_TIME
      return kappa
    self.abs_curv_s += (1.0 - math.exp(-dt / CURV_SMOOTH_TAU)) * (abs(kappa) - self.abs_curv_s)
    self.kappa_lp += (1.0 - math.exp(-dt / LP_TAU)) * (kappa - self.kappa_lp)
    if self.settle_timer > 0.0:
      self.settle_timer = max(0.0, self.settle_timer - dt)
      return kappa
    fade = min(max((FADE_HI - self.abs_curv_s) / (FADE_HI - FADE_LO), 0.0), 1.0)
    alpha = 1.0 - (1.0 - ALPHA_MIN) * fade
    return self.kappa_lp + alpha * (kappa - self.kappa_lp)
