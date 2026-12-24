# Muse Pilot X live tuning (2026-12-24): values Mo adjusts from a phone
# browser, stored in Params as MpxTune<Key>. Every value is clamped to a
# pre-approved safe range here, so the web UI can never widen a safety
# limit. Missing/invalid params fall back to Drive+9 defaults.
# Drive+11 (Neon review 2026-12-24): FreezeTorqueMin, PullMin/FullSpeedKph,
# JerkScale added; cross-invariants DcCap<=PullCap and
# eff_full = max(Full, Min+10) enforced in tune().
import time

# key: (default, min, max, label)
TUNABLES = {
  "DcGain": (0.90, 0.0, 1.2, "DC gain (steady centre correction)"),
  "DcCap": (0.07, 0.0, 0.10, "DC cap [m]"),
  "PullDeadband": (0.07, 0.0, 0.15, "Pull deadband [m]"),
  "PullCap": (0.12, 0.0, 0.15, "Pull cap [m]"),
  "PullTau": (4.0, 1.0, 10.0, "Pull tau [s] (weave filter)"),
  "PullEnvInTau": (6.0, 2.0, 15.0, "Pull envelope attack tau [s]"),
  "RescueCap": (0.45, 0.1, 0.45, "Rescue accel cap [m/s^2]"),
  "RescueUpStep": (0.025, 0.005, 0.04, "Rescue accel up-step [m/s^2/frame]"),
  "TFollowOffset": (0.0, -0.5, 0.8, "Headway offset [s]"),
  "FreezeTorqueMin": (1850.0, 1550.0, 2200.0, "Freeze torque min [counts]"),
  "PullMinSpeedKph": (50.0, 40.0, 60.0, "Pull min speed [km/h]"),
  "PullFullSpeedKph": (70.0, 60.0, 85.0, "Pull full speed [km/h]"),
  "JerkScale": (1.0, 0.85, 1.35, "Jerk scale (overall)"),
}

_cache = {}
_cache_t = 0.0
_params = None


def _get_params():
  global _params
  if _params is None:
    try:
      from openpilot.common.params import Params
      _params = Params()
    except Exception:
      _params = False
  return _params or None


def _refresh():
  global _cache_t
  now = time.monotonic()
  if now - _cache_t <= 1.0:
    return
  _cache_t = now
  p = _get_params()
  if p is not None:
    for k, (d, l, h, _) in TUNABLES.items():
      try:
        raw = p.get("MpxTune" + k)
        v = float(raw) if raw else d
      except Exception:
        v = d
      _cache[k] = min(h, max(l, v))


def tune(key):
  _refresh()
  default = TUNABLES[key][0]
  v = _cache.get(key, default)
  # cross-invariants (Neon review)
  if key == "DcCap":
    v = min(v, _cache.get("PullCap", TUNABLES["PullCap"][0]))
  if key == "PullFullSpeedKph":
    v = max(v, _cache.get("PullMinSpeedKph", TUNABLES["PullMinSpeedKph"][0]) + 10.0)
  return v


def all_values():
  return {k: tune(k) for k in TUNABLES}
