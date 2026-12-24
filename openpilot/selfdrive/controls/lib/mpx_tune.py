# Muse Pilot X live tuning (2026-12-24): values Mo adjusts from a phone
# browser while parked, stored in Params as MpxTune<Key>. Every value is
# clamped to a pre-approved safe range here, so the web UI can never widen
# a safety limit. Missing/invalid params fall back to Drive+9 defaults.
import json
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


def tune(key):
  global _cache_t
  default, lo, hi, _ = TUNABLES[key]
  now = time.monotonic()
  if now - _cache_t > 1.0:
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
  return _cache.get(key, default)


def all_values():
  return {k: tune(k) for k in TUNABLES}
