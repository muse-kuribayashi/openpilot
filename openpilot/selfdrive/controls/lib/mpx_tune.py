# Muse Pilot X live tuning (2026-12-24): values Mo adjusts from a phone
# browser, stored in Params as MpxTune<Key>. Every value is clamped to a
# pre-approved safe range here, so the web UI can never widen a safety
# limit. Missing/invalid params fall back to Drive+9 defaults.
# Drive+11 (Neon review 2026-12-24): FreezeTorqueMin, PullMin/FullSpeedKph,
# JerkScale added; cross-invariants DcCap<=PullCap and
# eff_full = max(Full, Min+10) enforced in tune().
import hashlib
import json
import math
import time

# key: (default, min, max, label)
TUNABLES = {
  "DcGain": (0.0, 0.0, 1.2, "DCゲイン（中心への寄せ強さ。上げると中心に強く寄る）"),
  "DcCap": (0.07, 0.0, 0.10, "DCキャップ（中心補正の上限[m]）"),
  "PullDeadband": (0.07, 0.0, 0.15, "プル不感帯（この偏差以内は補正しない[m]）"),
  "PullCap": (0.0, 0.0, 0.15, "プルキャップ（横補正の上限[m]）"),
  "PullTau": (4.0, 1.0, 10.0, "プル時定数（蛇行フィルタ[s]。大きいほどゆったり）"),
  "PullEnvInTau": (6.0, 2.0, 15.0, "エンベロープ立ち上がり（補正の効き始め[s]。小さいほど速い）"),
  "RescueCap": (0.45, 0.1, 0.45, "レスキュー加速キャップ（発進・追従の加速上限）"),
  "RescueUpStep": (0.025, 0.005, 0.04, "加速ステップ（加速の立ち上がりの速さ）"),
  "TFollowOffset": (0.0, -0.5, 0.8, "車間オフセット（+で車間広く[s]）"),
  "FreezeTorqueMin": (1850.0, 1550.0, 2200.0, "フリーズトルク（手で握った判定。低いほど敏感）"),
  "PullMinSpeedKph": (50.0, 40.0, 60.0, "プル開始速度（この速度から中心補正[km/h]）"),
  "PullFullSpeedKph": (70.0, 60.0, 85.0, "プルフル速度（補正が全開になる速度[km/h]）"),
  "JerkScale": (1.0, 0.85, 1.35, "Jerk倍率（加減速の当たり。大きいほど滑らか）"),
  "LatSmoothSeconds": (1.8, 0.0, 2.0, "横の滑らかさ（ハンドル指令の平滑[s]。大きいほどゆったり、0で平滑なし）"),
  "LongSmoothSeconds": (0.3, 0.1, 1.0, "前後の滑らかさ（加減速指令の平滑[s]。大きいほどゆったり）"),
}

# H1 mode: lateral centre-pull is bypassed in controlsd, so its keys stay hidden.
# Lat/LongSmoothSeconds are live (modeld smoothing + delay declaration), so they are exposed.
ACTIVE_UI_KEYS = ("RescueCap", "RescueUpStep", "TFollowOffset", "JerkScale", "LatSmoothSeconds", "LongSmoothSeconds")
STEP_SIZES = {
  "RescueCap": 0.05,
  "RescueUpStep": 0.005,
  "TFollowOffset": 0.05,
  "JerkScale": 0.05,
  "LatSmoothSeconds": 0.05,
  "LongSmoothSeconds": 0.025,
}
SLEW_RATES = {
  "TFollowOffset": 0.05,  # s/s (prevents sudden throttle jump on rapid button taps)
  "RescueCap": 0.10,      # m/s^2/s
  "RescueUpStep": 0.01,   # m/s^2/frame per s
  "JerkScale": 0.10,      # /s
  "LatSmoothSeconds": 0.10,   # s/s (smoothing tau itself moves gradually)
  "LongSmoothSeconds": 0.05,  # s/s
}

_cache = {}
_cache_t = 0.0
_params = None
_slewed = {}
_last_applied_hash = None


def _get_params():
  global _params
  if _params is None:
    try:
      from openpilot.common.params import Params
      _params = Params()
    except Exception:
      _params = False
  return _params or None


def safe_value(raw, default, lo, hi):
  """Parse a stored/requested value fail-closed.

  Missing, unparsable, or non-finite (nan/inf) input returns the default,
  never a range bound: min(hi, max(lo, nan)) is lo, which for
  TFollowOffset would shorten the following gap. Finite values clamp.
  """
  try:
    v = float(raw) if raw is not None and raw != "" else default
  except (TypeError, ValueError):
    return default
  if not math.isfinite(v):
    return default
  return min(hi, max(lo, v))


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
      except Exception:
        raw = None
      _cache[k] = safe_value(raw, d, l, h)


def tune(key):
  _refresh()
  default, lo, hi, _ = TUNABLES[key]
  v = safe_value(_cache.get(key, default), default, lo, hi)
  # cross-invariants (Neon review)
  if key == "DcCap":
    v = min(v, _cache.get("PullCap", TUNABLES["PullCap"][0]))
  if key == "PullFullSpeedKph":
    v = max(v, _cache.get("PullMinSpeedKph", TUNABLES["PullMinSpeedKph"][0]) + 10.0)
  return v


def all_values():
  return {k: tune(k) for k in TUNABLES}


def active_snapshot_hash(vals=None):
  if vals is None:
    vals = {k: round(tune(k), 4) for k in ACTIVE_UI_KEYS}
  return hashlib.sha1(json.dumps(vals, sort_keys=True).encode()).hexdigest()[:8]


def tune_slewed(key, dt=0.05):
  """Clamped + cross-invariant + per-second slew-rate-limited read for control loops."""
  target = tune(key)
  cur = _slewed.get(key, target)
  if not math.isfinite(cur):
    cur = target
  rate = SLEW_RATES.get(key)
  if rate is None or dt <= 0.0:
    _slewed[key] = target
  else:
    step = rate * dt
    _slewed[key] = cur + min(max(target - cur, -step), step)
  return _slewed[key]


def reset_slew_state():
  global _last_applied_hash
  _slewed.clear()
  _last_applied_hash = None


def record_applied_if_changed(path="/data/mpxtune_applied.jsonl", route="", seg=-1):
  """Append active longitudinal values only when hash changes; never raises into control."""
  global _last_applied_hash
  vals = {k: round(tune(k), 4) for k in ACTIVE_UI_KEYS}
  h = active_snapshot_hash(vals)
  if h == _last_applied_hash:
    return False
  _last_applied_hash = h
  try:
    rec = {"ts_mono_ns": time.monotonic_ns(), "route": route, "seg": seg, "hash": h, "values": vals}
    with open(path, "a") as f:
      f.write(json.dumps(rec) + "\n")
    return True
  except Exception:
    return False
