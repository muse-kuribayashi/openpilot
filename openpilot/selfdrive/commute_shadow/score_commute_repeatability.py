#!/usr/bin/env python3
"""score_commute_repeatability.py: Offline Phase 0 repeatability scorer.

Evaluates whether 50 m x 8-heading cell lateral deviations repeat across
independent commute passes (target: 5 round-trips = 10 one-way drives).

Verdict criteria:
  PASS   : N_cells >= 30, r >= 0.60, median interpass_std <= 0.06 m,
           gps_trust_ratio >= 0.80, total_jumps == 0
  REJECT : r < 0.40 after sufficient data (N_cells >= 30, or max_passes >= 10
           and N_cells >= 15)
  HOLD   : otherwise (collect more drives or retune contamination guards)
"""

import argparse
from collections import defaultdict
import json
import math
import sqlite3
import statistics

MIN_CELLS_PASS = 30
MIN_CELLS_REJECT_TEN = 15
R_PASS = 0.60
R_REJECT = 0.40
MAX_MED_STD_PASS = 0.06
MIN_GPS_TRUST_PASS = 0.80


def _pearson(xs: list[float], ys: list[float], ws: list[float] | None = None) -> float:
  n = len(xs)
  if n < 2:
    return float('nan')
  if ws is None:
    ws = [1.0] * n
  wsum = sum(ws)
  if wsum <= 0.0:
    return float('nan')
  mx = sum(w * x for w, x in zip(ws, xs)) / wsum
  my = sum(w * y for w, y in zip(ws, ys)) / wsum
  cov = sum(w * (x - mx) * (y - my) for w, x, y in zip(ws, xs, ys))
  vx = sum(w * (x - mx) ** 2 for w, x in zip(ws, xs))
  vy = sum(w * (y - my) ** 2 for w, y in zip(ws, ys))
  denom = math.sqrt(vx * vy)
  if denom <= 0.0:
    return float('nan')
  return cov / denom


def _percentile(vals: list[float], q: float) -> float:
  if not vals:
    return float('nan')
  s = sorted(vals)
  idx = (len(s) - 1) * q
  lo = int(math.floor(idx))
  hi = int(math.ceil(idx))
  if lo == hi:
    return float(s[lo])
  return float(s[lo] + (s[hi] - s[lo]) * (idx - lo))


def _dedupe_passes(rows: list[tuple[float, float]], gap_s: float) -> list[tuple[float, float]]:
  """Keep chronologically sorted (pass_ts, dev_mean) separated by >= gap_s."""
  kept: list[tuple[float, float]] = []
  for ts, dev in sorted(rows, key=lambda r: r[0]):
    if not kept or (ts - kept[-1][0]) >= gap_s:
      kept.append((ts, dev))
  return kept


def _eval_split(cell_passes: dict[tuple[int, int, int], list[tuple[float, float]]], min_passes: int) -> dict:
  early_means: list[float] = []
  late_means: list[float] = []
  weights: list[float] = []
  interpass_stds: list[float] = []
  pass_counts: list[int] = []

  for passes in cell_passes.values():
    k = len(passes)
    if k < min_passes:
      continue
    half = k // 2
    devs = [p[1] for p in passes]
    e_mean = sum(devs[:half]) / half
    l_mean = sum(devs[half:]) / (k - half)
    mu = sum(devs) / k
    std = math.sqrt(sum((d - mu) ** 2 for d in devs) / k)
    early_means.append(e_mean)
    late_means.append(l_mean)
    weights.append(float(k))
    interpass_stds.append(std)
    pass_counts.append(k)

  n_cells = len(early_means)
  r_unw = _pearson(early_means, late_means) if n_cells >= 2 else float('nan')
  r_w = _pearson(early_means, late_means, weights) if n_cells >= 2 else float('nan')
  med_std = statistics.median(interpass_stds) if interpass_stds else float('nan')
  p75_std = _percentile(interpass_stds, 0.75) if interpass_stds else float('nan')
  max_k = max(pass_counts) if pass_counts else 0
  return {
    "min_passes": min_passes,
    "n_cells": n_cells,
    "max_passes": max_k,
    "r_unweighted": round(r_unw, 4) if math.isfinite(r_unw) else None,
    "r_weighted": round(r_w, 4) if math.isfinite(r_w) else None,
    "med_interpass_std_m": round(med_std, 4) if math.isfinite(med_std) else None,
    "p75_interpass_std_m": round(p75_std, 4) if math.isfinite(p75_std) else None,
  }


def score_database(db_path: str, min_passes: int = 6, gap_s: float = 600.0) -> dict:
  conn = sqlite3.connect(db_path)
  try:
    cur = conn.execute(
      "SELECT COUNT(*), COALESCE(SUM(total_frames), 0), COALESCE(SUM(gps_trust_frames), 0), COALESCE(SUM(jump_count), 0) FROM drives"
    )
    n_drives, total_frames, trust_frames, total_jumps = cur.fetchone()
    gps_trust_ratio = (trust_frames / total_frames) if total_frames > 0 else 0.0

    grouped: dict[tuple[int, int, int], list[tuple[float, float]]] = defaultdict(list)
    for lat_b, lon_b, hdg_b, pass_ts, dev_mean in conn.execute(
      """SELECT lat_bin, lon_bin, hdg_bin, pass_ts, dev_mean
           FROM cell_passes
          WHERE clean = 1 AND dev_mean IS NOT NULL
          ORDER BY lat_bin, lon_bin, hdg_bin, pass_ts"""
    ):
      grouped[(lat_b, lon_b, hdg_b)].append((float(pass_ts), float(dev_mean)))
  finally:
    conn.close()

  deduped = {k: _dedupe_passes(v, gap_s) for k, v in grouped.items()}
  early_k4 = _eval_split(deduped, min_passes=4)
  primary = _eval_split(deduped, min_passes=min_passes)

  reasons: list[str] = []
  n_cells = primary["n_cells"]
  r_val = primary["r_unweighted"]
  med_std = primary["med_interpass_std_m"]
  max_k = primary["max_passes"]

  pass_ok = (
    n_cells >= MIN_CELLS_PASS and
    r_val is not None and r_val >= R_PASS and
    med_std is not None and med_std <= MAX_MED_STD_PASS and
    gps_trust_ratio >= MIN_GPS_TRUST_PASS and
    total_jumps == 0
  )
  reject_ok = (
    r_val is not None and r_val < R_REJECT and
    (n_cells >= MIN_CELLS_PASS or (max_k >= 10 and n_cells >= MIN_CELLS_REJECT_TEN))
  )

  if pass_ok:
    verdict = "PASS"
    reasons.append("All Phase 0 criteria met; eligible for Phase 2B DC prior (+-5 cm cap).")
  elif reject_ok:
    verdict = "REJECT"
    reasons.append(f"r={r_val:.3f} < {R_REJECT:.2f}; drop cell lateral bias learning (keep GPS for Map SCC / stops).")
  else:
    verdict = "HOLD"
    if n_cells < MIN_CELLS_PASS:
      reasons.append(f"n_cells={n_cells} < {MIN_CELLS_PASS} (need more drives or overlap)")
    if r_val is None or r_val < R_PASS:
      reasons.append(f"r={r_val} < {R_PASS:.2f}")
    if med_std is None or med_std > MAX_MED_STD_PASS:
      reasons.append(f"med_interpass_std={med_std} > {MAX_MED_STD_PASS:.2f} m")
    if gps_trust_ratio < MIN_GPS_TRUST_PASS:
      reasons.append(f"gps_trust_ratio={gps_trust_ratio:.3f} < {MIN_GPS_TRUST_PASS:.2f}")
    if total_jumps != 0:
      reasons.append(f"total_jumps={total_jumps} != 0")

  return {
    "db_path": db_path,
    "verdict": verdict,
    "reasons": reasons,
    "drives": int(n_drives),
    "total_frames": int(total_frames),
    "gps_trust_ratio": round(gps_trust_ratio, 4),
    "total_jumps": int(total_jumps),
    "unique_clean_cells": len(deduped),
    "early_k4": early_k4,
    "primary": primary,
  }


def main() -> None:
  ap = argparse.ArgumentParser(description="Score Phase 0 commute shadow DB repeatability.")
  ap.add_argument("db_path", nargs="?", default="/data/commute_shadow.sqlite")
  ap.add_argument("--min-passes", type=int, default=6)
  ap.add_argument("--gap-s", type=float, default=600.0)
  ap.add_argument("--json", action="store_true")
  args = ap.parse_args()

  res = score_database(args.db_path, min_passes=args.min_passes, gap_s=args.gap_s)
  if args.json:
    print(json.dumps(res, indent=2))
    return

  p = res["primary"]
  e = res["early_k4"]
  print(f"=== Phase 0 Commute Repeatability Report ({res['db_path']}) ===")
  print(f"Drives: {res['drives']} | Frames: {res['total_frames']} | GPS trust: {res['gps_trust_ratio']*100:.1f}% | Jumps: {res['total_jumps']}")
  print(f"Unique clean cells: {res['unique_clean_cells']}")
  print(f"Early (k>={e['min_passes']}): n={e['n_cells']} | r={e['r_unweighted']} (w={e['r_weighted']}) | med_std={e['med_interpass_std_m']} m")
  print(f"Primary (k>={p['min_passes']}): n={p['n_cells']} | max_k={p['max_passes']} | r={p['r_unweighted']} (w={p['r_weighted']}) | med_std={p['med_interpass_std_m']} m (p75={p['p75_interpass_std_m']} m)")
  print(f"VERDICT: {res['verdict']}")
  for reason in res["reasons"]:
    print(f"  - {reason}")


if __name__ == "__main__":
  main()
