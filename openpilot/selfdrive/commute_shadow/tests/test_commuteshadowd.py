#!/usr/bin/env python3
"""Unit tests for commuteshadowd.py and score_commute_repeatability.py."""

import ast
import math
import os
import random
import tempfile
import unittest
from types import SimpleNamespace

import commuteshadowd as cs
import score_commute_repeatability as scorer


def _gps(lat=35.45, lon=139.63, speed=20.0, hacc=2.0, sats=12, sacc=0.3,
         has_fix=True, bearing=90.0):
  return SimpleNamespace(
    latitude=lat, longitude=lon, speed=speed, horizontalAccuracy=hacc,
    satelliteCount=sats, speedAccuracy=sacc, hasFix=has_fix, bearingDeg=bearing,
  )


def _lp(v_x=20.0, ok=True, posenet=True):
  return SimpleNamespace(
    velocityDevice=SimpleNamespace(x=v_x),
    inputsOK=ok, posenetOK=posenet, sensorsOK=ok,
  )


def _advance_lat(lat: float, dist_m: float) -> float:
  return lat + (dist_m / cs.EARTH_R_M) * (180.0 / math.pi)


class TestGpsTrustGate(unittest.TestCase):
  def test_hacc_cliff_hysteresis_and_settle(self):
    gate = cs.GpsTrustGate()
    t = 0.0
    lat = 35.45

    # 10.0 m does NOT enter from False (must be <= 8.0 m)
    ok, _, jmp = gate.update(t, True, _gps(lat=lat, hacc=10.0), True, True, _lp())
    self.assertFalse(ok)
    self.assertFalse(jmp)

    # 8.0 m enters hysteresis latch at t=0.1, requires 3.0 s settle -> trusted at t=3.1
    for step in range(1, 32):
      t = step * 0.1
      lat = _advance_lat(lat, 2.0)  # 20 m/s * 0.1 s = 2 m
      ok, _, jmp = gate.update(t, True, _gps(lat=lat, hacc=8.0), True, True, _lp())
      self.assertFalse(jmp)
      if t - 0.1 < 3.0 - 1e-9:
        self.assertFalse(ok, f"should still be settling at t={t:.1f}")
      else:
        self.assertTrue(ok, f"should be trusted at t={t:.1f}")

    # 11.5 m stays True (within hysteresis band 8..12 m)
    t += 0.1; lat = _advance_lat(lat, 2.0)
    ok, _, _ = gate.update(t, True, _gps(lat=lat, hacc=11.5), True, True, _lp())
    self.assertTrue(ok)

    # 12.1 m exits immediately
    t += 0.1; lat = _advance_lat(lat, 2.0)
    ok, _, _ = gate.update(t, True, _gps(lat=lat, hacc=12.1), True, True, _lp())
    self.assertFalse(ok)

    # 9.0 m does NOT re-enter
    t += 0.1; lat = _advance_lat(lat, 2.0)
    ok, _, _ = gate.update(t, True, _gps(lat=lat, hacc=9.0), True, True, _lp())
    self.assertFalse(ok)

    # 7.9 m starts fresh 3.0 s settle
    t0 = t + 0.1
    for step in range(31):
      t = t0 + step * 0.1
      lat = _advance_lat(lat, 2.0)
      ok, _, _ = gate.update(t, True, _gps(lat=lat, hacc=7.9), True, True, _lp())
      if t - t0 < 3.0 - 1e-9:
        self.assertFalse(ok)
      else:
        self.assertTrue(ok)

  def _warm_gate(self):
    gate = cs.GpsTrustGate()
    lat = 35.45
    t = 0.0
    for step in range(32):
      t = step * 0.1
      lat = _advance_lat(lat, 2.0)
      ok, _, _ = gate.update(t, True, _gps(lat=lat, hacc=2.0), True, True, _lp())
    self.assertTrue(ok)
    return gate, t, lat

  def test_individual_faults_reset_settle(self):
    cases = [
      ("low_sats", _gps(sats=4), _lp()),
      ("high_sacc", _gps(sacc=1.1), _lp()),
      ("speed_mismatch", _gps(speed=22.5), _lp(v_x=20.0)),
      ("posenet_bad", _gps(), _lp(posenet=False)),
    ]
    for name, bad_gps, bad_lp in cases:
      with self.subTest(name=name):
        gate, t, lat = self._warm_gate()
        lat = _advance_lat(lat, 2.0)
        bad_gps.latitude = lat
        ok, _, _ = gate.update(t + 0.1, True, bad_gps, True, True, bad_lp)
        self.assertFalse(ok)
        # Immediately good again -> must re-settle for 3.0 s
        lat = _advance_lat(lat, 2.0)
        ok, _, _ = gate.update(t + 0.2, True, _gps(lat=lat, hacc=2.0), True, True, _lp())
        self.assertFalse(ok)

  def test_step_jump_detected_and_counted(self):
    gate, t, lat = self._warm_gate()
    jumped_lat = _advance_lat(lat, 40.0)  # 40 m in 0.2 s at 20 m/s (limit=10 m)
    ok, _, jmp = gate.update(t + 0.2, True, _gps(lat=jumped_lat, hacc=2.0), True, True, _lp())
    self.assertFalse(ok)
    self.assertTrue(jmp)
    self.assertEqual(gate.jump_count, 1)


class TestCellQuantizationAndGuards(unittest.TestCase):
  def test_quantize_heading_wrap_and_bins(self):
    b0 = cs.quantize_cell(35.45, 139.63, 359.0)
    b1 = cs.quantize_cell(35.45, 139.63, 22.4)
    b2 = cs.quantize_cell(35.45, 139.63, 22.6)
    b3 = cs.quantize_cell(35.45, 139.63, 180.0)
    self.assertEqual(b0[2], 0)
    self.assertEqual(b1[2], 0)
    self.assertEqual(b2[2], 1)
    self.assertEqual(b3[2], 4)
    # 50 m step increments lat_bin by 1
    lat_next = _advance_lat(35.45, 51.0)
    self.assertEqual(cs.quantize_cell(lat_next, 139.63, 0.0)[0] - b0[0], 1)

  def _feed_warmup(self, tracker: cs.CellTracker, t_start=0.0, n=25, dev_fn=lambda i: -0.10, cen_fn=lambda i: 0.0):
    t = t_start
    for i in range(n):
      tracker.step(
        t_mono=t, t_wall=1000.0 + t, cell_key=(100, 200, 0),
        dev=dev_fn(i), centre=cen_fn(i), geom_ok=True,
        v_ego=20.0, curv_abs=1.0e-4, hacc=2.0, sats=12,
        freeze_proxy=False, trust_ok=True, enabled=True, lat_active=True,
      )
      t += 0.1
    return t

  def _feed_cell(self, tracker: cs.CellTracker, key, t_start, n=8, dev_fn=lambda i: -0.12,
                 cen_fn=lambda i: 0.0, v_ego=20.0, curv_abs=1.0e-4, freeze_proxy=False,
                 trust_ok=True, enabled=True, lat_active=True, geom_ok=True):
    t = t_start
    for i in range(n):
      tracker.step(
        t_mono=t, t_wall=1000.0 + t, cell_key=key,
        dev=dev_fn(i), centre=cen_fn(i), geom_ok=geom_ok,
        v_ego=v_ego, curv_abs=curv_abs, hacc=2.0, sats=12,
        freeze_proxy=freeze_proxy, trust_ok=trust_ok, enabled=enabled, lat_active=lat_active,
      )
      t += 0.1
    return tracker.flush(), t

  def test_clean_straight_cell_passes(self):
    tr = cs.CellTracker("d1")
    t = self._feed_warmup(tr, dev_fn=lambda i: -0.12)
    tr.flush()
    rec, _ = self._feed_cell(tr, (101, 200, 0), t, n=8, dev_fn=lambda i: -0.12 + (0.01 if i % 2 else -0.01))
    self.assertEqual(rec["clean"], 1)
    self.assertEqual(rec["stop_flag"], 0)
    self.assertAlmostEqual(rec["dev_mean"], -0.12, places=3)

  def test_weave_crest_rejected_by_rolling10s_guard(self):
    tr = cs.CellTracker("d1")
    # 9.0 s full-amplitude sinusoidal weave (+-0.35 m, period 9.0 s)
    t = self._feed_warmup(tr, n=90, dev_fn=lambda i: 0.35 * math.sin(2.0 * math.pi * (i * 0.1) / 9.0))
    tr.flush()
    # Flat crest inside target cell (within_std < 0.04 m), yet rolling 10s std >> 0.12 m
    rec, _ = self._feed_cell(tr, (102, 200, 0), t, n=8, dev_fn=lambda i: 0.35 + 0.005 * math.sin(i))
    self.assertLess(rec["dev_std"], 0.04)
    self.assertGreater(rec["dev_rstd10"], 0.20)
    self.assertEqual(rec["clean"], 0)

  def test_contamination_guards_reject_bad_cells(self):
    cases = [
      ("high_dev_std", dict(dev_fn=lambda i: 0.15 if i % 2 else -0.15)),
      ("high_curv", dict(curv_abs=9.0e-4)),
      ("low_speed", dict(v_ego=10.0)),
      ("freeze_proxy", dict(freeze_proxy=True)),
      ("no_trust", dict(trust_ok=False)),
      ("high_centre_std", dict(cen_fn=lambda i: 0.9 if i % 2 else -0.9)),
    ]
    for name, kw in cases:
      with self.subTest(name=name):
        tr = cs.CellTracker("d1")
        t = self._feed_warmup(tr, dev_fn=lambda i: -0.10)
        tr.flush()
        rec, _ = self._feed_cell(tr, (103, 200, 0), t, n=8, **kw)
        self.assertEqual(rec["clean"], 0, f"{name} should be rejected")

  def test_stop_flag_set_at_low_speed(self):
    tr = cs.CellTracker("d1")
    rec, _ = self._feed_cell(tr, (104, 200, 0), 0.0, n=5, v_ego=0.2)
    self.assertEqual(rec["stop_flag"], 1)
    self.assertEqual(rec["clean"], 0)


class TestSQLiteAndRepeatability(unittest.TestCase):
  def test_store_roundtrip_and_fail_silent(self):
    with tempfile.TemporaryDirectory() as td:
      dbp = os.path.join(td, "shadow.sqlite")
      st = cs.CommuteShadowStore(dbp, "drv1", 1000.0, "abc123")
      self.assertFalse(st.disabled)
      for i in range(6):
        st.write_cell({
          "drive_id": "drv1", "pass_ts": 1000.0 + i * 10,
          "lat_bin": i, "lon_bin": 1, "hdg_bin": 0, "n_frames": 8,
          "dev_mean": -0.1, "dev_std": 0.02, "dev_rstd10": 0.05,
          "centre_std_max": 0.08, "v_mean": 20.0, "v_min": 19.5,
          "curv_abs_max": 2e-4, "freeze_proxy_rate": 0.0,
          "gps_hacc_med": 2.0, "gps_sats_min": 12, "stop_flag": 0, "clean": 1,
        })
      st.close(total_frames=100, gps_trust_frames=95, jump_count=0)
      res = scorer.score_database(dbp)
      self.assertEqual(res["drives"], 1)
      self.assertEqual(res["unique_clean_cells"], 6)
      self.assertAlmostEqual(res["gps_trust_ratio"], 0.95)

      # Unwritable path (file as parent dir) must not raise
      blocker = os.path.join(td, "not_a_dir")
      with open(blocker, "w") as f:
        f.write("x")
      bad = cs.CommuteShadowStore(os.path.join(blocker, "sub.sqlite"), "drv2", 2000.0)
      self.assertTrue(bad.disabled)
      bad.write_cell({"clean": 1})
      bad.close()

  def _populate_synthetic(self, dbp: str, n_cells: int, n_passes: int, gap_s: float,
                          bias_amp: float, noise_std: float, seed: int):
    rng = random.Random(seed)
    st = cs.CommuteShadowStore(dbp, "syn", 0.0, "test")
    for c in range(n_cells):
      true_bias = rng.uniform(-bias_amp, bias_amp) if bias_amp > 0 else 0.0
      for p in range(n_passes):
        st.write_cell({
          "drive_id": "syn", "pass_ts": p * gap_s + c,
          "lat_bin": c, "lon_bin": 10, "hdg_bin": 2, "n_frames": 10,
          "dev_mean": true_bias + rng.gauss(0.0, noise_std),
          "dev_std": 0.02, "dev_rstd10": 0.05, "centre_std_max": 0.07,
          "v_mean": 20.0, "v_min": 19.0, "curv_abs_max": 2e-4,
          "freeze_proxy_rate": 0.0, "gps_hacc_med": 2.0, "gps_sats_min": 12,
          "stop_flag": 0, "clean": 1,
        })
    st.close(total_frames=1000, gps_trust_frames=920, jump_count=0)

  def test_score_verdicts_pass_reject_and_dedupe_hold(self):
    with tempfile.TemporaryDirectory() as td:
      db_pass = os.path.join(td, "pass.sqlite")
      self._populate_synthetic(db_pass, n_cells=40, n_passes=10, gap_s=1000.0, bias_amp=0.12, noise_std=0.02, seed=42)
      res_p = scorer.score_database(db_pass)
      self.assertEqual(res_p["verdict"], "PASS")
      self.assertGreater(res_p["primary"]["r_unweighted"], 0.90)
      self.assertLess(res_p["primary"]["med_interpass_std_m"], 0.04)

      db_rej = os.path.join(td, "rej.sqlite")
      self._populate_synthetic(db_rej, n_cells=40, n_passes=10, gap_s=1000.0, bias_amp=0.0, noise_std=0.08, seed=7)
      res_r = scorer.score_database(db_rej)
      self.assertEqual(res_r["verdict"], "REJECT")
      self.assertLess(res_r["primary"]["r_unweighted"], 0.40)

      db_hold = os.path.join(td, "hold.sqlite")
      self._populate_synthetic(db_hold, n_cells=40, n_passes=10, gap_s=60.0, bias_amp=0.12, noise_std=0.02, seed=1)
      res_h = scorer.score_database(db_hold)
      self.assertEqual(res_h["verdict"], "HOLD")
      self.assertEqual(res_h["primary"]["n_cells"], 0)


class TestZeroControlImpactStructure(unittest.TestCase):
  def test_ast_isolation_guarantees(self):
    path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "commuteshadowd.py")
    with open(path, "r", encoding="utf-8") as f:
      src = f.read()
    tree = ast.parse(src, filename=path)

    submaster_found = False
    nice_15_found = False
    for node in ast.walk(tree):
      # Zero PubMaster anywhere
      if isinstance(node, ast.Name) and node.id == "PubMaster":
        self.fail("PubMaster must never appear in commuteshadowd.py")
      if isinstance(node, ast.Attribute) and node.attr == "PubMaster":
        self.fail("PubMaster must never be referenced in commuteshadowd.py")

      # No carState inside SubMaster(...)
      if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr == "SubMaster":
        submaster_found = True
        for arg in node.args:
          if isinstance(arg, (ast.List, ast.Tuple)):
            for elt in arg.elts:
              if isinstance(elt, ast.Constant) and elt.value == "carState":
                self.fail("carState MUST NOT be subscribed (NUM_READERS=15 ceiling)")

      # Zero Params writes
      if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
        if node.func.attr in ("put", "put_bool", "put_nonblocking"):
          if isinstance(node.func.value, ast.Name) and node.func.value.id == "params":
            self.fail(f"Params write '{node.func.attr}' is forbidden in commuteshadowd.py")

        # os.nice(15) called
        if (node.func.attr == "nice" and isinstance(node.func.value, ast.Name) and
            node.func.value.id == "os" and node.args and
            isinstance(node.args[0], ast.Constant) and node.args[0].value == 15):
          nice_15_found = True

    self.assertTrue(submaster_found, "SubMaster call not found")
    self.assertTrue(nice_15_found, "os.nice(15) call not found in main()")


if __name__ == "__main__":
  unittest.main()
