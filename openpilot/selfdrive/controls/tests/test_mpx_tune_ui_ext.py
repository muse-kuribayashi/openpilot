"""Unit tests for mpx_tune slew/applied logging and tuned.py Slot A/B + history + H1 filter."""
import json
import os
import tempfile
import unittest

from openpilot.selfdrive.controls.lib import mpx_tune
from openpilot.selfdrive.mpx_tune_ui import tuned


class FakeParams:
  def __init__(self):
    self.store = {}
  def get(self, k):
    return self.store.get(k)
  def put(self, k, v):
    self.store[k] = str(v)
  def remove(self, k):
    self.store.pop(k, None)


class TestMpxTuneUiExt(unittest.TestCase):
  def setUp(self):
    self.tmp = tempfile.TemporaryDirectory()
    self.p = FakeParams()
    mpx_tune._params = self.p
    mpx_tune._cache.clear()
    mpx_tune._cache_t = 0.0
    mpx_tune.reset_slew_state()
    tuned.DATA_DIR = self.tmp.name
    tuned.PRESET_DIR = os.path.join(self.tmp.name, "mpxtune_presets")
    tuned.HISTORY_PATH = os.path.join(self.tmp.name, "mpxtune_history.jsonl")
    tuned._last_set_t.clear()

  def tearDown(self):
    self.tmp.cleanup()

  def test_slew_limits_t_follow_offset(self):
    self.p.put("MpxTuneTFollowOffset", "0.0")
    mpx_tune._cache_t = 0.0
    self.assertAlmostEqual(mpx_tune.tune_slewed("TFollowOffset", 0.05), 0.0)
    self.p.put("MpxTuneTFollowOffset", "0.5")
    mpx_tune._cache_t = 0.0  # force refresh
    v1 = mpx_tune.tune_slewed("TFollowOffset", 0.2)  # max step = 0.05 * 0.2 = 0.01
    self.assertAlmostEqual(v1, 0.01, places=5)

  def test_cross_invariants_preserved(self):
    self.p.put("MpxTunePullCap", "0.02")
    self.p.put("MpxTuneDcCap", "0.09")
    self.p.put("MpxTunePullMinSpeedKph", "60")
    self.p.put("MpxTunePullFullSpeedKph", "62")
    mpx_tune._cache_t = 0.0
    self.assertAlmostEqual(mpx_tune.tune("DcCap"), 0.02)
    self.assertAlmostEqual(mpx_tune.tune("PullFullSpeedKph"), 70.0)

  def test_record_applied_deduplicates(self):
    ap = os.path.join(self.tmp.name, "applied.jsonl")
    self.assertTrue(mpx_tune.record_applied_if_changed(ap, "r1", 0))
    self.assertFalse(mpx_tune.record_applied_if_changed(ap, "r1", 1))
    self.p.put("MpxTuneRescueCap", "0.35")
    mpx_tune._cache_t = 0.0
    self.assertTrue(mpx_tune.record_applied_if_changed(ap, "r1", 2))
    with open(ap) as f:
      lines = [json.loads(line) for line in f]
    self.assertEqual(len(lines), 2)
    self.assertAlmostEqual(lines[1]["values"]["RescueCap"], 0.35)

  def test_h1_hides_lateral_keys_and_rejects_set(self):
    code, body, _ = tuned.handle_request("/api", "", params=self.p, now=10.0)
    self.assertEqual(code, 200)
    data = json.loads(body)
    self.assertEqual(set(data["active"].keys()), set(mpx_tune.ACTIVE_UI_KEYS))
    self.assertIn("DcGain", data["hidden_lateral"])
    code_lat, _, _ = tuned.handle_request("/set", "k=DcGain&v=0.9", params=self.p, now=10.0)
    self.assertEqual(code_lat, 400)

  def test_debounce_preset_ab_and_history(self):
    code1, _, _ = tuned.handle_request("/set", "k=RescueCap&v=0.35", params=self.p, now=10.0)
    code2, _, _ = tuned.handle_request("/set", "k=RescueCap&v=0.30", params=self.p, now=10.1)
    self.assertEqual(code1, 200)
    self.assertEqual(code2, 429)
    code_s, _, _ = tuned.handle_request("/preset/save", "slot=A", params=self.p, now=11.0)
    self.assertEqual(code_s, 200)
    tuned.handle_request("/reset", "", params=self.p, now=12.0)
    self.assertIsNone(self.p.get("MpxTuneRescueCap"))
    code_l, _, _ = tuned.handle_request("/preset/load", "slot=A", params=self.p, now=13.0)
    self.assertEqual(code_l, 200)
    self.assertEqual(float(self.p.get("MpxTuneRescueCap")), 0.35)
    with open(tuned.HISTORY_PATH) as f:
      hist = [json.loads(line) for line in f]
    self.assertEqual([h["action"] for h in hist], ["step", "preset_save", "reset", "preset_load"])

  def test_smooth_defaults_match_current_constants(self):
    # Knobs default to the pre-existing modeld constants: adding them alone
    # must not change behaviour.
    self.assertEqual(mpx_tune.TUNABLES["LatSmoothSeconds"][:3], (1.8, 0.0, 2.0))
    self.assertEqual(mpx_tune.TUNABLES["LongSmoothSeconds"][:3], (0.3, 0.1, 1.0))
    self.assertAlmostEqual(mpx_tune.tune("LatSmoothSeconds"), 1.8)
    self.assertAlmostEqual(mpx_tune.tune("LongSmoothSeconds"), 0.3)
    self.assertIn("LatSmoothSeconds", mpx_tune.ACTIVE_UI_KEYS)
    self.assertIn("LongSmoothSeconds", mpx_tune.ACTIVE_UI_KEYS)
    for k in ("LatSmoothSeconds", "LongSmoothSeconds"):
      self.assertIn(k, mpx_tune.STEP_SIZES)
      self.assertIn(k, mpx_tune.SLEW_RATES)

  def test_nonfinite_params_fall_back_to_default_not_bound(self):
    # "nan" used to clamp to the lower bound; for TFollowOffset that is
    # -0.5 s (shorter gap). It must fall back to the default instead.
    for raw in ("nan", "NaN", "inf", "-inf", "", "abc", "1.2.3"):
      self.p.put("MpxTuneTFollowOffset", raw)
      mpx_tune._cache_t = 0.0
      self.assertAlmostEqual(mpx_tune.tune("TFollowOffset"), 0.0, msg=raw)
      self.p.put("MpxTuneLatSmoothSeconds", raw)
      mpx_tune._cache_t = 0.0
      self.assertAlmostEqual(mpx_tune.tune("LatSmoothSeconds"), 1.8, msg=raw)

  def test_out_of_range_params_still_clamp(self):
    self.p.put("MpxTuneTFollowOffset", "-99")
    mpx_tune._cache_t = 0.0
    self.assertAlmostEqual(mpx_tune.tune("TFollowOffset"), -0.5)
    self.p.put("MpxTuneLatSmoothSeconds", "99")
    mpx_tune._cache_t = 0.0
    self.assertAlmostEqual(mpx_tune.tune("LatSmoothSeconds"), 2.0)

  def test_set_rejects_nonfinite_and_garbage_without_writing(self):
    self.p.put("MpxTuneTFollowOffset", "0.2")
    for i, v in enumerate(("nan", "inf", "-inf", "abc", "")):
      code, _, _ = tuned.handle_request("/set", f"k=TFollowOffset&v={v}", params=self.p, now=20.0 + i)
      self.assertEqual(code, 400, v)
      self.assertEqual(self.p.get("MpxTuneTFollowOffset"), "0.2", v)

  def test_set_smooth_keys_and_clamp(self):
    code, _, _ = tuned.handle_request("/set", "k=LatSmoothSeconds&v=1.2", params=self.p, now=30.0)
    self.assertEqual(code, 200)
    self.assertAlmostEqual(float(self.p.get("MpxTuneLatSmoothSeconds")), 1.2)
    code, _, _ = tuned.handle_request("/set", "k=LongSmoothSeconds&v=99", params=self.p, now=31.0)
    self.assertEqual(code, 200)
    self.assertAlmostEqual(float(self.p.get("MpxTuneLongSmoothSeconds")), 1.0)

  def test_preset_with_nonfinite_value_rejected_atomically(self):
    os.makedirs(tuned.PRESET_DIR, exist_ok=True)
    with open(os.path.join(tuned.PRESET_DIR, "slot_a.json"), "w") as f:
      json.dump({"slot": "A", "values": {"RescueCap": 0.3, "TFollowOffset": "nan"}}, f)
    code, _, _ = tuned.handle_request("/preset/load", "slot=A", params=self.p, now=40.0)
    self.assertEqual(code, 400)
    self.assertIsNone(self.p.get("MpxTuneRescueCap"))
    self.assertIsNone(self.p.get("MpxTuneTFollowOffset"))

  def test_smooth_slew_moves_gradually(self):
    self.p.put("MpxTuneLatSmoothSeconds", "1.8")
    mpx_tune._cache_t = 0.0
    self.assertAlmostEqual(mpx_tune.tune_slewed("LatSmoothSeconds", 0.05), 1.8)
    self.p.put("MpxTuneLatSmoothSeconds", "0.8")
    mpx_tune._cache_t = 0.0
    v = mpx_tune.tune_slewed("LatSmoothSeconds", 1.0)  # slew 0.10 s/s
    self.assertAlmostEqual(v, 1.7, places=5)


if __name__ == "__main__":
  unittest.main()
