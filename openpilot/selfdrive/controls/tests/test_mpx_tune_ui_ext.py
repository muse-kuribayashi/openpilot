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


if __name__ == "__main__":
  unittest.main()
