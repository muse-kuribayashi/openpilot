"""Unit tests for W1 launch assist (lead.present API, L1 hold intact, cap <= 1.15)."""
from types import SimpleNamespace
import unittest

from openpilot.selfdrive.controls.lib.longitudinal_planner import (
  LAUNCH_ACCEL_CAP, lead_confirmed_departing, lead_safe_for_launch,
)


def _lead(present=True, d=6.0, v_lead=1.2, v_rel=0.9, a_lead=0.5):
  return SimpleNamespace(present=present, dRel=d, vLead=v_lead, vRel=v_rel, aLeadK=a_lead)


class TestW1LaunchAssist(unittest.TestCase):
  def test_l1_stop_hold_never_released(self):
    # vLead < 0.8 m/s must NOT release stop-hold
    self.assertFalse(lead_confirmed_departing(_lead(d=6.0, v_lead=0.5, v_rel=0.5, a_lead=0.3)))
    self.assertFalse(lead_confirmed_departing(_lead(present=False)))

  def test_confirmed_departing_lead_releases(self):
    self.assertTrue(lead_confirmed_departing(_lead(d=6.0, v_lead=1.2, v_rel=0.9, a_lead=0.5)))
    # Too close (< 5.0 m) blocks release
    self.assertFalse(lead_confirmed_departing(_lead(d=4.5, v_lead=1.2, v_rel=0.9, a_lead=0.5)))

  def test_lead_safe_for_launch_and_cap_bound(self):
    self.assertTrue(lead_safe_for_launch(_lead(present=False)))
    self.assertTrue(lead_safe_for_launch(_lead(d=5.0, v_rel=0.5, a_lead=0.0)))
    self.assertFalse(lead_safe_for_launch(_lead(d=4.0, v_rel=0.5, a_lead=0.0)))
    self.assertFalse(lead_safe_for_launch(_lead(d=6.0, v_rel=0.5, a_lead=-0.5)))
    self.assertLessEqual(LAUNCH_ACCEL_CAP, 1.15)


if __name__ == "__main__":
  unittest.main()
