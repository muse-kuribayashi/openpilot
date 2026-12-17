"""Muse Pilot X: AlphaLongitudinalEnabled must only be cleared by card,
using freshly computed CarParams from a positively recognized car.

Regression test for the 2026-12-18 incident: after updating to ee41e5b, the
setting Mo had enabled while parked was wiped on the first ignition because
selfdrived read the previous build's persisted CarParams (where N-BOX had
alphaLongitudinalAvailable=False) and removed the param before card had
published fresh CarParams.
"""
import unittest
from unittest import mock

from opendbc.car import gen_empty_fingerprint
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR

from openpilot.common.params import Params
from openpilot.selfdrive.car.card import Car
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD


def nbox_cp(alpha_avail):
  CP = CarInterface.get_params(CAR.HONDA_NBOX_2G, gen_empty_fingerprint(), [], False, False, docs=False)
  CP.alphaLongitudinalAvailable = alpha_avail
  return CP


class FakeCI:
  def __init__(self, CP):
    self.CP = CP
    self.CC = None
    self.CS = mock.Mock()


class TestAlphaKeep(unittest.TestCase):
  def setUp(self):
    self.params = Params()
    self.params.remove("AlphaLongitudinalEnabled")
    self.params.put_bool("AlphaLongitudinalEnabled", True)

  def tearDown(self):
    self.params.remove("AlphaLongitudinalEnabled")

  def test_selfdrived_does_not_remove_with_unavailable_cp(self):
    # Even if selfdrived is handed a CarParams saying alpha is unavailable
    # (which may be a stale persisted copy), it must not remove the setting.
    sd = SelfdriveD(CP=nbox_cp(alpha_avail=False))
    del sd
    self.assertTrue(self.params.get_bool("AlphaLongitudinalEnabled"))

  def test_card_keeps_setting_for_recognized_alpha_car(self):
    # N-BOX: recognized, alpha available -> setting stays
    c = Car(CI=FakeCI(nbox_cp(alpha_avail=True)), RI=mock.Mock())
    del c
    self.assertTrue(self.params.get_bool("AlphaLongitudinalEnabled"))

  def test_card_clears_setting_for_recognized_unavailable_car(self):
    # Recognized car that genuinely cannot do alpha long -> card clears it
    c = Car(CI=FakeCI(nbox_cp(alpha_avail=False)), RI=mock.Mock())
    del c
    self.assertIsNone(self.params.get("AlphaLongitudinalEnabled"))

  def test_card_does_not_clear_on_recognition_failure(self):
    # Fingerprint failure falls back to mock: not a positive determination,
    # so the setting must survive (transient CAN trouble must not wipe it)
    CP = nbox_cp(alpha_avail=False)
    CP.brand = "mock"
    CP.carFingerprint = "MOCK"
    c = Car(CI=FakeCI(CP), RI=mock.Mock())
    del c
    self.assertTrue(self.params.get_bool("AlphaLongitudinalEnabled"))


if __name__ == "__main__":
  unittest.main()
