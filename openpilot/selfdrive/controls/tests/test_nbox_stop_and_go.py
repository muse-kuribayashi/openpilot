"""Muse Pilot X: N-BOX stop-and-go flavour, off-car and synthetic only.

Real planner/MPC/longcontrol code, fake inputs, simple ego dynamics with no
actuator delay or model. This proves wiring and state transitions, not how
the real car stops or resumes.
"""
from types import SimpleNamespace

import numpy as np

from openpilot.cereal import log
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.accel_boost import get_accel_boost
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState, long_control_state_trans
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import get_T_FOLLOW
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.lib.nbox_longitudinal import NBOX_CAR_FINGERPRINT, nbox_openpilot_longitudinal, nbox_t_follow
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD

RELAXED = log.LongitudinalPersonality.relaxed
STANDARD = log.LongitudinalPersonality.standard
AGGRESSIVE = log.LongitudinalPersonality.aggressive


def params(car=CAR.HONDA_NBOX_2G, alpha_long=True):
  return CarInterface.get_params(car, gen_empty_fingerprint(), [], alpha_long, False, docs=False)


def make_sm(v=10.0, d=30.0, v_lead=10.0, personality=RELAXED, model_should_stop=False,
            e2e=0.5, enabled=True, long_state=LongCtrlState.pid, v_cruise=80.0):
  cs = structs.CarState()
  cs.vEgo, cs.aEgo, cs.vCruise, cs.standstill = float(v), 0.0, float(v_cruise), v < 0.1
  ss = log.SelfdriveState()
  ss.personality, ss.enabled = personality, enabled
  ctl = log.ControlsState()
  ctl.longControlState = long_state
  model = log.ModelDataV2()
  model.init('leadsV3', 2)
  model.action.desiredAcceleration = float(e2e)
  model.action.shouldStop = model_should_stop
  radar = log.RadarState()
  if d is not None:
    radar.leadOne.present = True
    radar.leadOne.dRel, radar.leadOne.vLead, radar.leadOne.modelProb = float(d), float(v_lead), 0.0
  return {'carState': cs.as_reader(), 'selfdriveState': ss.as_reader(), 'controlsState': ctl.as_reader(),
          'modelV2': model.as_reader(), 'radarState': radar.as_reader(),
          'vehicleParameters': log.VehicleParameters().as_reader()}


class TestNboxLongitudinalScope(OpenpilotTestCase):
  def test_fingerprint_matches_opendbc(self):
    self.assertEqual(NBOX_CAR_FINGERPRINT, str(CAR.HONDA_NBOX_2G))
    # Drive+3: relaxed THW anchor 2.65 s at 70 km/h (T + 6.0/v)
    self.assertAlmostEqual(nbox_t_follow("relaxed") + 6.0 / (70 / 3.6), 2.65, places=2)
    self.assertLess(nbox_t_follow("aggressive"), nbox_t_follow("standard"))
    self.assertLess(nbox_t_follow("standard"), nbox_t_follow("relaxed"))

  def test_only_nbox_openpilot_longitudinal(self):
    self.assertTrue(nbox_openpilot_longitudinal(params()))
    self.assertFalse(nbox_openpilot_longitudinal(params(alpha_long=False)))
    self.assertFalse(nbox_openpilot_longitudinal(params(CAR.HONDA_ACCORD, True)))
    self.assertFalse(nbox_openpilot_longitudinal(params(CAR.HONDA_ACCORD, False)))

  def test_t_follow_reaches_mpc_and_does_not_leak(self):
    cases = ((params(), 3.0), (params(alpha_long=False), 1.45), (params(CAR.HONDA_ACCORD, True), 1.45))
    for CP, expected in cases:
      planner = LongitudinalPlanner(CP, init_v=10.0)
      for _ in range(5):
        planner.update(make_sm())
      # MPC parameter column 4 is t_follow, for every horizon step
      np.testing.assert_array_equal(planner.mpc.params[:, 4], expected)
    # Stock values themselves are unchanged
    self.assertEqual((get_T_FOLLOW(RELAXED), get_T_FOLLOW(STANDARD), get_T_FOLLOW(AGGRESSIVE)), (1.45, 1.45, 1.25))

  def test_stock_acc_warning_plan_keeps_stock_t_follow_for_every_personality(self):
    for personality, expected in ((RELAXED, 1.45), (STANDARD, 1.45), (AGGRESSIVE, 1.25)):
      planner = LongitudinalPlanner(params(alpha_long=False), init_v=10.0)
      planner.update(make_sm(personality=personality))
      np.testing.assert_array_equal(planner.mpc.params[:, 4], expected)

  def test_relaxed_has_no_accel_boost(self):
    self.assertEqual(get_accel_boost(RELAXED), (0.0, 0.0))


class TestNboxRelaxedLock(OpenpilotTestCase):
  def selfdrived(self, locked, personality=RELAXED, saved=AGGRESSIVE):
    d = object.__new__(SelfdriveD)
    d.CP = SimpleNamespace(openpilotLongitudinalControl=True)
    d._nbox_relaxed_locked = locked
    d.personality = d._personality_param = personality
    d.put = []
    d.params = SimpleNamespace(get_bool=lambda k: False, get=lambda k, **kw: saved,
                               put=lambda k, v: d.put.append((k, v)))
    d.events = SimpleNamespace(add=lambda e: None)
    return d

  def gap_button(self):
    cs = structs.CarState()
    cs.init('buttonEvents', 1)
    cs.buttonEvents[0].type = structs.CarState.ButtonEvent.Type.gapAdjustCruise
    cs.buttonEvents[0].pressed = False
    return cs.as_reader()

  def test_gap_button_cannot_unlock(self):
    d = self.selfdrived(locked=True)
    for _ in range(5):
      d.update_personality_button(self.gap_button())
    self.assertEqual(d.personality, RELAXED)
    self.assertEqual(d.put, [])  # saved parameter left alone too

  def test_gap_button_still_works_unlocked(self):
    d = self.selfdrived(locked=False)
    d.update_personality_button(self.gap_button())
    self.assertEqual(d.personality, STANDARD)

  def test_param_reread_cannot_unlock(self):
    for locked, expected in ((True, RELAXED), (False, AGGRESSIVE)):
      d = self.selfdrived(locked=locked)
      calls = iter((False, True))
      d.params_thread(SimpleNamespace(is_set=lambda calls=calls: next(calls)))
      self.assertEqual(d.personality, expected)


class TestNboxStopAndGoSynthetic(OpenpilotTestCase):
  def test_state_machine_stop_hold_resume_and_blocks(self):
    trans = long_control_state_trans
    self.assertEqual(trans(True, LongCtrlState.pid, True, False, False), LongCtrlState.stopping)
    self.assertEqual(trans(True, LongCtrlState.stopping, True, False, False), LongCtrlState.stopping)
    self.assertEqual(trans(True, LongCtrlState.stopping, False, False, False), LongCtrlState.pid)
    # Brake pressed or cruise standstill each block the resume on their own
    self.assertEqual(trans(True, LongCtrlState.stopping, False, True, False), LongCtrlState.stopping)
    self.assertEqual(trans(True, LongCtrlState.stopping, False, False, True), LongCtrlState.stopping)
    self.assertEqual(trans(False, LongCtrlState.stopping, False, False, False), LongCtrlState.off)

  def test_model_should_stop_alone_holds_the_plan(self):
    planner = LongitudinalPlanner(params(), init_v=0.0)
    planner.update(make_sm(v=0.0, d=40.0, v_lead=8.0, model_should_stop=True, e2e=1.0, v_cruise=40.0))
    self.assertTrue(planner.output_should_stop)

  def test_closed_loop_stop_hold_resume_steady_gap(self):
    # Synthetic: model candidate fixed at +1.0 m/s^2 and never says stop, so
    # the MPC/cruise candidates and longcontrol do the work. No delay.
    CP = params()
    planner, control = LongitudinalPlanner(CP, init_v=8.0), LongControl(CP)
    v, x, x_lead, v_lead, accel, dt = 8.0, 0.0, 25.0, 0.0, 0.0, 0.05
    trace = []
    for i in range(1200):  # 60 s
      t = i * dt
      if t > 25.0:
        v_lead = min(8.0, v_lead + 1.0 * dt)
      planner.update(make_sm(v=v, d=max(x_lead - x, 0.1), v_lead=v_lead, e2e=1.0,
                             long_state=control.long_control_state, v_cruise=40.0))
      cs = structs.CarState()
      cs.vEgo, cs.aEgo = float(v), float(accel)
      for _ in range(5):  # 100 Hz control under the 20 Hz plan
        accel = float(control.update(True, cs.as_reader(), planner.output_a_target,
                                     planner.output_should_stop, (-3.5, 2.0)))
      trace.append((t, v, x_lead - x, accel, control.long_control_state, planner.fcw))
      v = float(max(0.0, v + accel * dt))
      x, x_lead = x + v * dt, x_lead + v_lead * dt

    self.assertGreater(min(d for _, _, d, *_ in trace), 2.0)  # never reaches the lead
    self.assertFalse(any(fcw for *_, fcw in trace))
    self.assertTrue(all(-3.5 <= a <= 2.0 for _, _, _, a, *_ in trace))
    held = [r for r in trace if 15.0 <= r[0] <= 24.0]
    self.assertTrue(all(r[1] == 0.0 and r[4] == LongCtrlState.stopping for r in held))
    self.assertLess(max(r[2] for r in held) - min(r[2] for r in held), 0.01)  # no creep
    self.assertTrue(3.0 < held[0][2] < 8.0)  # stopped gap, synthetic dynamics
    resumed = [r for r in trace if r[0] > 25.0 and r[1] > 0.5]
    self.assertTrue(resumed and resumed[0][0] < 30.0)  # moves off on its own
    # Steady state at 8 m/s: 3.0 s * 8 m/s + 6.0 m stop distance = 30 m
    self.assertAlmostEqual(trace[-1][1], 8.0, delta=0.3)
    self.assertAlmostEqual(trace[-1][2], 30.0, delta=1.5)
