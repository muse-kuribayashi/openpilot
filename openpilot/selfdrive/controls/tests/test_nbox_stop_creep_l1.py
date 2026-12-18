"""Muse Pilot X candidate L1: stop declaration at creep speeds (N-BOX only).

Off-car and synthetic only. Real planner/MPC/longcontrol code, fake inputs,
simple ego dynamics. Background: on 2026-12-18 the car followed a lead to a
stop but never quite stopped: the plan's decel demand saturated around
-0.14 m/s^2 at ~0.39 m/s, the deterministic should_stop gate (v < 0.3 m/s)
was never reached, and the stopping state's hold ramp never engaged while
the gap shrank 4.9 -> 3.3 m. The planner now declares the stop in that
regime (stopped lead, inside the stopping envelope, plan still asking for
decel) so the existing stopping profile holds the car.
"""
import numpy as np

from openpilot.cereal import log
from opendbc.car import structs
from opendbc.car.honda.values import CAR
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.tests.test_nbox_stop_and_go import make_sm, params

RELAXED = log.LongitudinalPersonality.relaxed
DT_PLAN = 0.05
DT_CTRL = 0.01


def creep_planner(CP, v_ego=0.39, d_rel=4.4, v_lead=0.0, e2e=0.5, seconds=10.0):
  planner = LongitudinalPlanner(CP, init_v=v_ego)
  for _ in range(int(seconds / DT_PLAN)):
    planner.update(make_sm(v=v_ego, d=d_rel, v_lead=v_lead, e2e=e2e,
                           personality=RELAXED, model_should_stop=False, v_cruise=40.0))
  return planner


class TestL1StopDeclaration(OpenpilotTestCase):
  def test_declares_stop_at_tonights_creep_point(self):
    # e2e candidate asks for +0.5 (accel), model never says stop: only the
    # new deterministic declaration can set shouldStop here.
    planner = creep_planner(params())
    self.assertTrue(planner.output_should_stop)
    self.assertLess(planner.output_a_target, 0.0)

  def test_scope_limited_to_nbox_openpilot_longitudinal(self):
    for CP in (params(alpha_long=False), params(CAR.HONDA_ACCORD, True)):
      planner = creep_planner(CP)
      self.assertFalse(planner.output_should_stop)

  def test_no_declaration_when_lead_moving(self):
    planner = creep_planner(params(), v_lead=1.0)
    self.assertFalse(planner.output_should_stop)

  def test_no_declaration_outside_stopping_envelope(self):
    # stopped lead 12 m ahead: desired envelope at 0.39 m/s is ~7.2 m
    planner = creep_planner(params(), d_rel=12.0)
    self.assertFalse(planner.output_should_stop)

  def test_no_declaration_above_creep_band(self):
    planner = creep_planner(params(), v_ego=1.0, d_rel=4.4)
    self.assertFalse(planner.output_should_stop)


def run_closed_loop(creep_c, seconds=45.0):
  """Tonight's scene: lead brakes from 36 km/h to a stop 57 m ahead.
  Plant (assumed, labelled): first-order accel lag with tau = CP actuator
  delay, plus an idle-creep term at low speed that a light brake command
  does not fully cancel."""
  CP = params()
  planner = LongitudinalPlanner(CP, init_v=10.0)
  control = LongControl(CP)
  v, x, a_act, out = 10.0, 0.0, 0.0, 0.0
  x_lead = 57.0
  rows = []
  for i in range(int(seconds / DT_PLAN)):
    t = i * DT_PLAN
    v_lead = 10.0 if t < 2.0 else max(0.0, 10.0 - 0.8 * (t - 2.0))
    planner.update(make_sm(v=v, d=max(x_lead - x, 0.1), v_lead=v_lead, e2e=-0.1,
                           personality=RELAXED, model_should_stop=False,
                           long_state=control.long_control_state, v_cruise=50.0))
    cs = structs.CarState()
    cs.vEgo, cs.aEgo = float(v), float(a_act)
    cs.brakePressed = False
    cs.cruiseState.standstill = v < 0.01
    for _ in range(int(DT_PLAN / DT_CTRL)):
      out = float(control.update(True, cs.as_reader(), planner.output_a_target,
                                 planner.output_should_stop, (-3.5, 2.0)))
      a_act += (out - a_act) * (DT_CTRL / CP.longitudinalActuatorDelay)
      a_eff = a_act + (creep_c if (v < 1.2 and a_act > -1.2) else 0.0)
      v = max(0.0, v + a_eff * DT_CTRL)
      x += v * DT_CTRL
      cs.vEgo, cs.aEgo = float(v), float(a_eff)
    x_lead += v_lead * DT_PLAN
    rows.append((t, v, x_lead - x, out, control.long_control_state))
  return rows


class TestL1ClosedLoop(OpenpilotTestCase):
  def test_creep_stall_now_stops_and_holds(self):
    rows = run_closed_loop(creep_c=0.2)
    self.assertGreater(min(r[2] for r in rows), 2.0)  # never reaches the lead
    self.assertEqual(rows[-1][1], 0.0)  # fully stopped at the end
    self.assertTrue(any(r[4] == LongCtrlState.stopping for r in rows if r[0] > 16.0))
    held = [r for r in rows if r[0] > 30.0]
    self.assertTrue(all(r[1] == 0.0 for r in held))  # stays stopped, no creep
    self.assertLess(max(r[2] for r in held) - min(r[2] for r in held), 0.01)

  def test_ideal_plant_still_stops_as_before(self):
    rows = run_closed_loop(creep_c=0.0)
    self.assertEqual(rows[-1][1], 0.0)
    self.assertTrue(3.0 < rows[-1][2] < 9.0)

  def test_accel_command_within_limits(self):
    for creep_c in (0.0, 0.2):
      rows = run_closed_loop(creep_c=creep_c)
      self.assertTrue(all(-3.5 <= r[3] <= 2.0 for r in rows))
      # the hold uses the designed stopAccel floor, never beyond it
      self.assertGreaterEqual(min(r[3] for r in rows), -2.01)


if __name__ == '__main__':
  import unittest
  unittest.main()
