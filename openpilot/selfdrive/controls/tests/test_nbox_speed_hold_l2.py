"""Muse Pilot X candidate L2: N-BOX speed holding (finding 4, 2026-12-18).

Measured on the car: no lead, cruise set ~90 km/h, the plan's demand stayed
at +0.05..+0.14 m/s^2 while the speed sank 74 -> 61 km/h in ~23 s, and the
control correction term was zero in every window checked. Two layers cause
it, both verified in this tree:

1. Planner: the output is min(MPC, cruise, e2e). The cruise candidate is
   the only one that encodes the speed error (it sat at the +2.0 clip in
   this scene) and it is discarded whenever the model's desired
   acceleration is smaller, so a_target itself carries no speed feedback.
2. LongControl: its PID is built with kp = 0 and, for Bosch Hondas, the
   integral tuning is never set (kiBP/kiV stay at the [0.] default - the
   values are only assigned in the non-Bosch branch of the Honda
   interface), so the output is the feedforward a_target identically and
   even the designed accel-error feedback has zero gain.

The fix gives HONDA_NBOX_2G the same integral tuning Honda assigns its
non-Bosch cars in the same file, restoring the designed feedback path.
No accel limits, gas tables or planner composition change. Off-car and
synthetic only: the plant below is a labelled assumption (first-order
actuator lag + v^2 drag), not a model of the real car.
"""
import numpy as np

from opendbc.car import structs
from opendbc.car.honda.values import CAR
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.tests.test_nbox_stop_and_go import params, make_sm

LIMITS = (-3.5, 2.0)  # BOSCH_ACCEL_MIN/MAX, what controlsd passes for this car
DT_PLAN, DT_CTRL = 0.05, 0.01


def car_state(v, a, standstill=False):
  cs = structs.CarState()
  cs.vEgo, cs.aEgo = float(v), float(a)
  cs.brakePressed = False
  cs.cruiseState.standstill = standstill
  return cs.as_reader()


class TestL2TuningScope(OpenpilotTestCase):
  def test_nbox_gets_honda_integral_tuning(self):
    for alpha in (True, False):
      CP = params(alpha_long=alpha)
      self.assertEqual(list(CP.longitudinalTuning.kiBP), [0., 5., 35.])
      np.testing.assert_allclose(list(CP.longitudinalTuning.kiV), [1.2, 0.8, 0.5])

  def test_other_bosch_honda_unchanged(self):
    CP = params(CAR.HONDA_ACCORD, True)  # Bosch, not N-BOX
    self.assertEqual(list(CP.longitudinalTuning.kiBP), [0.])
    self.assertEqual(list(CP.longitudinalTuning.kiV), [0.])

  def test_nidec_honda_unchanged(self):
    CP = params(CAR.HONDA_CIVIC, True)  # non-Bosch branch, stock values
    self.assertEqual(list(CP.longitudinalTuning.kiBP), [0., 5., 35.])
    np.testing.assert_allclose(list(CP.longitudinalTuning.kiV), [1.2, 0.8, 0.5])


class TestL2LongControlFeedback(OpenpilotTestCase):
  def test_persistent_accel_error_integrates_up_to_limit(self):
    control = LongControl(params())
    out = 0.0
    for _ in range(2300):  # 23 s at 100 Hz, tonight's constant error +0.30
      out = float(control.update(True, car_state(20.0, -0.20), 0.10, False, LIMITS))
    self.assertGreater(out, 0.10)  # correction is no longer identically zero
    self.assertLessEqual(out, LIMITS[1])  # and never beyond the accel limit

  def test_zero_error_means_pure_feedforward(self):
    control = LongControl(params())
    for _ in range(500):
      out = float(control.update(True, car_state(20.0, 0.10), 0.10, False, LIMITS))
    self.assertAlmostEqual(out, 0.10, places=6)

  def test_zero_gain_car_stays_feedforward_only(self):
    # Documents the pre-fix mechanism on an unchanged Bosch car.
    control = LongControl(params(CAR.HONDA_ACCORD, True))
    for _ in range(2300):
      out = float(control.update(True, car_state(20.0, -0.20), 0.10, False, LIMITS))
    self.assertAlmostEqual(out, 0.10, places=6)


def run_cruise_scene(CP, e2e=0.10, c_drag=6.0e-4, seconds=90.0, v0=20.5, v_cruise_kph=90.0):
  planner, control = LongitudinalPlanner(CP, init_v=v0), LongControl(CP)
  v, a_trac, a_net, out = v0, 0.0, 0.0, 0.0
  vs, outs = [], []
  for i in range(int(seconds / DT_PLAN)):
    sm = make_sm(v=v, d=None, e2e=e2e, model_should_stop=False,
                 long_state=control.long_control_state, v_cruise=v_cruise_kph)
    planner.update(sm)
    for _ in range(int(DT_PLAN / DT_CTRL)):
      out = float(control.update(True, car_state(v, a_net), planner.output_a_target,
                                 planner.output_should_stop, LIMITS))
      a_trac += (out - a_trac) * (DT_CTRL / CP.longitudinalActuatorDelay)
      a_net = a_trac - c_drag * v * v
      v = max(0.0, v + a_net * DT_CTRL)
    vs.append(v)
    outs.append(out)
  return np.array(vs), np.array(outs)


class TestL2ClosedLoopSpeedHold(OpenpilotTestCase):
  def test_speed_recovers_and_holds_instead_of_sinking(self):
    vs, outs = run_cruise_scene(params())
    self.assertGreater(vs[int(23 / DT_PLAN)] * 3.6, 74.0)  # no sink at tonight's 23 s mark
    self.assertTrue(87.0 < vs[-1] * 3.6 < 91.0)  # settles at the set speed
    self.assertLessEqual(vs.max() * 3.6, 91.0)  # no overshoot worth the name
    self.assertTrue(np.all(outs <= LIMITS[1]) and np.all(outs >= LIMITS[0]))

  def test_weakest_measured_demand_still_recovers(self):
    vs, _ = run_cruise_scene(params(), e2e=0.05, seconds=150.0)
    self.assertTrue(87.0 < vs[-1] * 3.6 < 91.0)


class TestL2DoesNotBreakL1Stop(OpenpilotTestCase):
  def run_stop_scene(self, standstill_flag):
    # L1 experiment 3's scene and harness assumptions: lead brakes 36 -> 0
    # km/h from 57 m, plant has an idle-creep term (+0.20) at very low
    # speed, and aEgo is the measured accel (creep included), as on the car.
    CP = params()
    planner, control = LongitudinalPlanner(CP, init_v=10.0), LongControl(CP)
    v, x, a_act, out = 10.0, 0.0, 0.0, 0.0
    x_lead = 57.0
    stopping_time = 0.0
    for i in range(int(45.0 / DT_PLAN)):
      t = i * DT_PLAN
      v_lead = 10.0 if t < 2.0 else max(0.0, 10.0 - 0.8 * (t - 2.0))
      sm = make_sm(v=v, d=max(x_lead - x, 0.1), v_lead=v_lead, e2e=-0.1,
                   model_should_stop=False, long_state=control.long_control_state, v_cruise=50.0)
      planner.update(sm)
      for _ in range(int(DT_PLAN / DT_CTRL)):
        a_eff = a_act + (0.20 if (v < 1.2 and a_act > -1.2) else 0.0)
        out = float(control.update(True, car_state(v, a_eff, standstill_flag and v < 0.01),
                                   planner.output_a_target, planner.output_should_stop, LIMITS))
        a_act += (out - a_act) * (DT_CTRL / CP.longitudinalActuatorDelay)
        a_eff = a_act + (0.20 if (v < 1.2 and a_act > -1.2) else 0.0)
        v = max(0.0, v + a_eff * DT_CTRL)
        x += v * DT_CTRL
      x_lead += v_lead * DT_PLAN
      if control.long_control_state == LongCtrlState.stopping:
        stopping_time += DT_PLAN
    return v, x_lead - x, stopping_time

  def test_stop_scene_still_stops_and_holds_with_creep(self):
    # Same standstill assumption as L1's own harness (cruiseState.standstill
    # once stopped). L1 + L2 must still reach a full stop and hold it.
    v, gap, stopping_time = self.run_stop_scene(standstill_flag=True)
    self.assertEqual(v, 0.0)  # full stop, no creep-through
    self.assertGreater(stopping_time, 10.0)  # the hold actually engaged
    self.assertTrue(3.5 < gap < 7.5)  # stopped gap in the designed envelope

  def test_stop_hold_without_standstill_flag_is_not_worse_than_before_l2(self):
    # Pre-existing L1-side hole, documented in L2-SPEED-HOLD-20261219.md:
    # if cruiseState.standstill never asserts, the planner overwrites
    # mpc.source with the min() winner, so at v=0 the e2e win disables
    # L1's gate and the deterministic should_stop (a_mpc ~ +0.14 there)
    # also fails - the hold can release and the gap ratchets down. With
    # ki = 0 this scene ends still creeping (v ~ 0.22, gap shrinking);
    # L2's integral at least brings this synthetic shape back to a stop.
    # This asserts L2 does not worsen it; closing the hole itself is a
    # separate candidate, not part of L2.
    v, gap, _ = self.run_stop_scene(standstill_flag=False)
    self.assertEqual(v, 0.0)
    self.assertGreater(gap, 3.0)
