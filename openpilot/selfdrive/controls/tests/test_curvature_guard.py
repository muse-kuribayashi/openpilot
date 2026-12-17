import itertools
import math
import random

import numpy as np

from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.common.realtime import DT_CTRL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.drive_helpers import (MAX_CURVATURE, MAX_LATERAL_ACCEL_NO_ROLL, MAX_LATERAL_JERK, MIN_SPEED,
                                                            clamp, clip_curvature, guard_lateral_output, update_desired_curvature)
from openpilot.selfdrive.controls.lib.latcontrol import LatControl

NON_FINITE = (math.nan, math.inf, -math.inf)


def guarded(v_ego, prev, new, roll, enabled, fault, current=0.0, lat_delay=0.2, lateral_inputs=()):
  return update_desired_curvature(v_ego, prev, new, roll, current, lat_delay, enabled, fault, lateral_inputs=lateral_inputs)


def clip_curvature_before_guard(v_ego, prev_curvature, new_curvature, roll):
  # verbatim pre-guard formula: finite behaviour must not move at all
  v_ego = max(v_ego, MIN_SPEED)
  max_curvature_rate = MAX_LATERAL_JERK / (v_ego ** 2)
  new_curvature = np.clip(new_curvature,
                          prev_curvature - max_curvature_rate * DT_CTRL,
                          prev_curvature + max_curvature_rate * DT_CTRL)

  roll_compensation = roll * ACCELERATION_DUE_TO_GRAVITY
  max_lat_accel = MAX_LATERAL_ACCEL_NO_ROLL + roll_compensation
  min_lat_accel = -MAX_LATERAL_ACCEL_NO_ROLL + roll_compensation
  new_curvature, limited_accel = clamp(new_curvature, min_lat_accel / v_ego ** 2, max_lat_accel / v_ego ** 2)

  new_curvature, limited_max_curv = clamp(new_curvature, -MAX_CURVATURE, MAX_CURVATURE)
  return float(new_curvature), limited_accel or limited_max_curv


class TestCurvatureGuard(OpenpilotTestCase):

  def test_safety_limits_unchanged(self):
    assert (MIN_SPEED, MAX_CURVATURE, MAX_LATERAL_JERK, MAX_LATERAL_ACCEL_NO_ROLL) == (1.0, 0.2, 5.0, 3.0)

  def test_finite_matches_before_guard(self):
    speeds = (-5.0, 0.0, 0.3, 1.0, 5.0, 10.0, 15.0, 25.0, 40.0)
    prevs = (-0.2, -0.03, -0.0005, -0.0, 0.0, 0.0005, 0.01, 0.0298, 0.03, 0.2)
    news = (-10.0, -0.2, -0.03, -0.0005, 0.0, 0.0005, 0.001, 0.03, 0.2, 10.0)
    rolls = (-0.3, -0.05, 0.0, 0.1, 0.3)
    for v_ego, prev, new, roll, active in itertools.product(speeds, prevs, news, rolls, (True, False)):
      expected = clip_curvature_before_guard(v_ego, prev, new, roll)
      desired, limited, fault = guarded(v_ego, prev, new, roll, active, False)
      assert (desired, limited) == expected, (v_ego, prev, new, roll, active)
      assert not fault

  def test_finite_boundaries(self):
    rate_step = MAX_LATERAL_JERK / 10.0 ** 2 * DT_CTRL  # one cycle at 10 m/s
    cases = [
      (10.0, 0.0, rate_step, 0.0), (10.0, 0.0, -rate_step, 0.0),           # exactly the jerk limit
      (10.0, 0.0, rate_step * 1.000001, 0.0), (10.0, 0.0, rate_step * 0.999999, 0.0),
      (10.0, 0.03, 0.03, 0.0), (10.0, -0.03, -0.03, 0.0),                   # exactly the accel limit
      (1.0, 0.2, 0.2, 0.0), (1.0, -0.2, -0.2, 0.0),                         # exactly max curvature
      (0.0, 0.0, 0.2, 0.0), (MIN_SPEED, 0.0, -0.2, 0.0),                    # min speed clamp
      (15.0, 0.0, 5e-324, 0.0), (15.0, -0.0, -0.0, -0.0),                   # subnormal, signed zero
    ]
    for v_ego, prev, new, roll in cases:
      desired, limited, fault = guarded(v_ego, prev, new, roll, True, False)
      assert (desired, limited) == clip_curvature_before_guard(v_ego, prev, new, roll), (v_ego, prev, new, roll)
      assert not fault

  def test_finite_trajectory_matches_before_guard(self):
    rng = random.Random(20261217)
    desired = expected = 0.0
    for _ in range(2000):
      v_ego, new, roll = rng.uniform(0, 35), rng.uniform(-0.25, 0.25), rng.uniform(-0.2, 0.2)
      expected, expected_limited = clip_curvature_before_guard(v_ego, expected, new, roll)
      desired, limited, fault = guarded(v_ego, desired, new, roll, True, False)
      assert (desired, limited, fault) == (expected, expected_limited, False)

  def test_non_finite_never_written(self):
    base = [15.0, 0.01, 0.012, 0.02]  # v_ego, prev, new, roll
    for idx, bad, active in itertools.product(range(4), NON_FINITE, (True, False)):
      args = list(base)
      args[idx] = bad
      desired, limited, fault = guarded(*args, active, False)
      assert fault and limited, (args, active)
      # finite state held as-is; a poisoned prev is dropped to 0, never kept
      assert desired == (0.0 if idx == 1 else 0.01), (args, active)

  def test_fault_latches_while_enabled(self):
    desired, _, fault = guarded(15.0, 0.01, math.nan, 0.0, True, False)
    assert (desired, fault) == (0.01, True)
    # clean inputs afterwards do not silently resume steering: the fault
    # (and with it controlsState invalid -> commIssue) holds until disengagement
    for _ in range(1000):
      desired, limited, fault = guarded(15.0, desired, -0.02, 0.0, True, fault)
      assert (desired, limited, fault) == (0.01, True, True)

  def test_recovery_only_after_disengagement(self):
    desired, _, fault = guarded(15.0, 0.01, math.inf, 0.0, True, False)
    assert fault
    # still bad while disabled: no recovery, entry stays blocked
    desired, _, fault = guarded(15.0, desired, math.nan, 0.0, False, fault)
    assert (desired, fault) == (0.01, True)
    # clean cycle while disabled: fault clears and the state re-syncs to the
    # current curvature under the same limits, not the stale frozen 0.01
    desired, limited, fault = guarded(15.0, desired, -0.01, 0.0, False, fault)
    assert not fault
    assert (desired, limited) == clip_curvature(15.0, -0.01, -0.01, 0.0) == (-0.01, False)
    # and normal finite behaviour resumes exactly
    for new in (0.02, 0.02, -0.05, 0.0):
      expected = clip_curvature_before_guard(15.0, desired, new, 0.0)
      desired, limited, fault = guarded(15.0, desired, new, 0.0, True, fault)
      assert (desired, limited, fault) == (*expected, False)

  def test_fault_while_disabled(self):
    # latActive off (new is the current curvature): a bad roll still faults,
    # so entry is blocked instead of engaging on a poisoned state
    desired, _, fault = guarded(5.0, 0.005, 0.005, math.nan, False, False)
    assert (desired, fault) == (0.005, True)
    desired, _, fault = guarded(5.0, desired, 0.004, 0.0, False, fault)
    assert (desired, fault) == (0.004, False)

  def test_adversarial_finite(self):
    # Float32-sized extremes stay bounded by the unchanged limits
    for v_ego, prev, new, roll in [(3.4e38, 0.01, 3.4e38, 0.0), (15.0, 0.01, -3.4e38, 0.0),
                                   (15.0, 0.01, 0.0, 3.4e38), (15.0, 0.01, 0.0, -3.4e38),
                                   (15.0, 3.4e38, 0.0, 0.0), (1e-38, 0.0, 3.4e38, 0.0)]:
      desired, _, fault = guarded(v_ego, prev, new, roll, True, False)
      assert math.isfinite(desired) and abs(desired) <= MAX_CURVATURE, (v_ego, prev, new, roll, desired)
      assert not fault
    # beyond Float32, the limits arithmetic itself overflows: fault, state held
    desired, limited, fault = guarded(1e308, 0.01, 0.0, 0.0, True, False)
    assert (desired, limited, fault) == (0.01, True, True)

  def test_current_curvature_and_lat_delay(self):
    # beside clip_curvature: while lateral is active the new curvature is the
    # model's, so a bad steering angle / vehicle model shows up only in the
    # current curvature, and a bad lateral delay only in lat_delay. Both used
    # to reach the controllers (NaN PID error, int(NaN) delay frames)
    for bad in NON_FINITE:
      for kwargs in ({"current": bad}, {"lat_delay": bad}):
        desired, limited, fault = guarded(15.0, 0.01, 0.012, 0.02, True, False, **kwargs)
        assert (desired, limited, fault) == (0.01, True, True), kwargs
        # latched like any other fault: clean cycles do not resume while enabled
        desired, _, fault = guarded(15.0, desired, 0.012, 0.02, True, fault)
        assert (desired, fault) == (0.01, True)
        # and recovery still needs a clean cycle after disengagement
        desired, _, fault = guarded(15.0, desired, 0.004, 0.0, False, fault, current=0.004)
        assert (desired, fault) == (0.004, False)

  def test_lateral_inputs(self):
    # steering angle, angle offset, stiffness, steer ratio, torque params:
    # an infinite steer ratio leaves the current curvature finite, so these
    # are checked as themselves, not only through it
    clean = (12.0, 0.5, 1.0, 15.0, 1.0, 0.0, 0.1)
    desired, _, fault = guarded(15.0, 0.01, 0.012, 0.0, True, False, lateral_inputs=clean)
    assert not fault
    for idx, bad in itertools.product(range(len(clean)), NON_FINITE):
      inputs = list(clean)
      inputs[idx] = bad
      desired, limited, fault = guarded(15.0, 0.01, 0.012, 0.0, True, False, lateral_inputs=tuple(inputs))
      assert (desired, limited, fault) == (0.01, True, True), inputs

  def test_lateral_output_catch_all(self):
    assert guard_lateral_output(0.5, -3.0, False) == (0.5, -3.0, False)
    assert guard_lateral_output(0.0, 0.0, True) == (0.0, 0.0, True)
    for bad in NON_FINITE:
      assert guard_lateral_output(bad, 1.0, False) == (0.0, 0.0, True)
      assert guard_lateral_output(1.0, bad, False) == (0.0, 0.0, True)

  def test_reset_fault_drops_integrator(self):
    class DummyPid:
      def __init__(self):
        self.i = math.nan
      def reset(self):
        self.i = 0.0

    class Dummy(LatControl):
      def __init__(self):
        self.sat_time = 1.0
        self.pid = DummyPid()
      def update(self, *args):
        pass

    lac = Dummy()
    lac.reset()  # the normal reset must keep finite re-engage behaviour
    assert math.isnan(lac.pid.i)
    lac.reset_fault()
    assert (lac.sat_time, lac.pid.i) == (0.0, 0.0)
    lac.pid = None  # curvature controller without a PID
    lac.reset_fault()
