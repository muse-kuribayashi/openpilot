import math

import numpy as np
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.common.realtime import DT_CTRL, DT_MDL

MIN_SPEED = 1.0
CONTROL_N = 17
# This is a turn radius smaller than most cars can achieve
MAX_CURVATURE = 0.2
MIN_STABLE_DELAY = 0.3

# EU guidelines
MAX_LATERAL_JERK = 5.0  # m/s^3
MAX_LATERAL_ACCEL_NO_ROLL = 3.0  # m/s^2


def should_stop(v_ego: float, a_target: float) -> bool:
  return bool(v_ego < 0.3 and a_target < 0.1)

def clamp(val, min_val, max_val):
  clamped_val = float(np.clip(val, min_val, max_val))
  return clamped_val, clamped_val != val

def smooth_value(val, prev_val, tau, dt=DT_MDL):
  # A non-finite val still propagates, so the controls guard sees that cycle
  # and disengages; but it must not poison the smoothing state for good
  # (0 * NaN is NaN, so even tau=0 never recovered). Finite inputs unchanged.
  if math.isfinite(val) and not math.isfinite(prev_val):
    return val
  alpha = 1 - np.exp(-dt/tau) if tau > 0 else 1
  return alpha * val + (1 - alpha) * prev_val

def clip_curvature(v_ego, prev_curvature, new_curvature, roll) -> tuple[float, bool]:
  # This function respects ISO lateral jerk and acceleration limits + a max curvature
  v_ego = max(v_ego, MIN_SPEED)
  max_curvature_rate = MAX_LATERAL_JERK / (v_ego ** 2)  # inexact calculation, check https://github.com/commaai/openpilot/pull/24755
  new_curvature = np.clip(new_curvature,
                          prev_curvature - max_curvature_rate * DT_CTRL,
                          prev_curvature + max_curvature_rate * DT_CTRL)

  roll_compensation = roll * ACCELERATION_DUE_TO_GRAVITY
  max_lat_accel = MAX_LATERAL_ACCEL_NO_ROLL + roll_compensation
  min_lat_accel = -MAX_LATERAL_ACCEL_NO_ROLL + roll_compensation
  new_curvature, limited_accel = clamp(new_curvature, min_lat_accel / v_ego ** 2, max_lat_accel / v_ego ** 2)

  new_curvature, limited_max_curv = clamp(new_curvature, -MAX_CURVATURE, MAX_CURVATURE)
  return float(new_curvature), limited_accel or limited_max_curv


def update_desired_curvature(v_ego, prev_curvature, new_curvature, roll, current_curvature, lat_delay,
                             selfdrive_enabled: bool, fault: bool, lateral_inputs=()) -> tuple[float, bool, bool]:
  """clip_curvature with a latched non-finite guard.

  Returns (desired_curvature, curvature_limited, fault). With no fault and
  finite inputs and output this is exactly clip_curvature, unchanged.

  A single NaN used to poison the desired curvature state for good: the
  actuators were zeroed downstream, but nothing warned or disengaged. The
  same silent loss was reachable beside clip_curvature, so the check also
  covers every other numeric input the lateral controllers steer from:
  the current curvature (steering angle, angle offset and vehicle model
  folded in, and not the new curvature while lateral is active), the
  lateral delay, and lateral_inputs (steering angle, angle offset,
  stiffness factor, steer ratio, and torque parameters when used; an
  infinite steer ratio, for one, leaves the current curvature finite).
  A non-finite input or clipped output is never written to the state and
  latches a fault. The fault holds while selfdrive is enabled, preEnabled
  included (controlsd drops latActive, does not feed the controller, and
  marks controlsState invalid, which selfdrived already turns into a
  commIssue soft disable), and clears only on a clean cycle after
  disengagement, re-syncing to new_curvature (the current curvature while
  lateral is inactive) under the same limits so a stale frozen curvature
  is never re-engaged.
  """
  if not all(math.isfinite(v) for v in (v_ego, prev_curvature, new_curvature, roll, current_curvature, lat_delay, *lateral_inputs)):
    return (float(prev_curvature) if math.isfinite(prev_curvature) else 0.0), True, True

  if fault and selfdrive_enabled:
    return float(prev_curvature), True, True

  try:
    if fault:
      # recovery cycle: same accel/curvature limits, no rate limit from the stale state
      desired_curvature, curvature_limited = clip_curvature(v_ego, new_curvature, new_curvature, roll)
    else:
      desired_curvature, curvature_limited = clip_curvature(v_ego, prev_curvature, new_curvature, roll)
  except (OverflowError, ValueError):
    # finite inputs so large the limits arithmetic overflows (not reachable from Float32 messages)
    return float(prev_curvature), True, True

  if not math.isfinite(desired_curvature):
    return float(prev_curvature), True, True
  return desired_curvature, curvature_limited, False


def guard_lateral_output(steer, lateral_output, fault: bool) -> tuple[float, float, bool]:
  """Catch-all for the active lateral controller's output.

  Checked inputs can still overflow inside a controller or a car's
  feedforward. A non-finite steer or lateral output zeroes both and
  latches the same fault as update_desired_curvature, instead of the
  downstream actuator zeroing silently dropping steering.
  """
  if math.isfinite(steer) and math.isfinite(lateral_output):
    return steer, lateral_output, fault
  return 0.0, 0.0, True


def get_accel_from_plan(speeds, accels, t_idxs, action_t=DT_MDL):
  if len(speeds) == len(t_idxs):
    v_now = speeds[0]
    a_now = accels[0]
    if action_t < MIN_STABLE_DELAY:
      v_target = v_now + (action_t / MIN_STABLE_DELAY) * (np.interp(MIN_STABLE_DELAY, t_idxs, speeds) - v_now)
    else:
      v_target = np.interp(action_t, t_idxs, speeds)
    a_target = 2 * (v_target - v_now) / (action_t) - a_now
  else:
    a_target = 0.0
  return a_target

def curv_from_psis(psi_target, psi_rate, vego, action_t):
  vego = np.clip(vego, MIN_SPEED, np.inf)
  curv_from_psi = psi_target / (vego * action_t)
  return 2*curv_from_psi - psi_rate / vego

def get_curvature_from_plan(yaws, yaw_rates, t_idxs, vego, action_t):
  if action_t < MIN_STABLE_DELAY:
    psi_target = (action_t / MIN_STABLE_DELAY) * np.interp(MIN_STABLE_DELAY, t_idxs, yaws)
  else:
    psi_target = np.interp(action_t, t_idxs, yaws)
  psi_rate = yaw_rates[0]
  return curv_from_psis(psi_target, psi_rate, vego, action_t)
