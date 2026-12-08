#!/usr/bin/env python3
import math
from numbers import Number

from cereal import car, log
import cereal.messaging as messaging
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, DT_CTRL, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog

from opendbc.car.car_helpers import interfaces
from opendbc.car.vehicle_model import VehicleModel
from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from openpilot.selfdrive.controls.lib.latcontrol_pid import LatControlPID
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle, STEER_ANGLE_SATURATION_THRESHOLD
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.modeld.modeld import LAT_SMOOTH_SECONDS
from openpilot.selfdrive.locationd.helpers import PoseCalibrator, Pose

from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt

State = log.SelfdriveState.OpenpilotState
LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

ACTUATOR_FIELDS = tuple(car.CarControl.Actuators.schema.fields.keys())

# local mod (2026-12-08): N-BOX only - curvature-proportional outward path offset.
# Evidence (2026-12-07 evening drive, route 4a, latActive, >=40 km/h, lane prob > 0.5):
# the car sat inside the curve by 0.22 m (right curves) / 0.31 m (left curves) at the
# current position - a net inside component of 0.23-0.30 m after removing the +0.09 m
# straight-line left bias (not touched here) - while the offset vanished at 10 m
# lookahead, i.e. a path-geometry problem, not a tracking-lag problem.
# Calibration: median |curvature| of the curve-class samples was 6.4e-4 (R ~1560 m);
# the gain makes that median curve command a 0.25 m offset, capped at 0.20 m.
PATH_OFFSET_GAIN = 390.0  # [m^2] commanded outward offset per unit curvature
PATH_OFFSET_MAX = 0.20    # [m] maximum commanded outward offset


def apply_outward_path_offset(curvature):
  # Shifting the target path outward by delta is equivalent to following a concentric
  # arc whose radius is larger by delta: kappa' = kappa / (1 + |kappa| * delta).
  # The sign is preserved and |kappa| always shrinks, so the correction points outward
  # for both curve directions, and it is exactly zero on straights (kappa = 0).
  delta = min(PATH_OFFSET_GAIN * abs(curvature), PATH_OFFSET_MAX)
  return curvature / (1.0 + abs(curvature) * delta)


# local mod (2026-12-08): N-BOX only - lane-centre low-frequency anchor with curvature fade.
# Evidence (2026-12-07 evening drive, route 4a): the model path itself wanders around the
# lane centre at a 13-19 s period (band RMS 0.06 m at ~50 km/h, 0.11-0.17 m at ~70 km/h)
# and the car follows it faithfully (path band RMS ~= 0.95x car band RMS, r = -0.99), so
# the fix anchors the path to the lane centre: the slow (tau = 2 s; 3 s in the first
# verified design, see the ANCHOR_TAU comment) component of the
# path-vs-centre deviation at 10 m is subtracted from the commanded path, capped at
# +-0.15 m. The plain anchor saturates on genuine curves, where the deviation is the
# car's own inside offset (median +0.26 m) carried into the path - that offset is the
# outward path offset's job (above), so a curvature fade separates the two: the anchor
# is fully open below |curvature| = 4.98e-4 and fully closed above 5.33e-4 (smoothed
# |curvature|, tau 0.5 s; thresholds are the measured p95 of the sway sections and p25
# of the genuine-curve sections of the same drive). Subtracting the constant-curvature
# geometric component (0.5*k*L^2) instead was tested first and failed: it removes only
# ~0.05 m of the 0.26 m curve deviation. Offline verification of this design on the
# same drive: genuine-curve anchor output median 0.000 m / inside mean +0.026 m,
# sway band RMS -35.5% (40-60 km/h) and -12.2% (60-75 km/h), centre-deviation p99
# 0.706 -> 0.679 m. See drive-20261207-evening/BUILD-20261208-LATERAL-ANCHOR2.md.
ANCHOR_TAU = 2.0            # [s] low-pass on the path-vs-lane-centre deviation (was 3.0 at introduction;
                            # 2.0 from the 2026-12-08 night build - replay on the anchor-free 2026-12-08
                            # morning drive: sway band RMS -30.5% (40-60) / -6.2% (60-75 short section)
                            # vs -25.2% / -3.3% at tau = 3.0, p95/p99 and curve stats unchanged.
                            # See drive-20261208-night/BUILD-20261208-NIGHT.md)
ANCHOR_CAP = 0.15           # [m] correction cap at the lookahead point
ANCHOR_GAIN_TAU = 0.4       # [s] gain fade in/out (guard drops, curvature fade moves)
ANCHOR_CURV_TAU = 0.5       # [s] smoothing of |curvature| feeding the fade
ANCHOR_CURV_LO = 0.000498   # [1/m] anchor fully open at/below this smoothed |curvature|
ANCHOR_CURV_HI = 0.000533   # [1/m] anchor fully closed at/above this smoothed |curvature|
ANCHOR_LOOKAHEAD = 10.0     # [m] where the deviation is measured
ANCHOR_PROB_MIN = 0.5       # both ego lane-line probabilities must exceed this
ANCHOR_WIDTH0_RANGE = (2.0, 5.5)    # [m] plausible lane width at 0 m
ANCHOR_WIDTH10_RANGE = (2.4, 5.0)   # [m] plausible lane width at 10 m
ANCHOR_WIDTH_STEP_MAX = 1.2         # [m] |width(10 m) - width(0 m)|, rejects forks/merges


def _interp_y(xs, ys, xq):
  # Linear interpolation of a model XY curve at xq. NaN when the curve is unusable.
  if len(xs) < 2 or len(xs) != len(ys):
    return float('nan')
  if xq <= xs[0]:
    return float(ys[0])
  for i in range(1, len(xs)):
    if xq <= xs[i]:
      if xs[i] <= xs[i - 1]:
        return float(ys[i])
      return float(ys[i - 1] + (ys[i] - ys[i - 1]) * (xq - xs[i - 1]) / (xs[i] - xs[i - 1]))
  return float(ys[-1])


def lane_anchor_update(state, dev, guard_ok, abs_curv, dt):
  """One step of the lane-centre anchor. state = (lp, gain, abs_curv_smooth).
  Returns (new_state, curvature_bias). Pure function of its inputs so the exact
  production math can be replayed offline against logged data.
  A bias of -c * 2 / L^2 shifts the path by -c at the lookahead L (sign calibrated
  against logged desiredCurvature vs path curvature: slope +0.75, corr +0.95)."""
  lp, gain, abs_curv_smooth = state
  abs_curv_smooth += (abs_curv - abs_curv_smooth) * (1.0 - math.exp(-dt / ANCHOR_CURV_TAU))
  fade = min(max((ANCHOR_CURV_HI - abs_curv_smooth) / (ANCHOR_CURV_HI - ANCHOR_CURV_LO), 0.0), 1.0)
  # The low-pass only learns while the anchor is fully open, so curve deviation
  # is never charged into the filter while the fade is closed.
  if guard_ok and fade >= 0.999:
    lp += (dev - lp) * (1.0 - math.exp(-dt / ANCHOR_TAU))
  target = fade if guard_ok else 0.0
  gain += (target - gain) * (1.0 - math.exp(-dt / ANCHOR_GAIN_TAU))
  correction = min(max(lp, -ANCHOR_CAP), ANCHOR_CAP) * gain
  return (lp, gain, abs_curv_smooth), -correction * 2.0 / ANCHOR_LOOKAHEAD ** 2


# local mod (2026-12-08 night, round 2): N-BOX only - fast path-centring channel,
# companion to the lane anchor above. Round-2 characterisation of the 2026-12-07/08
# drives (comma-four-data/lat-deepdive2-20261208): the off-centre path is a PARALLEL
# SHIFT, not a rotation or curve-shape artefact (dev(x) is flat 0-10 m and relaxes
# only beyond ~15 m; the shift component carries corr 0.98-0.99 of dev10), and the
# deviation is born in the loop, not in perception: the model path in the car frame
# is nearly frozen frame to frame (1 s step std 0.018-0.022 m) while the perceived
# centre moves rigidly with the car (a translation+yaw fit explains >=98% of its
# step variance; non-rigid residual <= 0.009 m) - the path is re-planned from the
# car's current pose every frame and contains no centre-restoring term, so any car
# offset persists in the deviation until the anchor biases it back. A slow learned
# channel on top of the anchor (tau = 25 s, round 1) failed exactly where this
# matters: on the sway-dominated 2026-12-07 return its correction was ~90 deg out
# of phase in the 0.03-0.10 Hz band, and neither phase lead (up to 10 s) nor
# sway-energy gating of the learning rescued it (gated-open = the same harm,
# gated-closed = no effect). This channel therefore does NOT learn: it feeds the
# current deviation forward through only a tau = 0.5 s noise filter (per-frame dev
# steps measure 0.017-0.022 m std; the filter cuts the correction's per-frame step
# p95 from 0.012 m at tau = 0 to ~0.006 m) with a tight speed-shaped cap (0.08 m
# at <=40 km/h, 0.12 m at >=60 km/h; +-0.10 m flat through round 2), the anchor's
# guards, and its OWN tighter curvature fade (fully open <= 3.0e-4, closed
# >= 4.5e-4, below the anchor's band) so genuine curves stay with the outward
# path offset and the anchor. Gain ramps in over 1.2 s (2 s through round 2; the
# round-1 slow channel's 6 s ramp never reached authority inside short city
# guard windows, and round 3 showed 1.2 s strictly better), out over
# 0.5 s when the fade closes, and bleeds over 5 s on guard drops; while the
# driver steers, the input is frozen and held off for 3 s after, so intentional
# lateral moves are never chased. Offline replay on the two anchor-free drives
# (round-1 harness, counterfactual off0 + 0.95*c): sway band RMS vs the anchor
# alone -22% / -7% (40-60 / 60-75, 2026-12-07) and -21% / -6% (2026-12-08
# morning), residual |dev| p95 and frac>0.20 improved on BOTH drives, curve
# inside-mean +0.002/+0.005 and |c| p90 +0.006/+0.011 (inside the pre-set
# +0.01/+0.02 tolerance), centre-deviation p99 unchanged, combined-correction
# saturation 0%. See LAT-DEEPDIVE2-20261208.md. Round 3 (LAT-DEEPDIVE3-20261208.md):
# the residual left after this channel lives mostly where the stack is faded
# out by design (genuine curves are 54-76% of the residual time) or where the
# anchor is saturated inside the fade band; of the refinements tested against
# the same acceptance bar, only the faster ramp-in (above) and the speed-shaped
# cap cleared it on both drives (residual frac>0.20 0.215->0.212 and
# 0.134->0.132, city off p95 0.158->0.150 on 2026-12-07, no band/curve/p99
# regression). A fade-shaped cap boost to 0.18 m and a wider fast fade were
# rejected (40-60 band RMS and curve p90 worsened).
CENTERF_TAU_IN = 0.5          # [s] noise filter on the current deviation (no learning)
CENTERF_CAP_CITY = 0.08       # [m] fast-channel cap at <=40 km/h (round 3: speed-shaped cap,
CENTERF_CAP_HWY = 0.12        # [m] 0.12 at >=60 km/h, linear blend between; total with the
                              # anchor: 0.23 m city / 0.27 m highway)
CENTERF_GAIN_IN_TAU = 1.2     # [s] gain ramp-in (2.0 through round 2; 1.2 from round 3)
CENTERF_GAIN_OUT_TAU = 0.5    # [s] gain ramp-out when the curvature fade closes
CENTERF_GAIN_HOLD_TAU = 5.0   # [s] gain bleed-out on guard drops on a straight
CENTERF_CURV_LO = 0.00030     # [1/m] fast channel fully open at/below this smoothed |curvature|
CENTERF_CURV_HI = 0.00045     # [1/m] fast channel fully closed at/above this
CENTERF_TORQUE_HOLDOFF = 3.0  # [s] input hold-off after driver steering ends


def lane_center_fast_update(state, dev, guard_ok, torque_pressed, abs_curv, dt, v_ego):
  """One step of the fast centring channel. state = (lp_in, gain, abs_curv_smooth,
  holdoff). Returns (new_state, curvature_bias). Pure function of its inputs so
  the exact production math can be replayed offline against logged data. The
  curvature smoothing duplicates lane_anchor_update's (same tau) so the fade is
  computed from the same input; the fade BAND is this channel's own, tighter one.
  v_ego [m/s] shapes the correction cap (see CENTERF_CAP_*)."""
  lp_in, gain, abs_curv_smooth, holdoff = state
  abs_curv_smooth += (abs_curv - abs_curv_smooth) * (1.0 - math.exp(-dt / ANCHOR_CURV_TAU))
  fade = min(max((CENTERF_CURV_HI - abs_curv_smooth) / (CENTERF_CURV_HI - CENTERF_CURV_LO), 0.0), 1.0)
  if torque_pressed:
    holdoff = CENTERF_TORQUE_HOLDOFF
    # lp_in frozen: do not chase the driver's move. The gain still follows the
    # fade below, so the channel leaves promptly if the driver steers into a curve.
  else:
    if holdoff > 0.0:
      holdoff = max(holdoff - dt, 0.0)
    elif guard_ok:
      lp_in += (dev - lp_in) * (1.0 - math.exp(-dt / CENTERF_TAU_IN))
  target = fade if guard_ok else 0.0
  if target > gain:
    gain_tau = CENTERF_GAIN_IN_TAU
  elif fade < 0.999:
    gain_tau = CENTERF_GAIN_OUT_TAU    # curvature-driven: leave promptly
  else:
    gain_tau = CENTERF_GAIN_HOLD_TAU   # guard drop on a straight: bleed slowly
  gain += (target - gain) * (1.0 - math.exp(-dt / gain_tau))
  v_kmh = v_ego * 3.6
  cap_frac = min(max((v_kmh - 40.0) / 20.0, 0.0), 1.0)
  cap = CENTERF_CAP_CITY + (CENTERF_CAP_HWY - CENTERF_CAP_CITY) * cap_frac
  correction = min(max(lp_in, -cap), cap) * gain
  return (lp_in, gain, abs_curv_smooth, holdoff), -correction * 2.0 / ANCHOR_LOOKAHEAD ** 2


class Controls(ControlsExt):
  def __init__(self) -> None:
    self.params = Params()
    cloudlog.info("controlsd is waiting for CarParams")
    self.CP = messaging.log_from_bytes(self.params.get("CarParams", block=True), car.CarParams)
    cloudlog.info("controlsd got CarParams")

    # Initialize sunnypilot controlsd extension and base model state
    ControlsExt.__init__(self, self.CP, self.params)

    self.CI = interfaces[self.CP.carFingerprint](self.CP, self.CP_SP)

    self.sm = messaging.SubMaster(['liveDelay', 'liveParameters', 'liveTorqueParameters', 'modelV2', 'selfdriveState',
                                   'liveCalibration', 'livePose', 'longitudinalPlan', 'lateralManeuverPlan', 'carState', 'carOutput',
                                   'driverMonitoringState', 'onroadEvents', 'driverAssistance', 'liveDelay'] + self.sm_services_ext,
                                  poll='selfdriveState')
    self.pm = messaging.PubMaster(['carControl', 'controlsState'] + self.pm_services_ext)

    self.steer_limited_by_safety = False
    self.curvature = 0.0
    self.desired_curvature = 0.0
    self.anchor_state = (0.0, 0.0, 0.0)  # lane-centre anchor (lp, gain, |curv| smooth), N-BOX only
    self.center_fast_state = (0.0, 0.0, 0.0, 0.0)  # fast centring channel (lp_in, gain, |curv| smooth, holdoff), N-BOX only

    self.pose_calibrator = PoseCalibrator()
    self.calibrated_pose: Pose | None = None

    self.LoC = LongControl(self.CP, self.CP_SP)
    self.VM = VehicleModel(self.CP)
    self.LaC: LatControl
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      self.LaC = LatControlAngle(self.CP, self.CP_SP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'pid':
      self.LaC = LatControlPID(self.CP, self.CP_SP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'torque':
      self.LaC = LatControlTorque(self.CP, self.CP_SP, self.CI, DT_CTRL)

    self.LaC = ControlsExt.initialize_lateral_control(self, self.LaC, self.CI, DT_CTRL)

  def update(self):
    self.sm.update(15)
    if self.sm.updated["liveCalibration"]:
      self.pose_calibrator.feed_live_calib(self.sm['liveCalibration'])
    if self.sm.updated["livePose"]:
      device_pose = Pose.from_live_pose(self.sm['livePose'])
      self.calibrated_pose = self.pose_calibrator.build_calibrated_pose(device_pose)

  def update_lane_anchor(self, model_v2, CS, lat_active):
    # Deviation and guards for lane_anchor_update, computed from the live model
    # exactly as in the offline verification: path y minus lane-centre y at 10 m,
    # both ego lane lines probable, lane width plausible and consistent between
    # 0 m and 10 m (rejects forks, merges and one-sided line loss), no lane
    # change in progress, car moving and not at standstill.
    dev = float('nan')
    probs_ok = False
    width_ok = False
    if len(model_v2.laneLineProbs) >= 3:
      probs_ok = model_v2.laneLineProbs[1] > ANCHOR_PROB_MIN and model_v2.laneLineProbs[2] > ANCHOR_PROB_MIN
    if len(model_v2.laneLines) >= 3:
      ll1, ll2 = model_v2.laneLines[1], model_v2.laneLines[2]
      y1_0, y2_0 = _interp_y(ll1.x, ll1.y, 0.0), _interp_y(ll2.x, ll2.y, 0.0)
      y1_10, y2_10 = _interp_y(ll1.x, ll1.y, ANCHOR_LOOKAHEAD), _interp_y(ll2.x, ll2.y, ANCHOR_LOOKAHEAD)
      path_10 = _interp_y(model_v2.position.x, model_v2.position.y, ANCHOR_LOOKAHEAD)
      if all(math.isfinite(v) for v in (y1_0, y2_0, y1_10, y2_10, path_10)):
        w0, w10 = abs(y1_0 - y2_0), abs(y1_10 - y2_10)
        width_ok = (ANCHOR_WIDTH0_RANGE[0] <= w0 <= ANCHOR_WIDTH0_RANGE[1] and
                    ANCHOR_WIDTH10_RANGE[0] <= w10 <= ANCHOR_WIDTH10_RANGE[1] and
                    abs(w10 - w0) <= ANCHOR_WIDTH_STEP_MAX)
        dev = path_10 - (y1_10 + y2_10) / 2.0
    guard_ok = (lat_active and probs_ok and width_ok and math.isfinite(dev) and
                model_v2.meta.laneChangeState == LaneChangeState.off and
                not CS.standstill and CS.vEgo > 0.5)
    self.anchor_state, bias = lane_anchor_update(self.anchor_state, dev if math.isfinite(dev) else 0.0,
                                                 guard_ok, abs(self.curvature), DT_CTRL)
    # Fast centring channel (see lane_center_fast_update): same deviation and
    # guards as the anchor, plus the driver-steering hold-off.
    self.center_fast_state, fast_bias = lane_center_fast_update(self.center_fast_state,
                                                                dev if math.isfinite(dev) else 0.0,
                                                                guard_ok, CS.steeringPressed,
                                                                abs(self.curvature), DT_CTRL, CS.vEgo)
    return bias + fast_bias

  def state_control(self):
    CS = self.sm['carState']

    # Update VehicleModel
    lp = self.sm['liveParameters']
    x = max(lp.stiffnessFactor, 0.1)
    sr = max(lp.steerRatio, 0.1)
    self.VM.update_params(x, sr)

    steer_angle_without_offset = math.radians(CS.steeringAngleDeg - lp.angleOffsetDeg)
    self.curvature = -self.VM.calc_curvature(steer_angle_without_offset, CS.vEgo, lp.roll)

    # Update Torque Params
    if self.CP.lateralTuning.which() == 'torque':
      torque_params = self.sm['liveTorqueParameters']
      if self.sm.all_checks(['liveTorqueParameters']) and torque_params.useParams:
        self.LaC.update_live_torque_params(torque_params.latAccelFactorFiltered, torque_params.latAccelOffsetFiltered,
                                           torque_params.frictionCoefficientFiltered)

        self.LaC.extension.update_limits()

      self.LaC.extension.update_model_v2(self.sm['modelV2'])

      self.LaC.extension.update_lateral_lag(self.lat_delay)

    long_plan = self.sm['longitudinalPlan']
    model_v2 = self.sm['modelV2']

    CC = car.CarControl.new_message()
    CC.enabled = self.sm['selfdriveState'].enabled

    # Check which actuators can be enabled
    standstill = abs(CS.vEgo) <= max(self.CP.minSteerSpeed, 0.3) or CS.standstill

    # Get which state to use for active lateral control
    _lat_active = self.get_lat_active(self.sm)

    CC.latActive = _lat_active and not CS.steerFaultTemporary and not CS.steerFaultPermanent and \
                   (not standstill or self.CP.steerAtStandstill)
    CC.longActive = CC.enabled and not any(e.overrideLongitudinal for e in self.sm['onroadEvents']) and \
                    (self.CP.openpilotLongitudinalControl or not self.CP_SP.pcmCruiseSpeed)

    actuators = CC.actuators
    actuators.longControlState = self.LoC.long_control_state

    # Enable blinkers while lane changing
    if model_v2.meta.laneChangeState != LaneChangeState.off:
      CC.leftBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.left
      CC.rightBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.right

    if not CC.latActive:
      self.LaC.reset()
    if not CC.longActive:
      self.LoC.reset()

    # accel PID loop
    pid_accel_limits = self.CI.get_pid_accel_limits(self.CP, self.CP_SP, CS.vEgo, CS.vCruise * CV.KPH_TO_MS)
    actuators.accel = float(self.LoC.update(CC.longActive, CS, long_plan.aTarget, long_plan.shouldStop, pid_accel_limits))

    # Steering PID loop and lateral MPC
    # Reset desired curvature to current to avoid violating the limits on engage
    if self.sm.valid['lateralManeuverPlan']:
      new_desired_curvature = self.sm['lateralManeuverPlan'].desiredCurvature if CC.latActive else self.curvature
    else:
      new_desired_curvature = model_v2.action.desiredCurvature if CC.latActive else self.curvature
    # local mod (2026-12-08): N-BOX only - widen the commanded arc in curves (see
    # apply_outward_path_offset above). Skipped during lane changes, where the model
    # curvature is the maneuver itself and must not be biased.
    if self.CP.carFingerprint == "HONDA_NBOX_2G" and CC.latActive and model_v2.meta.laneChangeState == LaneChangeState.off:
      new_desired_curvature = apply_outward_path_offset(new_desired_curvature)
    # local mod (2026-12-08): N-BOX only - lane-centre anchor + fast centring
    # channel (see lane_anchor_update / lane_center_fast_update above). The state
    # machines run every frame so the gains decay while disengaged; their guards
    # and curvature fades decide the bias, so on genuine curves the outward path
    # offset above acts alone.
    if self.CP.carFingerprint == "HONDA_NBOX_2G":
      new_desired_curvature += self.update_lane_anchor(model_v2, CS, CC.latActive)
    self.desired_curvature, curvature_limited = clip_curvature(CS.vEgo, self.desired_curvature, new_desired_curvature, lp.roll)
    lat_delay = self.sm["liveDelay"].lateralDelay + LAT_SMOOTH_SECONDS

    actuators.curvature = self.desired_curvature
    steer, steeringAngleDeg, lac_log = self.LaC.update(CC.latActive, CS, self.VM, lp,
                                                       self.steer_limited_by_safety, self.desired_curvature,
                                                       self.calibrated_pose, curvature_limited, lat_delay)
    actuators.torque = float(steer)
    actuators.steeringAngleDeg = float(steeringAngleDeg)
    # Ensure no NaNs/Infs
    for p in ACTUATOR_FIELDS:
      attr = getattr(actuators, p)
      if not isinstance(attr, Number):
        continue

      if not math.isfinite(attr):
        cloudlog.error(f"actuators.{p} not finite {actuators.to_dict()}")
        setattr(actuators, p, 0.0)

    return CC, lac_log

  def publish(self, CC, lac_log):
    CS = self.sm['carState']

    # Orientation and angle rates can be useful for carcontroller
    # Only calibrated (car) frame is relevant for the carcontroller
    CC.currentCurvature = self.curvature
    if self.calibrated_pose is not None:
      CC.orientationNED = self.calibrated_pose.orientation.xyz.tolist()
      CC.angularVelocity = self.calibrated_pose.angular_velocity.xyz.tolist()

    CC.cruiseControl.override = CC.enabled and not CC.longActive and (self.CP.openpilotLongitudinalControl or not self.CP_SP.pcmCruiseSpeed)
    CC.cruiseControl.cancel = CS.cruiseState.enabled and (not CC.enabled or not self.CP.pcmCruise)
    CC.cruiseControl.resume = CC.enabled and CS.cruiseState.standstill and not self.sm['longitudinalPlan'].shouldStop

    hudControl = CC.hudControl
    hudControl.setSpeed = float(CS.vCruiseCluster * CV.KPH_TO_MS)
    hudControl.speedVisible = CC.enabled
    hudControl.lanesVisible = CC.enabled
    hudControl.leadVisible = self.sm['longitudinalPlan'].hasLead
    hudControl.leadDistanceBars = self.sm['selfdriveState'].personality.raw + 1
    hudControl.visualAlert = self.sm['selfdriveState'].alertHudVisual

    hudControl.rightLaneVisible = True
    hudControl.leftLaneVisible = True
    if self.sm.valid['driverAssistance']:
      hudControl.leftLaneDepart = self.sm['driverAssistance'].leftLaneDeparture
      hudControl.rightLaneDepart = self.sm['driverAssistance'].rightLaneDeparture

    if self.get_lat_active(self.sm):
      CO = self.sm['carOutput']
      if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
        self.steer_limited_by_safety = abs(CC.actuators.steeringAngleDeg - CO.actuatorsOutput.steeringAngleDeg) > \
                                              STEER_ANGLE_SATURATION_THRESHOLD
      else:
        self.steer_limited_by_safety = abs(CC.actuators.torque - CO.actuatorsOutput.torque) > 1e-2

    # TODO: both controlsState and carControl valids should be set by
    #       sm.all_checks(), but this creates a circular dependency

    # controlsState
    dat = messaging.new_message('controlsState')
    dat.valid = CS.canValid
    cs = dat.controlsState

    cs.curvature = self.curvature
    cs.longitudinalPlanMonoTime = self.sm.logMonoTime['longitudinalPlan']
    cs.lateralPlanMonoTime = self.sm.logMonoTime['modelV2']
    cs.desiredCurvature = self.desired_curvature
    cs.longControlState = self.LoC.long_control_state
    cs.upAccelCmd = float(self.LoC.pid.p)
    cs.uiAccelCmd = float(self.LoC.pid.i)
    cs.ufAccelCmd = float(self.LoC.pid.f)
    cs.forceDecel = bool((self.sm['driverMonitoringState'].alertLevel == log.DriverMonitoringState.AlertLevel.three) or
                         (self.sm['selfdriveState'].state == State.softDisabling))

    lat_tuning = self.CP.lateralTuning.which()
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      cs.lateralControlState.angleState = lac_log
    elif lat_tuning == 'pid':
      cs.lateralControlState.pidState = lac_log
    elif lat_tuning == 'torque':
      cs.lateralControlState.torqueState = lac_log

    self.pm.send('controlsState', dat)

    # carControl
    cc_send = messaging.new_message('carControl')
    cc_send.valid = CS.canValid
    cc_send.carControl = CC
    self.pm.send('carControl', cc_send)

  def run(self):
    rk = Ratekeeper(100, print_delay_threshold=None)
    while True:
      self.update()
      CC, lac_log = self.state_control()
      self.publish(CC, lac_log)
      self.get_params_sp(self.sm)
      self.run_ext(self.sm, self.pm)
      rk.monitor_time()


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  controls = Controls()
  controls.run()


if __name__ == "__main__":
  main()
