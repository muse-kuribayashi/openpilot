#!/usr/bin/env python3
import math
from numbers import Number

from openpilot.cereal import log
from opendbc.car.structs import car
import openpilot.cereal.messaging as messaging
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, DT_CTRL, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog

from opendbc.car.car_helpers import interfaces
from opendbc.car.vehicle_model import VehicleModel
from openpilot.selfdrive.controls.lib.drive_helpers import guard_lateral_output, update_desired_curvature
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from openpilot.selfdrive.controls.lib.latcontrol_pid import LatControlPID
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle, STEER_ANGLE_SATURATION_THRESHOLD
from openpilot.selfdrive.controls.lib.latcontrol_curvature import LatControlCurvature
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.controls.lib.mpx_tune import tune as _mpx_tune
from openpilot.selfdrive.controls.lib.e2e_lateral_pull import centre_pull_update, initial_state as centre_pull_initial_state, \
  path_deviation_and_guard as centre_pull_deviation_and_guard, PULL_MIN_SPEED as CENTRE_PULL_MIN_SPEED, \
  FREEZE_HOLD_TIME as CENTRE_PULL_FREEZE_HOLD, FREEZE_TORQUE_MIN as CENTRE_PULL_FREEZE_TORQUE
from openpilot.selfdrive.controls.lib.nbox_longitudinal import NBOX_CAR_FINGERPRINT
from openpilot.selfdrive.modeld.modeld import LAT_SMOOTH_SECONDS
from openpilot.selfdrive.locationd.helpers import PoseCalibrator, Pose

State = log.SelfdriveState.OpenpilotState
LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

ACTUATOR_FIELDS = tuple(car.CarControl.Actuators.schema.fields.keys())


class Controls:
  def __init__(self) -> None:
    self.params = Params()
    cloudlog.info("controlsd is waiting for CarParams")
    self.CP = messaging.log_from_bytes(self.params.get("CarParams", block=True), car.CarParams)
    cloudlog.info("controlsd got CarParams")

    self.CI = interfaces[self.CP.carFingerprint](self.CP)

    self.sm = messaging.SubMaster(['lateralDelay', 'vehicleParameters', 'lateralTorqueParameters', 'modelV2', 'selfdriveState',
                                   'extrinsicsCalibration', 'deviceMotion', 'longitudinalPlan', 'lateralManeuverPlan', 'carState', 'carOutput',
                                   'driverMonitoringState', 'onroadEvents', 'driverAssistance'], poll='selfdriveState')
    self.pm = messaging.PubMaster(['carControl', 'controlsState'])

    self.steer_limited_by_safety = False
    self.curvature = 0.0
    self.desired_curvature = 0.0
    # Centre-pull output actually commanded; kept separate from
    # desired_curvature, which must stay the pure clip state
    # (Drive+1 2026-12-23: writing shaped back into the clip state
    # re-added the pull bias every frame = integrator runaway,
    # route 94 snaps; Neon review + mocchi code verification).
    self.shaped_curvature = 0.0
    self.curvature_fault = False

    self.centre_pull_state = centre_pull_initial_state()
    self.centre_pull_frame = 0
    self._centre_pull_enabled = False
    self.centre_pull_freeze_time = 0.0

    self.pose_calibrator = PoseCalibrator()
    self.calibrated_pose: Pose | None = None

    self.LoC = LongControl(self.CP)
    self.VM = VehicleModel(self.CP)
    self.LaC: LatControl
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      self.LaC = LatControlAngle(self.CP, self.CI, DT_CTRL)
    elif self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      self.LaC = LatControlCurvature(self.CP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'pid':
      # Fail-closed gate: TorqTrialEnabled never activates LatControlTorque unless CP has torque params.
      if self.params.get_bool("TorqTrialEnabled") and self.CP.lateralTuning.which() == 'torque':
        self.LaC = LatControlTorque(self.CP, self.CI, DT_CTRL)
      else:
        if self.params.get_bool("TorqTrialEnabled"):
          cloudlog.warning("TorqTrialEnabled ignored: CarParams lateralTuning is not torque (failing closed to PID)")
        self.LaC = LatControlPID(self.CP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'torque':
      self.LaC = LatControlTorque(self.CP, self.CI, DT_CTRL)

  def update(self):
    self.sm.update(15)
    if self.sm.updated["extrinsicsCalibration"]:
      self.pose_calibrator.feed_extrinsics_calibration(self.sm['extrinsicsCalibration'])
    if self.sm.updated["deviceMotion"]:
      device_motion = Pose.from_device_motion(self.sm['deviceMotion'])
      self.calibrated_pose = self.pose_calibrator.build_calibrated_pose(device_motion)

  def update_centre_pull(self, model_v2, CS, lat_active, standstill):
    # Muse Pilot X (2026-12-18): band-limited centre-pull, ported alone
    # from the current Muse Pilot's e2e lateral shaping (round 4); the
    # math lives in lib/e2e_lateral_pull.py. Gate: N-BOX only and the
    # opt-in param LatCenterPullEnabled (default "0"), refreshed every
    # 100 frames like the current fork's shaping gates. With the gate
    # closed, or lateral inactive, the state is reset and the desired
    # curvature passes through untouched.
    self.centre_pull_frame += 1
    if self.centre_pull_frame % 100 == 1:
      self._centre_pull_enabled = self.params.get_bool("LatCenterPullEnabled")
    if not (self._centre_pull_enabled and self.CP.carFingerprint == NBOX_CAR_FINGERPRINT and lat_active):
      self.centre_pull_state = centre_pull_initial_state()
      self.centre_pull_freeze_time = 0.0
      return self.desired_curvature
    dev, centre, guard_ok = centre_pull_deviation_and_guard(model_v2, lat_active, standstill, CS.vEgo)
    # Candidate L3 (2026-12-19): the freeze used to trigger on the raw
    # driver-torque / lane-change condition. On the 2026-12-18 evening
    # drive that raw flag flickered (median episode ~0.4 s, asserted
    # ~69% of the >=80 km/h lat-active time) and every flicker zeroed
    # the pull envelope, so the learned correction almost never reached
    # the wheel (replay of that drive: nonzero output on 3.8% of steps,
    # max 10% of the cap, envelope median 0). The freeze now requires
    # the raw condition to persist for CENTRE_PULL_FREEZE_HOLD seconds:
    # sustained driver steering and lane changes (which last seconds)
    # still cut the pull, sub-second torque flicker no longer does.
    # The applied bias, its caps and the post-freeze settle are
    # unchanged; with the gate closed above, behaviour is untouched.
    # v6 (2026-12-22 night): steeringPressed alone fired 52.5% of the
    # >=50 km/h engaged time on the evening route (hands-resting reaction
    # torque, p50 1148 counts) and starved the pull to 0.0 mm of effective
    # correction. It now freezes only at genuine-grab torque
    # (CENTRE_PULL_FREEZE_TORQUE); lane changes freeze at any torque.
    raw_frozen = (CS.steeringPressed and abs(CS.steeringTorque) >= _mpx_tune("FreezeTorqueMin")) or \
      model_v2.meta.laneChangeState != LaneChangeState.off
    if raw_frozen:
      self.centre_pull_freeze_time += DT_CTRL
    else:
      self.centre_pull_freeze_time = 0.0
    frozen = self.centre_pull_freeze_time >= CENTRE_PULL_FREEZE_HOLD
    pull_ok = guard_ok and CS.vEgo >= _mpx_tune("PullMinSpeedKph") / 3.6
    self.centre_pull_state, shaped = centre_pull_update(self.centre_pull_state, self.desired_curvature,
                                                        dev, centre, pull_ok, frozen, DT_CTRL, CS.vEgo)
    return shaped

  def inactive_lateral_log(self):
    # default (inactive) log of the type publish() expects, for fault cycles
    # where the controller is not fed at all
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      return log.ControlsState.LateralAngleState.new_message()
    elif self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      return log.ControlsState.LateralCurvatureState.new_message()
    elif self.CP.lateralTuning.which() == 'torque':
      return log.ControlsState.LateralTorqueState.new_message()
    return log.ControlsState.LateralPIDState.new_message()

  def state_control(self):
    CS = self.sm['carState']

    # Update VehicleModel
    lp = self.sm['vehicleParameters']
    x = max(lp.stiffnessFactor, 0.1)
    sr = max(lp.steerRatio, 0.1)
    self.VM.update_params(x, sr)

    steer_angle_without_offset = math.radians(CS.steeringAngleDeg - lp.angleOffsetDeg)
    self.curvature = -self.VM.calc_curvature(steer_angle_without_offset, CS.vEgo, lp.roll)

    # Update Torque Params. Non-finite ones are not written to the controller;
    # they go to the curvature guard below and latch its fault instead
    torque_inputs = ()
    if isinstance(self.LaC, LatControlTorque):
      torque_params = self.sm['lateralTorqueParameters']
      if self.sm.all_checks(['lateralTorqueParameters']) and torque_params.useParams:
        torque_inputs = (torque_params.latAccelFactorFiltered, torque_params.latAccelOffsetFiltered,
                         torque_params.frictionCoefficientFiltered)
        if all(math.isfinite(v) for v in torque_inputs):
          self.LaC.update_torque_parameters(*torque_inputs)

    long_plan = self.sm['longitudinalPlan']
    model_v2 = self.sm['modelV2']

    CC = car.CarControl.new_message()
    CC.enabled = self.sm['selfdriveState'].enabled

    # Check which actuators can be enabled
    standstill = abs(CS.vEgo) <= max(self.CP.minSteerSpeed, 0.3) or CS.standstill
    CC.latActive = self.sm['selfdriveState'].active and not CS.steerFaultTemporary and not CS.steerFaultPermanent and \
                   (not standstill or self.CP.steerAtStandstill)
    CC.longActive = CC.enabled and not any(e.overrideLongitudinal for e in self.sm['onroadEvents']) and self.CP.openpilotLongitudinalControl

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
    pid_accel_limits = self.CI.get_pid_accel_limits(self.CP, CS.vEgo, CS.vCruise * CV.KPH_TO_MS)
    actuators.accel = float(self.LoC.update(CC.longActive, CS, long_plan.aTarget, long_plan.shouldStop, pid_accel_limits))

    # Steering PID loop and lateral MPC
    # Reset desired curvature to current to avoid violating the limits on engage
    if self.sm.valid['lateralManeuverPlan']:
      new_desired_curvature = self.sm['lateralManeuverPlan'].desiredCurvature if CC.latActive else self.curvature
    else:
      new_desired_curvature = model_v2.action.desiredCurvature if CC.latActive else self.curvature
      if self.centre_pull_frame % 100 == 1:
        self._lct_enabled = self.params.get_bool("LaneCenterTrimEnabled")
      if getattr(self, "_lct_enabled", False) and CC.latActive:
        if not hasattr(self, "_lct"):
          from openpilot.selfdrive.controls.lib.lane_center_trim import LaneCenterTrim
          self._lct = LaneCenterTrim()
        new_desired_curvature = self._lct.update(new_desired_curvature, model_v2, CS.vEgo, True,
                                                 offset=0.0, gain=0.50, lat_active=CC.latActive,
                                                 lane_change=model_v2.meta.laneChangeState != LaneChangeState.off, dt=DT_CTRL)
    lat_delay = self.sm["lateralDelay"].lateralDelay + LAT_SMOOTH_SECONDS
    curvature_fault_prev = self.curvature_fault
    self.desired_curvature, curvature_limited, self.curvature_fault = \
      update_desired_curvature(CS.vEgo, self.desired_curvature, new_desired_curvature, lp.roll, self.curvature, lat_delay,
                               self.sm['selfdriveState'].enabled, self.curvature_fault,
                               lateral_inputs=(CS.steeringAngleDeg, lp.angleOffsetDeg, lp.stiffnessFactor, lp.steerRatio, *torque_inputs))
    if self.curvature_fault and not curvature_fault_prev:
      cloudlog.error(f"non-finite lateral inputs: vEgo={CS.vEgo} desired={self.desired_curvature} new={new_desired_curvature} roll={lp.roll} "
                     f"curvature={self.curvature} latDelay={lat_delay} steeringAngleDeg={CS.steeringAngleDeg} vehicleParameters={lp.to_dict()}")

    # Muse Pilot X: centre-pull topping (see update_centre_pull). Never
    # runs on a fault cycle; the state is reset instead so a later clean
    # engagement starts from zero bias.
    if not self.curvature_fault:
      self.shaped_curvature = self.update_centre_pull(model_v2, CS, CC.latActive, standstill)
    else:
      self.centre_pull_state = centre_pull_initial_state()
      self.shaped_curvature = self.desired_curvature
    if self.centre_pull_frame % 100 == 1:
      self._hcg_enabled = self.params.get_bool("HcgEnabled")
    if getattr(self, "_hcg_enabled", False) and not self.curvature_fault:
      if not hasattr(self, "_hcg"):
        from openpilot.selfdrive.controls.lib.highway_correction_gain import HighwayCorrectionGain
        self._hcg = HighwayCorrectionGain()
      _hcg_bypass = CS.steeringPressed or model_v2.meta.laneChangeState != LaneChangeState.off or self.steer_limited_by_safety
      self.shaped_curvature = self._hcg.update(self.shaped_curvature, CS.vEgo, CC.latActive,
                                               bypass=_hcg_bypass, predicted=self._hcg.predict(model_v2))

    actuators.curvature = self.shaped_curvature
    if self.curvature_fault:
      # never steer on a frozen state, and never feed the controller the bad
      # inputs (integrator, buffers, int(lat_delay)); the invalid controlsState
      # in publish() makes selfdrived raise its existing commIssue soft
      # disable / no entry
      CC.latActive = False
      self.LaC.reset_fault()
      steer, lateral_output, lac_log = 0.0, 0.0, self.inactive_lateral_log()
    else:
      if self.centre_pull_frame % 100 == 1:
        self._r3_enabled = self.params.get_bool("Round3DampEnabled")
      if getattr(self, "_r3_enabled", False) and not self.curvature_fault:
        if not hasattr(self, "_r3_damp"):
          from openpilot.selfdrive.controls.lib.round3_damping import Round3Damping
          self._r3_damp = Round3Damping()
        _r3_frozen = CS.steeringPressed or model_v2.meta.laneChangeState != LaneChangeState.off
        self.shaped_curvature = self._r3_damp.update(self.shaped_curvature, CC.latActive, _r3_frozen, DT_CTRL)
        actuators.curvature = self.shaped_curvature
      steer, lateral_output, lac_log = self.LaC.update(CC.latActive, CS, self.VM, lp,
                                                       self.steer_limited_by_safety, self.shaped_curvature,
                                                       curvature_limited, lat_delay)
      if CC.latActive:
        steer, lateral_output, self.curvature_fault = guard_lateral_output(steer, lateral_output, self.curvature_fault)
        if self.curvature_fault:
          cloudlog.error("non-finite lateral output from checked inputs")
          CC.latActive = False
          self.LaC.reset_fault()
    actuators.torque = float(steer)
    if self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      actuators.curvature = float(lateral_output)
    else:
      actuators.steeringAngleDeg = float(lateral_output)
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

    CC.cruiseControl.override = CC.enabled and not CC.longActive and self.CP.openpilotLongitudinalControl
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

    if self.sm['selfdriveState'].active:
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
    dat.valid = CS.canValid and not self.curvature_fault
    cs = dat.controlsState

    cs.curvature = self.curvature
    cs.longitudinalPlanMonoTime = self.sm.logMonoTime['longitudinalPlan']
    cs.lateralPlanMonoTime = self.sm.logMonoTime['modelV2']
    cs.desiredCurvature = self.shaped_curvature
    cs.longControlState = self.LoC.long_control_state
    cs.upAccelCmd = float(self.LoC.pid.p)
    cs.uiAccelCmd = float(self.LoC.pid.i)
    cs.ufAccelCmd = float(self.LoC.pid.f)
    cs.forceDecel = bool(self.sm['driverMonitoringState'].noResponseForceDecel or
                         (self.sm['selfdriveState'].state == State.softDisabling))

    # trigger the car's stock driver monitoring escalation
    CC.driverMonitoringEscalation = cs.forceDecel

    lat_tuning = self.CP.lateralTuning.which()
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      cs.lateralControlState.angleState = lac_log
    elif self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      cs.lateralControlState.curvatureState = lac_log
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
      rk.monitor_time()


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  controls = Controls()
  controls.run()


if __name__ == "__main__":
  main()
