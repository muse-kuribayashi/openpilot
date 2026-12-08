#!/usr/bin/env python3
import math
import numpy as np

import cereal.messaging as messaging
from cereal import log
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource, LEAD_CONFIRM_TIME_NBOX, \
  X_EGO_OBSTACLE_COST_NBOX
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog

from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP

A_CRUISE_MAX_VALS = [0.7, 0.75, 0.5, 0.45]  # local mod (2026-12-04): low-speed accel cap lowered further (was [1.15, 0.9, 0.65, 0.5] from 2026-12-02) to soften repeated strong launches in congestion follow; rejoins previous values at 25 m/s and above
# local mod (2026-12-08 night, long deep-dive round 2): the 25 m/s point 0.65 -> 0.5 and the 40 m/s point
# 0.5 -> 0.45. Evidence (LONG-DEEPDIVE2-20261208, command-side shadow replay of the 2026-12-07 + 2026-12-08
# logs through the production chain incl. the asymmetric rise lag): in forceful-accel episodes (gap error
# > +8 m) the planner pins the target at the 0.65 clip; lowering the cruise clip cuts the episode p95 of the
# filtered command 0.66 -> 0.59 (set86) / 0.70 -> 0.63 (set95), roughly halves the >=0.6 command share, and
# lowers peak closing speed in episode semi-closed sims 3.19 -> 3.11 m/s, with reversals/jerk unchanged and
# no section worse. State-dependent ceilings (closing-speed / usable-gap / gap-error) were rejected: they
# chatter (reversals +30-40%) or never bind on the lagged output. A post-lag slew limit was rejected (no
# effect, and it broke bit-identity in a genuine lead-braking window). Decel side untouched: in both genuine
# lead-braking windows of the logs the new table never binds and the filtered command is bit-identical.
A_CRUISE_MAX_BP = [0., 10.0, 25., 40.]
A_TARGET_JERK_MAX_UP = 1.0  # local mod (prep): N-BOX only, upward rate limit of the accel target [m/s^3]; accel side only, decel direction is never limited
# local mod (2026-12-08 night): N-BOX only - asymmetric smoothing of the accel target: rises follow a
# first-order lag with this tau [s], falls pass through instantly (braking response is never delayed,
# same principle as the jerk limit above). Evidence (2026-12-08 morning+evening drives, command-side
# replay of the logged aTarget): the >40 km/h surge cycle is the MPC's equilibrium seeking - its rise
# rates are slow, so retuning the jerk cap (1.0 -> 0.35) changed nothing (reversals 25.9 -> 25.8/min,
# jerk RMS 0.156 -> 0.153). The asymmetric lag instead cut accel-command reversals 25.9 -> 17.4/min
# (morning) and 37.4 -> 26.6/min (evening), command jerk RMS 0.156 -> 0.137 / 0.193 -> 0.161, while the
# one genuine lead-braking event (aLeadK -1.02) kept its fall time (-0.2 -> -1.0 in 1.4 s) and depth
# (-1.36) bit-for-bit. See drive-20261208-night/BUILD-20261208-NIGHT.md.
A_TARGET_RISE_TAU = 0.5
# local mod (2026-12-08): N-BOX only - fall-rate limit of the accel target, active only briefly after a lead re-acquisition.
# Evidence (2026-12-07 evening drive, route 4a): at 19:26:07 a re-acquired lead (46 m, aLeadK only ~-0.2) made aTarget
# slam to the -2.0 floor in ~0.36 s (peak fall rate ~8 m/s^3) and aEgo reached -2.27, while at 19:26:32 a genuine lead
# braking (aLeadK -1.71) had to stay exempt. Normal following falls are gentle (p99 ~0.59 m/s^3), so this rarely binds.
A_TARGET_REACQ_FALL_RATE = 2.0    # [m/s^3] max downward rate of aTarget while the re-acquisition window is active
A_TARGET_REACQ_WINDOW = 2.0       # [s] window after re-acquisition; the MPC needed ~0.95 s from the lead edge to the fall
                                  # in the 19:26:07 event, so the window covers ~1 s of reaction lag + ~1 s of falling
A_TARGET_REACQ_DREL_STEP = 8.0    # [m] single-cycle dRel shrink that also counts as a re-acquisition (target swap to a
                                  # much closer vehicle); physical closing at 20 Hz is <1 m/cycle, so this cannot false-fire
A_TARGET_REACQ_A_LEADK_EXEMPT = -1.0  # [m/s^2] lead braking at or below this is genuine: never start / immediately cancel
A_TARGET_REACQ_V_REL_EXEMPT = -3.0    # [m/s] fast closing at the trigger cycle: do not start the window
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]
ALLOW_THROTTLE_THRESHOLD = 0.4
MIN_ALLOW_THROTTLE_SPEED = 2.5

# Lookup table for turns
_A_TOTAL_MAX_V = [1.7, 3.2]
_A_TOTAL_MAX_BP = [20., 40.]

def get_max_accel(v_ego):
  return np.interp(v_ego, A_CRUISE_MAX_BP, A_CRUISE_MAX_VALS)

def get_coast_accel(pitch):
  return np.sin(pitch) * -5.65 - 0.3  # fitted from data using xx/projects/allow_throttle/compute_coast_accel.py

def limit_accel_in_turns(v_ego, angle_steers, a_target, CP):
  """
  This function returns a limited long acceleration allowed, depending on the existing lateral acceleration
  this should avoid accelerating when losing the target in turns
  """
  # FIXME: This function to calculate lateral accel is incorrect and should use the VehicleModel
  # The lookup table for turns should also be updated if we do this
  a_total_max = np.interp(v_ego, _A_TOTAL_MAX_BP, _A_TOTAL_MAX_V)
  a_y = v_ego ** 2 * angle_steers * CV.DEG_TO_RAD / (CP.steerRatio * CP.wheelbase)
  a_x_allowed = math.sqrt(max(a_total_max ** 2 - a_y ** 2, 0.))

  return [a_target[0], min(a_target[1], a_x_allowed)]


class LongitudinalPlanner(LongitudinalPlannerSP):
  def __init__(self, CP, CP_SP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    # local mod (2026-12-08): N-BOX only - shorten the MPC lead confirmation gate 1.0 s -> 0.25 s
    # (evidence and sizing in long_mpc.py at LEAD_CONFIRM_TIME_NBOX; other cars keep the default)
    if self.CP.carFingerprint == "HONDA_NBOX_2G":
      self.mpc.lead_confirm_time_threshold = LEAD_CONFIRM_TIME_NBOX
    # local mod (2026-12-08): N-BOX only - loosen the MPC obstacle (gap-error) cost weight at cruise
    # speeds to damp the surge cycle (evidence in long_mpc.py at X_EGO_OBSTACLE_COST_NBOX; the MPC
    # blends it in by ego speed, stock at <=8 m/s, so stop-hold/low-speed behaviour is unchanged;
    # accel ceilings and decel behaviour are untouched, other cars keep the stock weight)
    if self.CP.carFingerprint == "HONDA_NBOX_2G":
      self.mpc.x_ego_obstacle_cost_nbox = X_EGO_OBSTACLE_COST_NBOX
    LongitudinalPlannerSP.__init__(self, self.CP, CP_SP, self.mpc)
    self.fcw = False
    self.dt = dt
    self.allow_throttle = True

    self.a_desired = init_a
    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.prev_accel_clip = [ACCEL_MIN, ACCEL_MAX]
    self.prev_output_a_target = init_a
    self.a_target_smooth = init_a
    self.prev_has_lead = False
    self.prev_lead_d_rel = 0.0
    self.reacq_decel_timer = 0.0
    self.output_a_target = 0.0
    self.output_should_stop = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  @staticmethod
  def parse_model(model_msg):
    if (len(model_msg.position.x) == ModelConstants.IDX_N and
      len(model_msg.velocity.x) == ModelConstants.IDX_N and
      len(model_msg.acceleration.x) == ModelConstants.IDX_N):
      x = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.position.x)
      v = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.velocity.x)
      a = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.acceleration.x)
      j = np.zeros(len(T_IDXS_MPC))
    else:
      x = np.zeros(len(T_IDXS_MPC))
      v = np.zeros(len(T_IDXS_MPC))
      a = np.zeros(len(T_IDXS_MPC))
      j = np.zeros(len(T_IDXS_MPC))
    if len(model_msg.meta.disengagePredictions.gasPressProbs) > 1:
      throttle_prob = model_msg.meta.disengagePredictions.gasPressProbs[1]
    else:
      throttle_prob = 1.0
    return x, v, a, j, throttle_prob

  def update(self, sm):
    LongitudinalPlannerSP.update(self, sm)

    if len(sm['carControl'].orientationNED) == 3:
      accel_coast = get_coast_accel(sm['carControl'].orientationNED[1])
    else:
      accel_coast = ACCEL_MAX

    v_ego = sm['carState'].vEgo
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off
    force_slow_decel = sm['controlsState'].forceDecel

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    reset_state = reset_state or not v_cruise_initialized

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    accel_clip = [ACCEL_MIN, get_max_accel(v_ego)]
    if self.CP.carFingerprint == "HONDA_NBOX_2G":
      accel_clip[0] = max(accel_clip[0], -2.0)  # local mod (2026-12-02): gentler decel floor, N-BOX only
    steer_angle_without_offset = sm['carState'].steeringAngleDeg - sm['liveParameters'].angleOffsetDeg
    accel_clip = limit_accel_in_turns(v_ego, steer_angle_without_offset, accel_clip, self.CP)

    if reset_state:
      self.v_desired_filter.x = v_ego
      # Clip aEgo to cruise limits to prevent large accelerations when becoming active
      self.a_desired = np.clip(sm['carState'].aEgo, accel_clip[0], accel_clip[1])

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))
    _, _, _, _, throttle_prob = self.parse_model(sm['modelV2'])
    # Don't clip at low speeds since throttle_prob doesn't account for creep
    self.allow_throttle = throttle_prob > ALLOW_THROTTLE_THRESHOLD or v_ego <= MIN_ALLOW_THROTTLE_SPEED

    if not self.allow_throttle:
      clipped_accel_coast = max(accel_coast, accel_clip[0])
      clipped_accel_coast_interp = np.interp(v_ego, [MIN_ALLOW_THROTTLE_SPEED, MIN_ALLOW_THROTTLE_SPEED*2], [accel_clip[1], clipped_accel_coast])
      accel_clip[1] = min(accel_clip[1], clipped_accel_coast_interp)

    # Get new v_cruise and a_desired from Smart Cruise Control and Speed Limit Assist
    v_cruise, self.a_desired = LongitudinalPlannerSP.update_targets(self, sm, self.v_desired_filter.x, self.a_desired, v_cruise)

    if force_slow_decel:
      v_cruise = 0.0

    # local mod (2026-12-03): N-BOX では personality を relaxed に固定する。
    # パラメータ初期化で standard (車間 1.45 秒) へ黙って戻る事故を防ぎ、
    # Mo の決定した車間 3.0 秒 (relaxed の t_follow) をコード側で保証する。
    # 画面上の personality 表示はパラメータ由来のままなので、表示と実効が食い違う点に注意。
    personality = sm['selfdriveState'].personality
    if self.CP.carFingerprint == "HONDA_NBOX_2G":
      personality = log.LongitudinalPersonality.relaxed

    self.mpc.set_weights(prev_accel_constraint, personality=personality)
    self.mpc.set_cur_state(self.v_desired_filter.x, self.a_desired)
    self.mpc.update(sm['radarState'], v_cruise, personality=personality)

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Interpolate 0.05 seconds and save as starting point for next iteration
    a_prev = self.a_desired
    self.a_desired = float(np.interp(self.dt, CONTROL_N_T_IDX, self.a_desired_trajectory))
    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.a_desired + a_prev) / 2.0

    action_t =  self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc, output_should_stop_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                                                        action_t=action_t, vEgoStopping=self.CP.vEgoStopping)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    if self.is_e2e(sm):
      output_a_target = min(output_a_target_e2e, output_a_target_mpc)
      self.output_should_stop = output_should_stop_e2e or output_should_stop_mpc
      if output_a_target < output_a_target_mpc:
        self.mpc.source = LongitudinalPlanSource.e2e
    else:
      output_a_target = output_a_target_mpc
      self.output_should_stop = output_should_stop_mpc

    for idx in range(2):
      accel_clip[idx] = np.clip(accel_clip[idx], self.prev_accel_clip[idx] - 0.05, self.prev_accel_clip[idx] + 0.05)
    self.output_a_target = np.clip(output_a_target, accel_clip[0], accel_clip[1])
    self.prev_accel_clip = accel_clip

    # local mod (prep): N-BOX only - limit the upward rate of the accel target (jerk limit).
    # Applies to the accel side only; braking/decel response is never delayed.
    # On reset cycles the limiter is skipped and the state re-syncs, so engagement has no lag.
    if self.CP.carFingerprint == "HONDA_NBOX_2G" and not reset_state:
      self.output_a_target = min(self.output_a_target, self.prev_output_a_target + A_TARGET_JERK_MAX_UP * self.dt)

      # local mod (2026-12-08): N-BOX only - after a lead re-acquisition, soften the initial decel by
      # limiting how fast aTarget may fall for a short window. A re-acquisition is a leadOne standing
      # edge or a single-cycle dRel shrink too large to be physical closing (target swap).
      # Exemptions (safety): genuine lead braking (aLeadK) prevents the window and cancels it the
      # moment it appears; fast closing (vRel) at the trigger cycle prevents the window. vRel is not
      # used as a mid-window cancel because during re-acquisition the tracker vRel is itself part of
      # the artifact (it read -5.9 m/s in the 19:26:07 event while the lead was barely decelerating).
      lead_one = sm['radarState'].leadOne
      has_lead = bool(lead_one.status)
      reacquired = has_lead and (not self.prev_has_lead or
                                 (self.prev_lead_d_rel - lead_one.dRel) >= A_TARGET_REACQ_DREL_STEP)
      if reacquired and lead_one.aLeadK > A_TARGET_REACQ_A_LEADK_EXEMPT and lead_one.vRel > A_TARGET_REACQ_V_REL_EXEMPT:
        self.reacq_decel_timer = A_TARGET_REACQ_WINDOW
      if not has_lead or lead_one.aLeadK <= A_TARGET_REACQ_A_LEADK_EXEMPT:
        self.reacq_decel_timer = 0.0
      if self.reacq_decel_timer > 0.0:
        self.output_a_target = max(self.output_a_target, self.prev_output_a_target - A_TARGET_REACQ_FALL_RATE * self.dt)
        self.reacq_decel_timer -= self.dt
      self.prev_has_lead = has_lead
      if has_lead:
        self.prev_lead_d_rel = lead_one.dRel

      # local mod (2026-12-08 night): N-BOX only - asymmetric smoothing of the accel target
      # (see A_TARGET_RISE_TAU above). Runs last, on the final target: a fall passes through
      # instantly, a rise follows the lag. The state re-syncs on reset cycles (else branch),
      # so engagement has no lag.
      if self.output_a_target < self.a_target_smooth:
        self.a_target_smooth = self.output_a_target
      else:
        self.a_target_smooth += (self.output_a_target - self.a_target_smooth) * (1.0 - math.exp(-self.dt / A_TARGET_RISE_TAU))
      self.output_a_target = self.a_target_smooth
    else:
      # keep the lead state in sync while the limiters are inactive, so re-engagement sees no stale edge
      self.prev_has_lead = bool(sm['radarState'].leadOne.status)
      if self.prev_has_lead:
        self.prev_lead_d_rel = sm['radarState'].leadOne.dRel
      self.reacq_decel_timer = 0.0
      self.a_target_smooth = self.output_a_target
    self.prev_output_a_target = self.output_a_target

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks(service_list=['carState', 'controlsState', 'selfdriveState', 'radarState'])

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime / 1e9) - sm.logMonoTime['modelV2']
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.status
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True
    longitudinalPlan.allowThrottle = bool(self.allow_throttle)

    pm.send('longitudinalPlan', plan_send)

    self.publish_longitudinal_plan_sp(sm, pm)
