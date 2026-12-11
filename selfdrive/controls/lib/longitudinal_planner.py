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
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog

from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
from openpilot.selfdrive.controls.lib.e2e_longitudinal_shaping import (LAUNCH_ARM_MAX_V, LAUNCH_WINDOW_S,
  BrakeOnsetShaper, CongestionSyncShaping, FreeAccelBuildup, StopApproachShaper, apply_closing_gain, apply_launch_floor, blend_rescue_active, launch_floor_active,
  BlendRescueGate, LEAD_RESCUE_ACCEL_CAP, LEAD_RESCUE_BUILDUP_TAU_SCALE,
  A_CRUISE_MAX_VALS_E2E_CLEAR, LeadVRelEvidence, e2e_clear_road)

A_CRUISE_MAX_VALS = [0.7, 0.75, 0.65, 0.5]  # local mod (2026-12-04): low-speed accel cap lowered further (was [1.15, 0.9, 0.65, 0.5] from 2026-12-02) to soften repeated strong launches in congestion follow; rejoins previous values at 25 m/s and above
A_CRUISE_MAX_BP = [0., 10.0, 25., 40.]
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]
ALLOW_THROTTLE_THRESHOLD = 0.4
MIN_ALLOW_THROTTLE_SPEED = 2.5

# Lookup table for turns
_A_TOTAL_MAX_V = [1.7, 3.2]
_A_TOTAL_MAX_BP = [20., 40.]

def get_max_accel(v_ego):
  return np.interp(v_ego, A_CRUISE_MAX_BP, A_CRUISE_MAX_VALS)

# local mod (2026-12-09): e2e (Experimental Mode) only accel ceiling, shaped
# after Mo's measured driving signature (imitation candidate A,
# IMITATION-CANDIDATES-20261208.md). Applied as an extra re-clip of the
# blended command inside update() only while is_e2e is active, so the
# classic path keeps the era A_CRUISE_MAX table untouched. The ceiling is
# positive at every breakpoint, so braking commands are never modified.
A_CRUISE_MAX_VALS_E2E = [0.7, 0.75, 0.45, 0.30, 0.25, 0.20]
A_CRUISE_MAX_BP_E2E = [0., 10., 15., 20., 25., 40.]

def get_max_accel_e2e(v_ego, clear=False):
  # clear: the +0.05 highway step for a clear road only (2026-12-11,
  # see e2e_clear_road in e2e_longitudinal_shaping.py)
  return np.interp(v_ego, A_CRUISE_MAX_BP_E2E, A_CRUISE_MAX_VALS_E2E_CLEAR if clear else A_CRUISE_MAX_VALS_E2E)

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
    LongitudinalPlannerSP.__init__(self, self.CP, CP_SP, self.mpc)
    self.fcw = False
    self.dt = dt
    self.allow_throttle = True

    self.a_desired = init_a
    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.prev_accel_clip = [ACCEL_MIN, ACCEL_MAX]
    self.output_a_target = 0.0
    self.output_should_stop = False
    self.launch_timer = 0.0  # e2e launch assist window (N-BOX only, see update())
    self.stop_approach_shaper = StopApproachShaper()  # local mod (2026-12-09): e2e stage-5 state, N-BOX only use
    self.free_accel_buildup = FreeAccelBuildup()  # e2e free-accel build-up lag (N-BOX only, see update())
    self.congestion_shaping = CongestionSyncShaping()  # local mod (2026-12-09): e2e congestion-sync state, N-BOX only use
    self.rescue_gate = BlendRescueGate()  # local mod (2026-12-09): e2e blend-rescue gate state, N-BOX only use
    self.brake_onset_shaper = BrakeOnsetShaper()  # local mod (2026-12-09): e2e brake-onset state, N-BOX only use
    self.lead_vrel_evidence = LeadVRelEvidence()  # local mod (2026-12-11): filtered far-lead vRel for rescue gate + closing gain, N-BOX only use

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

  def _shape_e2e_stages_1_to_6(self, a_target, model_a_target, lead_one, v_ego, congestion_shaping, brake_onset_shaper, traj_min, lead_rescue=False, v_rel_evidence=None):
    # Stages 1)-6) of the e2e shaping block, factored out so the
    # free-accel shadow chain (see update()) can step an identical
    # copy. Everything except the two stateful stage objects is an
    # input, so the real and shadow chains differ only in the command
    # they are fed and in their own stage state.
    # 1) candidate A accel ceiling: lowers positive commands only.
    # On a clear road (no lead, or a rescued far non-closing lead) the
    # table is one small step higher at highway speed (2026-12-11:
    # the ceiling, not the MPC, was the set-speed hesitation).
    if v_rel_evidence is None:
      v_rel_evidence = lead_one.vRel
    clear = e2e_clear_road(lead_one.status, lead_rescue, lead_one.dRel, v_ego, v_rel_evidence, lead_one.aLeadK)
    a_target = min(a_target, get_max_accel_e2e(v_ego, clear))

    # 2) launch assist. From a commanded stop the blend inherits the
    # MPC's obstacle ramp (measured command 0.10 -> 0.71 over ~4 s at
    # stop-hold releases) while the model asks for 0.5-1.7 and Mo
    # realises 0.75-0.87 in the launch band; the fork's stop-hold
    # resumes reach only about half of Mo's speed 2-3 s after moving
    # off (LAUNCH-DESIGN.md). Inside the launch window the command is
    # floored at the model's own request, capped by a launch ceiling
    # fitted to Mo's stopped-lead launch profile. The floor only ever
    # raises the command, and the gate bypasses it while the lead is
    # closing, genuinely braking (same aLeadK bypass as 3)/4)) or
    # closer than 4 m, so it cannot act in any braking or approach
    # situation. It runs BEFORE 3)/4) on purpose: both are monotone
    # pull-downs, so while closing they keep the final say over a
    # floored command (the gate's -0.3 m/s closing tolerance overlaps
    # the gain's band), and the floor property (never below the
    # unassisted chain) is preserved.
    if launch_floor_active(self.launch_timer, v_ego, lead_one.status, lead_one.vRel,
                           lead_one.aLeadK, lead_one.dRel):
      a_target = apply_launch_floor(a_target, model_a_target, v_ego)

    # 3) closing-speed gain from Mo's fitted following policy
    # (mo-driving-model/policy_fit.json: a ~ -0.173 * closing, closing =
    # -vRel). While closing on a lead, Mo does not accelerate; pull a
    # positive command down in proportion to the closing speed. Accel
    # side only (commands <= 0 are untouched) and fully bypassed while
    # the lead is genuinely braking (aLeadK <= -1.0), so genuine lead
    # braking stays bit-identical. The result is floored at -0.5 m/s^2,
    # gentle-decel territory close to Mo's realised accel while closing
    # (median -0.16..-0.27 m/s^2) - except that small commands
    # (<= 0.2 m/s^2) now zero-stop at 0.0 instead (G1 diagnosis
    # candidate 1, apply_closing_gain): with no deadband, the gain was
    # knocking small positive commands across zero on every closing
    # dither, which produced the accel->coast->accel cycling.
    if lead_one.status and lead_one.aLeadK > -1.0 and a_target > 0.0:
      closing_speed = -v_rel_evidence  # filtered far-lead evidence (2026-12-11); raw close/slow/braking
      if closing_speed > 0.0:
        a_target = apply_closing_gain(a_target, closing_speed)

    # 4) close-band re-acceleration suppression. In the too-close band
    # (gap time 0.5..2.0 s, from the fit's gapErr -3..-1.5 s against Mo's
    # 3.49 s home gap) while still closing (> 0.3 m/s), the fork
    # re-accelerated in 17.1% of samples vs Mo's 9.6%. Cap the command
    # at +0.2 m/s^2 there (the statistics' own exceedance threshold).
    # Same genuine-braking bypass as 3); a cap can only lower positive
    # commands, so braking is untouched.
    if lead_one.status and lead_one.aLeadK > -1.0:
      gap_time = lead_one.dRel / max(v_ego, 0.1)
      if 0.5 <= gap_time <= 2.0 and -lead_one.vRel > 0.3:
        a_target = min(a_target, 0.2)

    # 5) congestion sync shaping (CONGESTION-DESIGN.md): in the
    # low-speed following regime the fork answered the lead's
    # mid-band wobble at about twice Mo's measured gain; this
    # stateful corridor around a slow trend of the command damps
    # small deviations to 1/4 while real command steps pass with
    # only a 0.1125 m/s^2 transient offset. The regime gate
    # (v_ego <= 8.0 m/s) is speed-separated from the surge pool.
    # The braking freeze (aLeadK < -0.4 latches a passthrough with
    # the trend tracking the command, release above -0.3 after a
    # 0.3 s dwell) keeps genuine-braking build-ups, cores and
    # recoveries bit-identical - the first implementation's
    # aLeadK <= -1.0-only exemption failed the G2 guard window on
    # exactly those shoulders (CONGESTION-DESIGN.md section 9).
    # While shouldStop stands, the stop logic owns the regime and
    # the shaping stays frozen out. It runs before 7) on purpose:
    # the terminal profile keeps the final say in the committed-
    # stop regime, whose gate overlaps this one's.
    a_target = congestion_shaping.update(a_target, self.dt,
                                                          lead_one.status, v_ego, lead_one.dRel,
                                                          lead_one.aLeadK, self.output_should_stop)

    # 6) brake-onset shaping, round 2 (BRAKE-ONSET.md sections
    # 6-7): a gentle onset's peak jerk sits in the single-frame
    # step with which the command leaves its positive plateau
    # (route 54 event 1: jerk 1.37), one phase before round 1's
    # -0.30 trigger could see it, so this stage caps the downward
    # jerk of the step itself at 0.60 m/s^2/s with a release line
    # out = max(cmd, prev_out - J*dt). Engagement is triple-gated
    # (sustained positive plateau + a descent beginning + this
    # cycle's MPC trajectory minimum confirming a real onset),
    # because in following the raw command's downward edges are
    # dither, not onsets - every ungated variant raised the
    # following-pool reversal rate. A descent gentler than the cap
    # (a seep-in onset) passes bit-identical, so round 1's t90
    # double-delay cannot recur; the stage never deepens the
    # command; the genuine-braking family (aLeadK <= -0.4 shoulder
    # included) blends the held offset out at 2.0 m/s^2/s instead
    # of round 1's single-frame release. The trajectory minimum
    # is read from this cycle's MPC solution (a_desired_trajectory
    # was set above, before this block). ORDERING CONTRACT: this
    # stage runs BEFORE 7) - in the small overlap the terminal
    # profile takes precedence.
    a_target = brake_onset_shaper.update(a_target, self.dt,
                                                          lead_one.status, lead_one.aLeadK,
                                                          self.output_should_stop,
                                                          traj_min)

    return a_target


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

    lead_rescue = False  # local mod (2026-12-10): lead-present rescue this cycle (stage 8)
    if self.is_e2e(sm):
      # local mod (2026-12-09): blend rescue, N-BOX only (G1 diagnosis
      # candidate 2 - see e2e_longitudinal_shaping.py). The model plans
      # lead following only and never recovers to the set speed, so
      # when the road ahead is effectively clear the MPC command is
      # adopted instead of the min() blend: at once with no lead, and
      # through the gate's state machine when a lead is present but
      # departing (sustained vRel >= +0.5, hysteresis + dwell +
      # cooldown against source chattering). A command adopted with a
      # lead present is capped at LEAD_RESCUE_ACCEL_CAP on adoption,
      # which keeps the surge-pool guarantee (no >= 0.6 commands)
      # structural; the standard clip and the e2e ceiling below still
      # apply to rescued commands, and the classic path never enters
      # here (the gate is only stepped inside this branch and is reset
      # in the classic branch, so no state leaks across mode switches).
      lead_one = sm['radarState'].leadOne
      v_rel_evidence = lead_one.vRel
      if self.CP.carFingerprint == "HONDA_NBOX_2G":
        # local mod (2026-12-11): the rescue gate and closing gain share
        # filtered far-lead vRel evidence (single-frame radar jumps at
        # 60-105 m were cutting off sustained acceleration); raw radar
        # still drives the MPC, model, FCW and every aLeadK bypass.
        if reset_state:
          self.lead_vrel_evidence.reset()
        else:
          v_rel_evidence = self.lead_vrel_evidence.update(lead_one.status, lead_one.vRel, lead_one.dRel,
                                                          v_ego, lead_one.aLeadK, self.dt)
        rescue = self.rescue_gate.update(lead_one.status, v_rel_evidence, lead_one.dRel,
                                         v_ego, lead_one.aLeadK, self.dt)
        if rescue and not reset_state:
          lead_rescue = bool(lead_one.status)
          if lead_one.status:
            output_a_target = min(output_a_target_mpc, LEAD_RESCUE_ACCEL_CAP)
          else:
            output_a_target = output_a_target_mpc
        else:
          output_a_target = min(output_a_target_e2e, output_a_target_mpc)
      else:
        output_a_target = min(output_a_target_e2e, output_a_target_mpc)
      self.output_should_stop = output_should_stop_e2e or output_should_stop_mpc
      if output_a_target < output_a_target_mpc:
        self.mpc.source = LongitudinalPlanSource.e2e
    else:
      self.rescue_gate.reset()
      self.lead_vrel_evidence.reset()  # local mod (2026-12-11): no vRel evidence while e2e is inactive
      output_a_target = output_a_target_mpc
      self.output_should_stop = output_should_stop_mpc
      self.stop_approach_shaper.reset()  # local mod (2026-12-09): no stage-5 state while e2e is inactive
      self.congestion_shaping.reset()  # local mod (2026-12-09): no congestion-sync state while e2e is inactive
      self.brake_onset_shaper.reset()  # local mod (2026-12-09): no brake-onset state while e2e is inactive

    for idx in range(2):
      accel_clip[idx] = np.clip(accel_clip[idx], self.prev_accel_clip[idx] - 0.05, self.prev_accel_clip[idx] + 0.05)
    self.output_a_target = np.clip(output_a_target, accel_clip[0], accel_clip[1])
    self.prev_accel_clip = accel_clip

    # local mod (2026-12-09): the launch assist window (item 2 below) is
    # cleared whenever the planner resets, so a stale window can never
    # survive a disengagement. The free-accel build-up state (item 8
    # below) tracks the current output for the same reason. Both are
    # output-neutral outside the e2e block.
    if reset_state and self.CP.carFingerprint == "HONDA_NBOX_2G":
      self.launch_timer = 0.0
      self.stop_approach_shaper.reset()  # local mod (2026-12-09): stage-5 state never survives a reset
      self.congestion_shaping.reset()  # local mod (2026-12-09): congestion-sync state never survives a reset
      self.brake_onset_shaper.reset()  # local mod (2026-12-09): brake-onset state never survives a reset
      self.free_accel_buildup.track(self.output_a_target)

    # local mod (2026-12-09): Mo-feel shaping of the e2e blend, N-BOX only.
    # Runs only while is_e2e is active (Experimental Mode, incl. DEC blended),
    # downstream of the min(model, MPC) blend and the standard clip. The
    # classic path (Experimental Mode OFF) never enters here and keeps the
    # 1.75-era behaviour exactly.
    if self.CP.carFingerprint == "HONDA_NBOX_2G" and not reset_state and self.is_e2e(sm):
      # Launch window bookkeeping for item 2): arm while a stop is being
      # commanded at standstill, decay over LAUNCH_WINDOW_S otherwise.
      if self.output_should_stop and v_ego < LAUNCH_ARM_MAX_V:
        self.launch_timer = LAUNCH_WINDOW_S
      elif self.launch_timer > 0.0:
        self.launch_timer = max(0.0, self.launch_timer - self.dt)
      traj_min = float(np.min(self.a_desired_trajectory))
      self.output_a_target = self._shape_e2e_stages_1_to_6(self.output_a_target, output_a_target_e2e,
                                                           lead_one, v_ego, self.congestion_shaping,
                                                           self.brake_onset_shaper, traj_min,
                                                           lead_rescue=lead_rescue, v_rel_evidence=v_rel_evidence)

      # 7) stop-approach shaping toward Mo's terminal profile
      # (STOP-APPROACH.md): in the committed-stop regime (lead stopped,
      # crawl speed, <= 12 m of travel left) the blend tapers to about
      # -0.2 while Mo holds a firm plateau (-0.57..-0.8), so the
      # command is capped at his plateau. Stateful only through the
      # genuine-braking lockout (aLeadK <= -1.0 / command <= -1.5 /
      # FCW disarm it for the rest of that stop), which keeps the
      # G1/G2 guard windows bit-identical by construction. ORDERING
      # CONTRACT (satisfied since the brake-onset round-2 build):
      # this stage runs AFTER 6) brake-onset - in the small overlap
      # the terminal profile takes precedence over the onset shaping.
      self.output_a_target = self.stop_approach_shaper.update(self.output_a_target, v_ego,
                                                              lead_one.status, lead_one.vRel,
                                                              lead_one.dRel, lead_one.aLeadK, self.fcw)

      # 8) free-accel build-up (型2): with no lead and a real set-speed
      # deficit, fit the command's rise to Mo's measured build-up
      # profile (one-pole lag, tau by speed - see FreeAccelBuildup in
      # e2e_longitudinal_shaping.py). The ceiling (step 1) is
      # untouched - this shapes the approach to the level, never the
      # level. Its gate (no lead, positive command) and 7)'s gate
      # (stopped lead, negative command) are mutually exclusive on
      # every frame, so running last cannot interact with 7).
      # Downward moves and any lead/reset pass instantly. While the
      # gate is closed with a lead present, the state tracks the
      # shadow chain's output instead of the final command
      # (G1-BUILD.md section 11): the blend rescue legitimately
      # changes lead-present commands, and tracking those would make
      # the rise after the lead disappears depend on whether the
      # rescue had fired. The shadow is driven by the no-rescue
      # blend, so the tracked state - and therefore every no-lead
      # rise - is identical with and without the rescue; in the
      # subset configuration the shadow chain IS the real chain.
      # local mod (2026-12-10): the same one-pole build-up also softens
      # a lead-present rescue rise (it previously stepped to the
      # ceiling in one frame - measured jerk ~1.2 m/s^3 class on
      # 2026-12-10, 0 -> +0.32..+0.44 in 0.3 s), and while the gate is
      # closed the state tracks the ACTUAL final command, not the
      # no-rescue shadow chain (removed): tracking the shadow made
      # every lead dropout collapse the command to the shadow's
      # coasting level and every reappearance step it back. Downward
      # moves still pass instantly, so braking is never delayed.
      # local mod (2026-12-11): a lead-present rescue rise uses 0.6x
      # the no-lead tau (LEAD_RESCUE_BUILDUP_TAU_SCALE - measured
      # hesitation, see e2e_longitudinal_shaping.py). lead_rescue is
      # only set from bool(lead_one.status) above, so the explicit
      # status check is a no-op guard, and the no-lead arm always
      # keeps tau_scale=1.0. The shared build-up state can still carry
      # a faster rescue rise into the first no-lead frames (measured
      # 70 frames, max +0.0084 m/s^2, route 63) - not bit-identical.
      if ((not lead_one.status and v_ego >= 2.0 and v_cruise - v_ego >= 0.5)
          or (lead_rescue and v_ego >= 3.0)) \
          and self.output_a_target > 0.0 and not self.output_should_stop:
        tau_scale = LEAD_RESCUE_BUILDUP_TAU_SCALE if (lead_rescue and lead_one.status) else 1.0
        self.output_a_target = self.free_accel_buildup.update(self.output_a_target, v_ego, self.dt, tau_scale=tau_scale)
      else:
        self.free_accel_buildup.track(self.output_a_target)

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
