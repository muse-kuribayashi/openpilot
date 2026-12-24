#!/usr/bin/env python3
import math

import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.nbox_longitudinal import nbox_t_follow, nbox_openpilot_longitudinal
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource, MPC_SOURCES, get_safe_obstacle_distance
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
A_FORCE_DECEL_MIN = -1.2  # unresponsive driver, soft disable
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]

# Muse Pilot X (2026-12-23, minimal change #1): highway-only E2E -> MPC rescue.
# Measured on the 2026-12-23 morning route: with longitudinalPlanSource == e2e,
# no-lead driving at >= 65 km/h sat at v_p50 78.9 km/h with a_mean +0.019 m/s^2
# for 131 s (the e2e plan's ceiling), and the e2e visual brake fired while a
# faster lead was pulling away (thw 1.42 s, vRel +5.6 km/h, -0.98 m/s^2). When
# the gate is active, the e2e candidate is excluded from the min() so the
# MPC/cruise plans govern. The gate is the stateful design from the Google
# Antigravity Orchestrator W3 review (2026-12-23), verified on all 60 segments
# of the 2026-12-22 evening route: transitions 33.3 -> 2.1/min vs a stateless
# draft, zero short-ON episodes, zero model-only-brake and curve leaks.
# Fixes: (1) speed/thw/vRel hysteresis + filtered vRel + dwell/cooldown,
# (2) both radar leads checked, hard exit on any braking/closing lead,
# (3) model-only-brake veto (shouldStop or strong negative e2e accel),
# (4) curve veto so the e2e curve slowdown is never dropped in a bend,
# (5) upward accel step limited to +0.04 m/s^2 per frame while rescued
# (downward steps and gate exits are never delayed). Below ~50 km/h the gate
# can never engage. should_stop still considers every candidate, and
# ACCEL_MIN/MAX, FCW and panda limits are untouched.
HIGHWAY_E2E_RESCUE = True
HIGHWAY_RESCUE_UP_STEP = 0.025  # [m/s^2 per frame] Drive+2: +0.50 m/s^3 at 20 Hz (was 0.04)
# Drive+2 (2026-12-23 night, route 94 surges + Neon review): the rescue
# had no peak cap, so release bursts reached +2.34 m/s^2. Cap the
# rescued output's positive side; decel side and gate exits untouched.
HIGHWAY_RESCUE_ACCEL_CAP = 0.45  # [m/s^2]
# Drive+8 B3 stage 1 (Neon round-6): personality caps, tightening only.
HIGHWAY_RESCUE_ACCEL_CAP_BY_PERSONALITY = {"relaxed": 0.38, "standard": 0.45, "aggressive": 0.45}
# Independent steer guard: model-curvature veto alone missed a surge at
# 63 deg actual steering (S#9). Block entry above 12 deg, hard-exit at 15.
HIGHWAY_RESCUE_STEER_ENTER_MAX = 12.0  # [deg]
HIGHWAY_RESCUE_STEER_EXIT = 15.0  # [deg]
# H2-Prep (Neon 2026-12-24): gentle-curve LPF only (emergency ay/steer stay raw, 0 ms lag).
HIGHWAY_RESCUE_CURV_LPF_TAU = 0.5  # [s]

# W1 launch assist (default OFF via W1LaunchEnabled; uses lead.present for 0.11.3 compatibility).
LAUNCH_BYPASS_WINDOW_S = 4.0
LAUNCH_BYPASS_MAX_V = 4.5          # m/s (16.2 km/h)
LAUNCH_ACCEL_CAP = 1.15            # m/s^2 (Mo manual benchmark a0_3=+1.15)
LAUNCH_RELEASE_MIN_D = 5.0         # m
LAUNCH_RELEASE_MIN_VLEAD = 0.8     # m/s
LAUNCH_RELEASE_MIN_VREL = 0.6      # m/s
LAUNCH_RELEASE_MIN_ALEAD = 0.2     # m/s^2
LAUNCH_BYPASS_MIN_D = 4.5          # m
LAUNCH_BYPASS_MIN_VREL = 0.3       # m/s
LAUNCH_BYPASS_MIN_ALEAD = -0.3     # m/s^2


def lead_confirmed_departing(lead) -> bool:
  return bool(lead.present and lead.dRel >= LAUNCH_RELEASE_MIN_D and lead.vLead >= LAUNCH_RELEASE_MIN_VLEAD
              and lead.vRel >= LAUNCH_RELEASE_MIN_VREL and lead.aLeadK >= LAUNCH_RELEASE_MIN_ALEAD)


def lead_safe_for_launch(lead) -> bool:
  if not lead.present:
    return True
  return bool(lead.dRel >= LAUNCH_BYPASS_MIN_D and lead.vRel >= LAUNCH_BYPASS_MIN_VREL
              and lead.aLeadK >= LAUNCH_BYPASS_MIN_ALEAD)


class HighwayE2ERescueGate:
  def __init__(self):
    self.reset()

  def reset(self):
    self.active = False
    self.spd_ok = False
    self.enter_t = 0.0
    self.exit_t = 0.0
    self.dwell_t = 0.0
    self.cooldown_t = 0.0
    self.vrel_filt = [None, None]
    self.abs_curv_filt = 0.0

  def _filt_vrel(self, idx, lead, v_ego, dt):
    if not lead.present:
      self.vrel_filt[idx] = None
      return 0.0
    thw = lead.dRel / max(v_ego, 0.1)
    if thw >= 2.0 and lead.aLeadK > -0.4:
      if self.vrel_filt[idx] is None:
        self.vrel_filt[idx] = 0.0
      self.vrel_filt[idx] += (lead.vRel - self.vrel_filt[idx]) * (1.0 - math.exp(-dt / 0.4))
    else:
      self.vrel_filt[idx] = lead.vRel
    return self.vrel_filt[idx]

  def _hard_exit(self):
    if self.active:
      self.cooldown_t = 1.5
    self.active = False
    self.enter_t = self.exit_t = self.dwell_t = 0.0
    return False

  def update(self, v_ego, lead_one, lead_two, m_a, m_ss, abs_curv, dt, abs_steer_deg=0.0):
    # Fix 1a: speed hysteresis 52 / 47 km/h
    if not self.spd_ok and v_ego >= 52.0 / 3.6:
      self.spd_ok = True
    elif self.spd_ok and v_ego < 47.0 / 3.6:
      self.spd_ok = False

    vr1 = self._filt_vrel(0, lead_one, v_ego, dt)
    vr2 = self._filt_vrel(1, lead_two, v_ego, dt)
    if math.isfinite(abs_curv) and dt > 0.0:
      a_c = 1.0 - math.exp(-dt / HIGHWAY_RESCUE_CURV_LPF_TAU)
      self.abs_curv_filt += a_c * (abs_curv - self.abs_curv_filt)
    leads = []
    if lead_one.present:
      leads.append((lead_one.dRel, vr1, lead_one.vRel, lead_one.aLeadK))
    if lead_two.present:
      leads.append((lead_two.dRel, vr2, lead_two.vRel, lead_two.aLeadK))

    # Fix 3 & 4: instant safety / curve vetoes
    if not self.spd_ok or m_ss or m_a < -1.5:
      return self._hard_exit()
    if abs_steer_deg >= HIGHWAY_RESCUE_STEER_EXIT:
      return self._hard_exit()
    if abs_curv * v_ego * v_ego >= 1.5:
      return self._hard_exit()
    if not leads:
      if m_a < -0.35 or self.abs_curv_filt > 1.0e-3:
        return self._hard_exit()
      cond_enter = cond_hold = True
    else:
      all_far = True
      for d, vrf, vrr, ak in leads:
        thw = d / max(v_ego, 0.1)
        if ak <= -1.0 or thw < 1.2 or (vrr <= -2.0 and thw < 3.5):
          return self._hard_exit()
        if thw < 2.8:
          all_far = False
      if (all_far and m_a < -0.50) or self.abs_curv_filt > 1.5e-3:
        return self._hard_exit()
      cond_enter = all(
        (d / max(v_ego, 0.1) >= 2.8 and vrf >= -0.3 and ak > -1.0) or
        (d / max(v_ego, 0.1) >= 1.4 and vrf >= 1.0 and ak > -0.5)
        for d, vrf, _, ak in leads
      )
      cond_hold = all(
        (d / max(v_ego, 0.1) >= 2.5 and vrf >= -0.6 and ak > -1.0) or
        (d / max(v_ego, 0.1) >= 1.25 and vrf >= 0.6 and ak > -0.5)
        for d, vrf, _, ak in leads
      )

    if self.active:
      self.dwell_t += dt
      if not cond_hold:
        self.exit_t += dt
        if self.exit_t >= 0.4 and self.dwell_t >= 1.0:
          return self._hard_exit()
      else:
        self.exit_t = 0.0
      return True

    if self.cooldown_t > 0.0:
      self.cooldown_t = max(0.0, self.cooldown_t - dt)
      self.enter_t = 0.0
      return False
    if cond_enter and abs_steer_deg <= HIGHWAY_RESCUE_STEER_ENTER_MAX and abs_curv * v_ego * v_ego < 1.2:
      self.enter_t += dt
      if self.enter_t >= (0.2 if not leads else 0.5):
        self.active = True
        self.dwell_t = self.exit_t = 0.0
        return True
    else:
      self.enter_t = 0.0
    return False


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, a_min=A_CRUISE_MIN):
  target_accel = np.clip(v_cruise - v_ego, a_min, ACCEL_MAX)
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  target_accel = float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


class LongitudinalPlanner:
  def __init__(self, CP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    self.fcw = False
    self._rescue_gate = HighwayE2ERescueGate()
    self.dt = dt
    self.accel_boost = AccelBoost()
    self.curve_speed = CurveSpeed(dt)
    from openpilot.selfdrive.controls.lib.csc_shadow import CscShadowLogger
    self._csc_shadow = CscShadowLogger()

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False
    self.launch_bypass_timer = 0.0
    self._w1_enabled = False
    self._w1_frame = 0
    self._w1_params = None

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def update(self, sm):
    v_ego = sm['carState'].vEgo
    personality = sm['selfdriveState'].personality
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    a_cruise_min = A_CRUISE_MIN
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0
      a_cruise_min = A_FORCE_DECEL_MIN

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    reset_state = reset_state or not v_cruise_initialized

    if reset_state:
      self.v_desired_filter.x = v_ego
      self.output_a_target = np.clip(sm['carState'].aEgo, ACCEL_MIN, ACCEL_MAX)
      self.a_cruise = self.output_a_target
      self.accel_boost.reset()
      self.curve_speed.reset()
      self._rescue_gate.reset()

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    self.mpc.set_weights(prev_accel_constraint, personality=personality)
    # Muse Pilot X: personality following time only for N-BOX openpilot
    # longitudinal (Drive+3, relaxed THW 2.65 s anchor); the stock-ACC
    # warning plan and other cars pass None and keep the stock following time
    t_follow = nbox_t_follow(personality, v_ego) if nbox_openpilot_longitudinal(self.CP) else None
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
      self.mpc.update(sm['modelV2'], sm['radarState'], personality=personality, t_follow=t_follow)
    else:
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
      self.mpc.update(None, sm['radarState'], personality=personality, t_follow=t_follow)

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Save starting point for next iteration
    a_prev = self.output_a_target

    action_t =  self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    output_should_stop_mpc = should_stop(v_ego, output_a_target_mpc)
    curve_offset = self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration + curve_offset
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    self.a_cruise = get_cruise_accel(v_cruise, self.v_desired_filter.x, self.a_cruise, self.output_a_target, self.dt, a_cruise_min)
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, curve_offset)

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop),
                  (output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e)]

    rescue = False
    if HIGHWAY_E2E_RESCUE and nbox_openpilot_longitudinal(self.CP):
      rescue = self._rescue_gate.update(v_ego, sm['radarState'].leadOne, sm['radarState'].leadTwo,
                                         output_a_target_e2e, output_should_stop_e2e,
                                         abs(sm['modelV2'].action.desiredCurvature), self.dt,
                                         abs(sm['carState'].steeringAngleDeg))
    selectable = candidates
    if rescue:
      selectable = [c for c in candidates if c[1] != LongitudinalPlanSource.e2e]
    output_a_target, self.mpc.source, _ = min(selectable, key=lambda c: c[0])
    if rescue:
      from openpilot.selfdrive.controls.lib.mpx_tune import tune_slewed as _tune_slewed, record_applied_if_changed
      record_applied_if_changed()
      output_a_target = min(output_a_target, min(HIGHWAY_RESCUE_ACCEL_CAP_BY_PERSONALITY.get(str(personality), HIGHWAY_RESCUE_ACCEL_CAP), _tune_slewed("RescueCap", self.dt)))
      if output_a_target > a_prev:
        output_a_target = min(output_a_target, a_prev + _tune_slewed("RescueUpStep", self.dt))
    self.output_should_stop = any(should_stop for _, _, should_stop in candidates)

    # Muse Pilot X (N-BOX openpilot longitudinal only, candidate L1): the
    # deterministic should_stop gate (v_ego < 0.3 m/s) can be unreachable at
    # creep speeds, because the plan's own decel demand saturates around
    # -0.14 m/s^2 there and the car settles above the gate, so the stopping
    # state's hold ramp (stopAccel) never engages while the gap keeps
    # shrinking (measured 2026-12-18: v ~0.39 m/s, command -0.14..-0.33,
    # stopping state for 4 samples in the whole drive). When the MPC is
    # following a lead that has essentially stopped, the car is already
    # inside the desired stopping envelope and the plan still asks for
    # decel, declare the stop so the existing stopping profile holds the
    # car. No safety limit changes; this only reaches the designed hold
    # state in the regime it was built for. Clears as soon as the lead
    # moves again (vLead >= 0.3), so stop-and-go resume is unchanged.
    if not self.output_should_stop and nbox_openpilot_longitudinal(self.CP) and self.mpc.source in MPC_SOURCES:
      lead = (sm['radarState'].leadOne, sm['radarState'].leadTwo)[MPC_SOURCES.index(self.mpc.source)]
      if (lead.present and lead.vLead < 0.3 and v_ego < 0.6 and output_a_target < 0.0
          and self.mpc.params[0, 2] < get_safe_obstacle_distance(v_ego, t_follow)):
        self.output_should_stop = True

    # W1 launch assist (opt-in W1LaunchEnabled=1; default OFF). Leaves L1 stop-hold untouched.
    self._w1_frame += 1
    if self._w1_frame % 100 == 1:
      try:
        if self._w1_params is None:
          from openpilot.common.params import Params
          self._w1_params = Params()
        self._w1_enabled = bool(self._w1_params.get_bool("W1LaunchEnabled"))
      except Exception:
        self._w1_enabled = False
    if self._w1_enabled and nbox_openpilot_longitudinal(self.CP):
      lead_one = sm['radarState'].leadOne
      lead_two = sm['radarState'].leadTwo
      if reset_state:
        self.launch_bypass_timer = 0.0
      elif self.output_should_stop and v_ego < 0.5:
        self.launch_bypass_timer = LAUNCH_BYPASS_WINDOW_S
      elif self.launch_bypass_timer > 0.0:
        self.launch_bypass_timer = max(0.0, self.launch_bypass_timer - self.dt)
      l2_blocking = bool(lead_two.present and lead_two.dRel < max(lead_one.dRel, 10.0) and lead_two.vLead < LAUNCH_RELEASE_MIN_VLEAD)
      if not reset_state and not output_should_stop_mpc and not l2_blocking and lead_confirmed_departing(lead_one):
        self.output_should_stop = False
      if (not reset_state and self.launch_bypass_timer > 0.0 and v_ego < LAUNCH_BYPASS_MAX_V
          and not self.output_should_stop and output_a_target_e2e > -0.3 and output_a_target_mpc > 0.0
          and lead_safe_for_launch(lead_one) and lead_safe_for_launch(lead_two)):
        output_a_target = min(output_a_target_mpc, LAUNCH_ACCEL_CAP)

    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0
    self._csc_shadow.observe(sm, v_ego, v_cruise)

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks()

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True

    pm.send('longitudinalPlan', plan_send)
