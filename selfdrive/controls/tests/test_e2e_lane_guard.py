#!/usr/bin/env python3
"""Unit tests for the G2 lane-perception guard (e2e_lateral_shaping).

Scenarios are synthetic frame scripts at 20 Hz. The Ebina-like scenario
mirrors the measured event: reference latOff -0.09 m, collapse, then
re-acquisition at latOff +0.62 m (shift +0.71 m).
"""
import math
import unittest

from openpilot.selfdrive.controls.lib.e2e_lateral_shaping import (e2e_guard_update, guard_initial_state)

DT = 0.05  # 20 Hz model rate


def run_scenario(frame_fn, n_frames, dt=DT):
  """frame_fn(i, t) -> dict with any of: lat_off, pmin, blinker, steer,
  lat_active, v, kappa. Returns (outs, alerts, actives, fire_times)."""
  state = guard_initial_state()
  prev_cmd = 0.0
  outs, alerts, actives = [], [], []
  for i in range(n_frames):
    t = (i + 1) * dt
    f = frame_fn(i, t)
    lat_off = f.get('lat_off', -0.09)
    fit = (-lat_off, 0.0, 0.0) if math.isfinite(lat_off) else None
    state, out, alert = e2e_guard_update(
      state, lat_off, f.get('pmin', 0.95), f.get('blinker', False), f.get('steer', False),
      f.get('lat_active', True), f.get('v', 27.0), fit, f.get('kappa', 0.0), prev_cmd, dt)
    prev_cmd = out
    outs.append(out)
    alerts.append(alert)
    actives.append(state['episode'] is not None)
  fire_times = [((i + 1) * dt) for i in range(n_frames) if actives[i] and (i == 0 or not actives[i - 1])]
  return outs, alerts, actives, fire_times


def ebina_frame(collapse_t=(10.0, 11.0), settled_off=0.62, **overrides):
  """Baseline -> collapse -> re-acquisition at settled_off. Overrides is
  a dict of extra per-frame keys merged in (e.g. steer windows)."""
  def fn(i, t):
    f = {}
    if collapse_t[0] <= t < collapse_t[1]:
      f['pmin'] = 0.05
      f['lat_off'] = -0.09
      f['kappa'] = 0.0
    elif t >= collapse_t[1]:
      f['lat_off'] = settled_off
      f['kappa'] = -0.014
    else:
      f['lat_off'] = -0.09
      f['kappa'] = 0.002 * math.sin(t * 0.7)
    for k, v in overrides.items():
      f[k] = v(i, t) if callable(v) else v
    return f
  return fn


class TestGuardDetector(unittest.TestCase):
  def test_clean_recovery_no_fire(self):
    # re-acquisition onto the same centre: settled == reference
    outs, alerts, actives, fires = run_scenario(ebina_frame(settled_off=-0.05), 800)
    self.assertEqual(fires, [])
    self.assertFalse(any(alerts))

  def test_ebina_fires(self):
    outs, alerts, actives, fires = run_scenario(ebina_frame(), 800)
    self.assertEqual(len(fires), 1)
    self.assertTrue(14.8 <= fires[0] <= 15.4, f"fire at {fires[0]}")
    self.assertTrue(alerts[int(fires[0] / DT) - 1])

  def test_steering_during_evaluation_no_fire(self):
    outs, alerts, actives, fires = run_scenario(ebina_frame(steer=lambda i, t: 12.0 <= t <= 14.0), 800)
    self.assertEqual(fires, [])

  def test_blinker_during_evaluation_no_fire(self):
    outs, alerts, actives, fires = run_scenario(ebina_frame(blinker=lambda i, t: 12.5 <= t <= 13.5), 800)
    self.assertEqual(fires, [])

  def test_low_speed_no_fire(self):
    outs, alerts, actives, fires = run_scenario(ebina_frame(v=5.0), 800)
    self.assertEqual(fires, [])

  def test_no_reference_no_fire(self):
    # collapse from the very first frame: no confident history
    def fn(i, t):
      if t < 2.0:
        return {'pmin': 0.05, 'lat_off': 0.0, 'kappa': 0.0}
      return {'lat_off': 0.62, 'kappa': -0.014}
    outs, alerts, actives, fires = run_scenario(fn, 800)
    self.assertEqual(fires, [])

  def test_small_shift_no_fire(self):
    # settled offset below the settled threshold
    outs, alerts, actives, fires = run_scenario(ebina_frame(settled_off=0.30), 800)
    self.assertEqual(fires, [])

  def test_episode_suppression(self):
    # a second identical collapse 25 s after the first fire's
    # re-acquisition must not re-fire (same episode, 60 s merge)
    base = ebina_frame()
    def fn(i, t):
      f = base(i, t)
      if 36.0 <= t < 37.0:
        f['pmin'] = 0.05
      elif t >= 37.0:
        f['lat_off'] = 0.62
      # end the first episode quickly so only suppression can block #2
      if 16.0 <= t < 16.1:
        f['steer'] = True
      return f
    outs, alerts, actives, fires = run_scenario(fn, 1200)
    self.assertEqual(len(fires), 1, f"fires: {fires}")


class TestGuardResponse(unittest.TestCase):
  def test_hold_clamps_to_pre_collapse_envelope(self):
    outs, alerts, actives, fires = run_scenario(ebina_frame(), 800)
    i0 = int(fires[0] / DT)
    hold = outs[i0:i0 + int(9.0 / DT)]
    # pre-collapse commands were a +-0.002 sine; the live command after
    # the jump is -0.014, the guard must keep output inside the envelope
    self.assertTrue(all(abs(o) <= 0.0021 for o in hold), f"max hold out {max(abs(o) for o in hold)}")
    self.assertTrue(any(abs(o - (-0.014)) > 0.005 for o in hold))

  def test_zero_envelope_zero_output(self):
    def fn(i, t):
      f = ebina_frame()(i, t)
      if t < 10.0:
        f['kappa'] = 0.0
      return f
    outs, alerts, actives, fires = run_scenario(fn, 800)
    i0 = int(fires[0] / DT)
    self.assertTrue(all(o == 0.0 for o in outs[i0:i0 + 100]))

  def test_steering_releases_instantly(self):
    base = ebina_frame()
    def fn(i, t):
      f = base(i, t)
      if t >= 18.0:
        f['steer'] = True
      return f
    outs, alerts, actives, fires = run_scenario(fn, 800)
    i_rel = int(18.0 / DT) - 1
    self.assertFalse(actives[i_rel + 1])
    self.assertEqual(outs[i_rel + 1], -0.014)  # back to the live command at once

  def test_disengage_ends_episode(self):
    base = ebina_frame()
    def fn(i, t):
      f = base(i, t)
      if t >= 18.0:
        f['lat_active'] = False
      return f
    outs, alerts, actives, fires = run_scenario(fn, 800)
    self.assertFalse(actives[int(18.0 / DT) + 1])

  def test_revalidation_blends_out(self):
    base = ebina_frame()
    def fn(i, t):
      f = base(i, t)
      if t >= 20.0:
        f['lat_off'] = -0.09  # perception agrees with the reference again
        f['kappa'] = -0.014
      return f
    outs, alerts, actives, fires = run_scenario(fn, 1000)
    # episode ends after 5 s re-validation + 1.5 s blend (~26.5 s)
    end_idx = next(i for i in range(int(20.0 / DT), len(actives)) if not actives[i])
    end_t = (end_idx + 1) * DT
    self.assertTrue(26.0 <= end_t <= 27.2, f"episode ended at {end_t}")
    # the blend is smooth: no single-frame jump back to the live command
    blend = outs[int(25.0 / DT):end_idx + 1]
    steps = [abs(blend[j + 1] - blend[j]) for j in range(len(blend) - 1)]
    self.assertTrue(max(steps) < 0.004, f"max blend step {max(steps)}")

  def test_no_revalidation_on_fit_intercept_alone(self):
    # Regression (route 54 replay, G2-GUARD-BUILD.md): after the fire
    # the quadratic fit's intercept extrapolated back to the reference
    # within ~3 s while the raw centre offset stayed shifted for the
    # whole event. Re-validation must judge lat_off, not the fit
    # intercept: here the fit sits exactly on the reference from the
    # fire on, lat_off stays at +0.62, and the episode must persist
    # through the hand-back into the alert tail.
    state = guard_initial_state()
    prev_cmd = 0.0
    actives, alerts, outs = [], [], []
    n = int(60.0 / DT)
    for i in range(n):
      t = (i + 1) * DT
      if t < 10.0:
        lat_off, pmin, kappa = -0.09, 0.95, 0.001
        fit = (0.09, 0.0, 0.0)
      elif t < 11.0:
        lat_off, pmin, kappa = -0.09, 0.05, 0.0
        fit = (0.09, 0.0, 0.0)
      else:
        lat_off, pmin, kappa = 0.62, 0.95, -0.014
        fit = (0.09, 0.0, 0.0)  # intercept back on the reference
      state, out, alert = e2e_guard_update(state, lat_off, pmin, False, False, True, 27.0,
                                           fit, kappa, prev_cmd, DT)
      prev_cmd = out
      actives.append(state['episode'] is not None)
      alerts.append(alert)
      outs.append(out)
    fires = [i for i in range(n) if actives[i] and (i == 0 or not actives[i - 1])]
    self.assertEqual(len(fires), 1)
    i_fire = fires[0]
    # still active at fire+35 s (alert tail), output fully handed back
    i_tail = i_fire + int(35.0 / DT)
    self.assertTrue(actives[i_tail])
    self.assertEqual(outs[i_fire + int(30.5 / DT)], -0.014)
    self.assertTrue(any(alerts[i_tail:i_tail + int(9.0 / DT)]))

  def test_decay_handback_and_alert_tail(self):
    outs, alerts, actives, fires = run_scenario(ebina_frame(), 1600)
    t_fire = fires[0]
    def out_at(sec_after):
      return outs[int((t_fire + sec_after) / DT) - 1]
    # decay midpoint (fire+12.5): authority 0.625 -> out between live and target
    mid = out_at(12.5)
    self.assertTrue(-0.014 < mid < -0.002, f"decay out {mid}")
    # hand-back complete at fire+30: output is the live command again,
    # but the episode (alert tail) is still active and still pulsing
    self.assertEqual(out_at(30.5), -0.014)
    i_tail = int((t_fire + 31.0) / DT)
    self.assertTrue(actives[i_tail])
    self.assertTrue(any(alerts[i_tail:i_tail + int(9.0 / DT)]))


if __name__ == '__main__':
  unittest.main()
