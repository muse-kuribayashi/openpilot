"""Stage-1 N-BOX stock-camera lead confirmation: synthetic only.

No car, panda, socket or log is touched. The point of most of these is the
invariant: an OEM object alone never creates a lead, never strengthens
braking, and no OEM distance/velocity value ever enters the lead.
"""
import copy
import itertools
import pathlib

from openpilot.selfdrive.car import nbox_shadow_objects as sh
from openpilot.selfdrive.controls.lib.nbox_oem_confirm import CONFIRMED_PROB_FLOOR, OemLeadConfirmer

PERIOD = 1.0 / 14.88
T0 = 1000.0


def obj(uid=1, d=20.0, az=1024, v_raw=1728, age=2.0, oid=7, slot=0):
  return sh.ShadowObject(slot=slot, oem_id=oid, dist_raw=round(d / 0.05), az_raw=az, v_raw=v_raw,
                         inv_raw=500, bbox_a_raw=1094, bbox_b_raw=954, f0b1=116, f0b6=3,
                         f0_counter=1, f4_counter=1, d_m=d, y_m_provisional=0.0, v_mps_provisional=0.0,
                         track_uid=uid, age_cycles=30, age_s=age, flags=0)


class Feeder:
  def __init__(self, conf=None, start=T0):
    self.conf = conf or OemLeadConfirmer()
    self.n, self.t = 0, start

  def cycle(self, objects, status=sh.STATUS_OK, dt=PERIOD):
    payload = sh.encode_payload(self.n, int(self.t * 1e9), status, objects if status == sh.STATUS_OK else [])
    self.n += 1
    last, self.t = self.t, self.t + dt
    self.conf.update_payload(payload)
    return last

  def track(self, n=20, d_end=20.0, slope=0.0, **kw):
    """n cycles ending at d_end, moving at slope m/s (with 0.05 m dither so a
    steady follow is not a frozen tracker). Returns the last cycle time."""
    t = None
    for i in range(n):
      d = d_end - slope * (n - 1 - i) * PERIOD + (0.05 if i % 3 == 0 else 0.0)
      t = self.cycle([obj(d=d, **kw)])
    return t


def lead(prob=0.6, d=20.0, **kw):
  return {'dRel': d, 'yRel': 0.3, 'vRel': -1.0, 'vLead': 9.0, 'vLeadK': 9.0, 'aLeadK': -0.5,
          'aLeadTau': 0.3, 'present': True, 'modelProb': prob, 'radar': False, 'radarTrackId': -1, **kw}


def test_stage1_enabled_by_deliberate_flip():
  # Stage 1 was enabled deliberately on 2026-12-19 (Mo go; see
  # OEM-LEAD-CANDIDATE-20261219.md). Stage 2b (DELTA) remains OFF.
  assert sh.NBOX_OEM_LEAD_CONFIRM_ENABLED is True
  assert sh.NBOX_OEM_DELTA_ENABLED is False
  root = pathlib.Path(sh.__file__).parents[2]
  radard = (root / 'selfdrive/controls/radard.py').read_text()
  card = (root / 'selfdrive/car/card.py').read_text()
  # the reserved field is only ever reached behind the constant
  assert "if (NBOX_OEM_LEAD_CONFIRM_ENABLED or NBOX_OEM_DELTA_ENABLED) and CP.carFingerprint == 'HONDA_NBOX_2G':" in radard
  assert "services.append('customReservedRawData0')" in radard
  assert "if NBOX_OEM_LEAD_CONFIRM_ENABLED or NBOX_OEM_DELTA_ENABLED else []" in card
  assert sh.AZ_LSB_PER_RAD_PROV == 1850.0
  from openpilot.selfdrive.controls.radard import RadarD
  assert RadarD().nbox_confirmer is None


def test_gate_match_floors_prob_only():
  f = Feeder()
  t = f.track()
  before = lead()
  after = f.conf.apply(before, 10.0, t + 0.1)
  assert after['modelProb'] == CONFIRMED_PROB_FLOOR == 0.85
  assert {k: v for k, v in after.items() if k != 'modelProb'} == {k: v for k, v in before.items() if k != 'modelProb'}
  assert before['modelProb'] == 0.6  # caller's dict not mutated


def test_never_arms_fcw_and_never_touches_high_prob():
  f = Feeder()
  t = f.track()
  for prob in (0.51, 0.6, 0.84, 0.85, 0.88, 0.9, 0.95, 1.0):
    after = f.conf.apply(lead(prob=prob), 10.0, t + 0.1)
    # long_mpc: process_lead branches on >0.5, FCW counter on >0.9
    assert (after['modelProb'] > 0.5) == (prob > 0.5)
    assert (after['modelProb'] > 0.9) == (prob > 0.9)
    if prob >= 0.85:
      assert after['modelProb'] == prob


def test_oem_alone_creates_nothing():
  f = Feeder()
  t = f.track()
  for absent in ({'present': False}, lead(present=False), lead(prob=0.5), lead(prob=0.2)):
    assert f.conf.apply(copy.deepcopy(absent), 10.0, t + 0.1) == absent


def test_model_alone_unchanged():
  c = OemLeadConfirmer()
  assert c.apply(lead(), 10.0, T0) == lead()
  f = Feeder()
  t = f.cycle([])
  assert f.conf.apply(lead(), 10.0, t + 0.1) == lead()


def test_stale_future_and_incomplete_fail_closed():
  f = Feeder()
  t = f.track()
  assert f.conf.apply(lead(), 10.0, t + 0.26) == lead()   # old cycle
  assert f.conf.apply(lead(), 10.0, t - 0.11) == lead()   # cycle from the future
  assert f.conf.apply(lead(), 10.0, t + 0.1)['modelProb'] == 0.85
  t2 = f.cycle([], status=sh.STATUS_INCOMPLETE)
  assert f.conf.apply(lead(), 10.0, t2 + 0.1) == lead()   # never hold the last good cycle
  f.track(n=3)
  t3 = f.cycle([], status=sh.STATUS_STALE)
  assert f.conf.apply(lead(), 10.0, t3 + 0.1) == lead()


def test_frozen_tracker_rejected():
  f = Feeder()
  t = None
  for _ in range(20):
    t = f.cycle([obj(d=20.0)])  # identical dist/az/v raw while moving
  assert f.conf.apply(lead(), 10.0, t + 0.1) == lead()
  # the same stillness at a standstill is not called frozen (gate may still pass)
  assert f.conf.confirmed(lead(), 0.0, t + 0.1)


def test_young_saturated_floor_and_range():
  for kw, d_lead in (({'age': 0.9}, 20.0), ({'v_raw': 50}, 20.0), ({'v_raw': 3400}, 20.0),
                     ({'v_raw': 0}, 20.0), ({}, 20.0)):
    f = Feeder()
    t = f.track(**kw) if kw else f.track(d_end=6.0)
    assert f.conf.apply(lead(d=d_lead if kw else 6.0), 10.0, t + 0.1) == lead(d=d_lead if kw else 6.0)
  f = Feeder()  # OEM at the ~6 m floor, model closer still: no confirmation either way
  t = f.track(d_end=6.0)
  assert f.conf.apply(lead(d=5.0), 10.0, t + 0.1) == lead(d=5.0)
  assert f.conf.apply(lead(d=7.9), 10.0, t + 0.1) == lead(d=7.9)
  f = Feeder()  # beyond the validated 60 m
  t = f.track(d_end=65.0)
  assert f.conf.apply(lead(d=65.0), 10.0, t + 0.1) == lead(d=65.0)


def test_stationary_confirms_oncoming_and_offcentre_do_not():
  f = Feeder()  # stopped car: distance falls at ego speed, gate E includes it
  t = f.track(d_end=20.0, slope=-10.0, v_raw=500)
  assert f.conf.apply(lead(), 10.0, t + 0.1)['modelProb'] == 0.85
  f = Feeder()  # oncoming-like slope, unsaturated field, dead centre
  t = f.track(d_end=20.0, slope=-20.0, v_raw=500)
  assert f.conf.apply(lead(), 10.0, t + 0.1) == lead()
  f = Feeder()  # |y| well over 1.5 m at 1850 LSB/rad
  t = f.track(az=1024 + 300)
  assert f.conf.apply(lead(), 10.0, t + 0.1) == lead()
  f = Feeder()  # just inside centre: 20*tan(130/1850) = 1.41 m
  t = f.track(az=1024 + 130)
  assert f.conf.apply(lead(), 10.0, t + 0.1)['modelProb'] == 0.85


def test_disagreement_ambiguity_and_immediate_release():
  f = Feeder()
  t = f.track(d_end=32.0)  # |32-20| > 6 + 0.15*20
  assert f.conf.apply(lead(), 10.0, t + 0.1) == lead()
  f = Feeder()  # two candidates pass everything: ambiguity is not confirmation
  for i in range(20):
    t = f.cycle([obj(uid=1, d=20.0 + (0.05 if i % 3 == 0 else 0.0)),
                 obj(uid=2, oid=9, slot=1, d=21.0 + (0.05 if i % 3 == 1 else 0.0))])
  assert f.conf.apply(lead(), 10.0, t + 0.1) == lead()
  f = Feeder()  # confirmed, then the object leaves the gate: model-only at once
  t = f.track()
  assert f.conf.apply(lead(), 10.0, t + 0.1)['modelProb'] == 0.85
  t = f.cycle([obj(d=45.0)])
  assert f.conf.apply(lead(), 10.0, t + 0.1) == lead()
  t = f.cycle([])
  assert f.conf.apply(lead(), 10.0, t + 0.1) == lead()


def test_id_change_reuse_restart_and_short_history():
  f = Feeder()
  f.track()
  t = f.cycle([obj(uid=2, age=0.0)])  # new tracklet under a reused ID: young
  assert f.conf.apply(lead(), 10.0, t + 0.1) == lead()
  f = Feeder()
  t = f.track(n=3)  # age field says old, but no causal slope history here
  assert f.conf.apply(lead(), 10.0, t + 0.1) == lead()
  f = Feeder()
  t = f.track()
  assert f.conf.apply(lead(), 10.0, t + 0.1)['modelProb'] == 0.85
  # card restart: cycle counter resets and uids are reissued - history must go
  f.conf.update_payload(sh.encode_payload(0, int((t + 1.0) * 1e9), sh.STATUS_OK, [obj()]))
  assert f.conf.apply(lead(), 10.0, t + 1.1) == lead()
  f = Feeder()  # untracked (duplicate/invalid ID upstream) never confirms
  t = f.track(uid=0)
  assert f.conf.apply(lead(), 10.0, t + 0.1) == lead()


def test_broken_payload_and_garbage():
  f = Feeder()
  t = f.track()
  for bad in (b'', b'test', b'NBXS' + bytes(40), sh.encode_payload(99, int((t + 1) * 1e9), 0, []) + b'x'):
    assert f.conf.update_payload(bad) is False
    assert f.conf.apply(lead(), 10.0, t + 0.1) == lead()
  assert not f.conf.confirmed(lead(d=float('nan')), 10.0, t)
  assert not f.conf.confirmed(lead(), float('inf'), t)


def test_radar_lead_and_values_never_touched():
  f = Feeder()
  t = f.track()
  radar_lead = lead(radar=True, radarTrackId=3)
  assert f.conf.apply(radar_lead, 10.0, t + 0.1) == radar_lead
  for d in (8.0, 12.5, 20.0, 40.0, 60.0):
    f = Feeder()
    t = f.track(d_end=d)
    before = lead(d=d, vRel=-3.25, vLead=6.75, aLeadK=-1.5)
    after = f.conf.apply(before, 10.0, t + 0.1)
    assert after['modelProb'] == 0.85
    assert all(after[k] == before[k] for k in before if k != 'modelProb')


# --- through the real RadarD -------------------------------------------------

class FakeSM:
  def __init__(self, data, model_t_ns, payload=None):
    self.data = data
    self.seen = {'modelV2': True}
    self.recv_frame = {'carState': 1}
    self.logMonoTime = {'modelV2': model_t_ns}
    self.updated = {'customReservedRawData0': payload is not None}
    if payload is not None:
      self.data['customReservedRawData0'] = payload

  def __getitem__(self, k):
    return self.data[k]

  def all_checks(self):
    return True


def fake_sm(model_t, prob=0.6, v_ego=10.0, x=21.52, payload=None):
  import openpilot.cereal.messaging as messaging
  m = messaging.new_message('modelV2')
  m.modelV2.velocity.x = [v_ego]
  leads = m.modelV2.init('leadsV3', 2)
  for i, ld in enumerate(leads):
    ld.prob = prob if i == 0 else 0.0
    ld.x, ld.y, ld.v, ld.a = [x], [0.0], [v_ego], [0.0]
    ld.xStd, ld.yStd, ld.vStd, ld.aStd = [1.0], [1.0], [1.0], [1.0]
  cs = messaging.new_message('carState')
  cs.carState.vEgo = v_ego
  return FakeSM({'modelV2': m.as_reader().modelV2, 'carState': cs.as_reader().carState},
                int(model_t * 1e9), payload)


def radar_data():
  from opendbc.car.structs import car
  return car.RadarData.new_message().as_reader()


def test_radard_disabled_and_enabled_differ_only_in_prob():
  from openpilot.selfdrive.controls.radard import RadarD
  f = Feeder()
  t = f.track()
  off, on = RadarD(), RadarD(nbox_confirmer=f.conf)
  off.update(fake_sm(t + 0.1), radar_data())
  on.update(fake_sm(t + 0.1), radar_data())
  a, b = off.radar_state.leadOne, on.radar_state.leadOne
  assert a.present and b.present and not b.radar and b.radarTrackId == -1
  assert (a.dRel, a.yRel, a.vRel, a.vLead, a.vLeadK, a.aLeadK, a.aLeadTau) == \
         (b.dRel, b.yRel, b.vRel, b.vLead, b.vLeadK, b.aLeadK, b.aLeadTau)
  assert abs(a.modelProb - 0.6) < 1e-6 and abs(b.modelProb - 0.85) < 1e-6
  assert not on.radar_state.leadTwo.present


def test_radard_low_speed_oem_alone_is_not_a_lead():
  # The radarTracks route would make this a lead via low_speed_override
  # (v_ego < 4, |y| < 1, 0.75 < d < 25). Through the reserved field it cannot.
  from openpilot.selfdrive.controls.radard import RadarD
  f = Feeder()
  t = f.track(d_end=12.0)
  rd = RadarD(nbox_confirmer=f.conf)
  rd.update(fake_sm(t + 0.1, prob=0.1, v_ego=2.0, x=13.52), radar_data())
  assert not rd.radar_state.leadOne.present
  assert not rd.radar_state.leadTwo.present


def test_radard_exception_disables_confirmer_not_radard():
  from openpilot.selfdrive.controls.radard import RadarD

  class Boom:
    def update_payload(self, data):
      raise RuntimeError('boom')

    def apply(self, *a):
      raise RuntimeError('boom')

  rd = RadarD(nbox_confirmer=Boom())
  rd.update(fake_sm(T0, payload=b'x'), radar_data())
  assert rd.nbox_confirmer is None and rd.radar_state.leadOne.present
  rd = RadarD(nbox_confirmer=Boom())
  rd.update(fake_sm(T0), radar_data())  # raises in apply instead
  assert rd.nbox_confirmer is None and rd.radar_state.leadOne.present
  assert abs(rd.radar_state.leadOne.modelProb - 0.6) < 1e-6


# --- Stage 2b delta-only correction (default OFF, unmeasured on real logs) ---

def delta_run(steps, dt=0.05, start=T0):
  """steps: (d_model, d_oem or None, uid). One OEM cycle per step."""
  from openpilot.selfdrive.controls.lib.nbox_oem_confirm import OemDeltaCorrector
  c, out, t = OemDeltaCorrector(), [], start
  for i, (dm, do, uid) in enumerate(steps):
    m = None if do is None else {'uid': uid, 'd_oem': do, 'cycle_t': start + i * PERIOD}
    out.append(c.apply(lead(d=dm), m, t))
    t += dt
  return c, out


def test_delta_default_off():
  assert sh.NBOX_OEM_DELTA_ENABLED is False
  from openpilot.selfdrive.controls.radard import RadarD
  assert RadarD().nbox_corrector is None


def test_delta_anchor_smoothing_and_no_correction_while_anchoring():
  # one raw model outlier in the anchor window must not become the anchor
  steps = [(20.0, 20.0, 1), (26.0, 20.0, 1), (20.0, 20.0, 1), (20.0, 20.0, 1), (20.0, 20.0, 1)]
  c, out = delta_run(steps)
  assert all(o['dRel'] == s[0] for o, s in zip(out, steps, strict=True))
  assert c.anchor == (20.0, 20.0)


def test_delta_gain_clamp_rate_limit_and_distance_only():
  # model jumps +4 m and stays, OEM does not move: target 0.25*(0-4) = -1.0 m,
  # reached at 0.5 m/s, never faster, never beyond the clamp
  steps = [(20.0, 20.0, 1)] * 5 + [(24.0, 20.0, 1)] * 80
  _, out = delta_run(steps)
  corr = [o['dRel'] - s[0] for o, s in zip(out, steps, strict=True)]
  assert all(abs(x) <= 1.0 + 1e-9 for x in corr)
  assert all(abs(b - a) <= 0.5 * 0.05 + 1e-9 for a, b in itertools.pairwise(corr))
  assert corr[-1] == -1.0
  before = lead(d=24.0)
  assert all(out[-1][k] == before[k] for k in before if k != 'dRel')  # no velocity correction
  # a much larger disagreement is still clamped at 1.0 m
  _, out = delta_run([(20.0, 20.0, 1)] * 5 + [(20.0, 40.0, 1)] * 80)
  assert out[-1]['dRel'] == 21.0


def test_delta_exit_fade_not_step():
  steps = [(20.0, 20.0, 1)] * 5 + [(24.0, 20.0, 1)] * 80 + [(24.0, None, 1)] * 20
  _, out = delta_run(steps)
  corr = [o['dRel'] - s[0] for o, s in zip(out, steps, strict=True)]
  assert corr[84] == -1.0
  assert all(abs(b - a) <= 2.0 * 0.05 + 1e-9 for a, b in itertools.pairwise(corr[84:]))
  assert corr[-1] == 0.0  # fully model-only again, in 0.5 s of fade


def test_delta_never_creates_lead_and_resets_on_vanish_or_uid_change():
  from openpilot.selfdrive.controls.lib.nbox_oem_confirm import OemDeltaCorrector
  c = OemDeltaCorrector()
  assert c.apply({'present': False}, {'uid': 1, 'd_oem': 12.0, 'cycle_t': T0}, T0) == {'present': False}
  steps = [(20.0, 20.0, 1)] * 5 + [(24.0, 20.0, 1)] * 80
  c, _ = delta_run(steps)
  assert c.correction == -1.0
  assert c.apply({'present': False}, None, T0 + 10) == {'present': False}
  assert c.correction == 0.0 and c.anchor is None  # nothing carried onto the next lead
  # uid change: old anchor dropped, correction fades while the new one forms
  steps += [(24.0, 24.0, 2)] * 3
  c, _ = delta_run(steps)
  assert c.uid == 2 and c.anchor is None and -1.0 < c.correction < 0.0


def test_delta_reanchor_goes_through_zero_and_frame_gap_resets():
  steps = [(20.0, 20.0, 1)] * 5 + [(24.0, 20.0, 1)] * 260  # past the 10 s anchor life
  _, out = delta_run(steps)
  corr = [o['dRel'] - s[0] for o, s in zip(out, steps, strict=True)]
  assert all(abs(b - a) <= 2.0 * 0.05 + 1e-9 for a, b in itertools.pairwise(corr))
  assert min(abs(x) for x in corr[200:]) < 0.2  # it came back through ~zero, no 1 m step
  from openpilot.selfdrive.controls.lib.nbox_oem_confirm import OemDeltaCorrector
  c = OemDeltaCorrector()
  c.correction = -1.0
  c.apply(lead(), None, T0)
  out = c.apply(lead(), None, T0 + 5.0)  # long frame gap: reset, not a big fade step
  assert out['dRel'] == lead()['dRel']


def test_radard_delta_changes_distance_only():
  from openpilot.selfdrive.controls.lib.nbox_oem_confirm import OemDeltaCorrector
  from openpilot.selfdrive.controls.radard import RadarD
  f = Feeder()
  t = f.track()
  corrector = OemDeltaCorrector()
  corrector.correction = -0.5  # as if mid-fade; gate matched, anchor not yet formed
  rd = RadarD(nbox_confirmer=f.conf, nbox_corrector=corrector)
  rd.update(fake_sm(t + 0.1), radar_data())
  a = rd.radar_state.leadOne
  assert a.present and abs(a.dRel - 19.5) < 1e-5 and abs(a.vRel) < 1e-6 and abs(a.modelProb - 0.85) < 1e-6


def test_gate_boundaries_exact():
  for kw, ok in (({'age': 1.0}, True), ({'age': 0.999}, False), ({'v_raw': 51}, True),
                 ({'v_raw': 3399}, True), ({'v_raw': 50}, False), ({'v_raw': 3400}, False)):
    f = Feeder()
    t = f.track(**kw)
    assert f.conf.confirmed(lead(), 10.0, t + 0.1) is ok, kw
  f = Feeder()  # agreement edge at 20 m: 6 + 0.15*20 = 9 m. Note how wide this is.
  t = f.track(d_end=29.0)
  assert f.conf.confirmed(lead(d=20.0), 10.0, t + 0.1)
  f = Feeder()
  t = f.track(d_end=29.1)
  assert not f.conf.confirmed(lead(d=20.0), 10.0, t + 0.1)
  f = Feeder()
  f.track()
  t = f.conf.current[0]
  assert f.conf.confirmed(lead(), 10.0, t + 0.249) and not f.conf.confirmed(lead(), 10.0, t + 0.251)
  assert f.conf.confirmed(lead(), 10.0, t - 0.099) and not f.conf.confirmed(lead(), 10.0, t - 0.101)


def test_frozen_with_dithering_velocity_field_still_rejected():
  f = Feeder()
  t = None
  for i in range(20):
    t = f.cycle([obj(d=20.0, v_raw=1728 + (i % 2))])  # dist/az frozen, v dithers 1 LSB
  assert not f.conf.confirmed(lead(), 10.0, t + 0.1)


def test_delta_fuzz_invariants():
  import random
  from openpilot.selfdrive.controls.lib.nbox_oem_confirm import DELTA_CLAMP_M, DELTA_EXIT_RATE_MPS, OemDeltaCorrector
  rng = random.Random(20261217)
  for _ in range(200):
    c, t, prev, was_present = OemDeltaCorrector(), T0, 0.0, False
    for _i in range(120):
      dt = rng.choice((0.05, 0.05, 0.05, 0.1, 0.3))
      t += dt
      present = rng.random() > 0.1
      before = lead(d=rng.uniform(5, 70)) if present else {'present': False}
      m = None
      if present and rng.random() > 0.3:
        m = {'uid': rng.choice((1, 1, 1, 2, 3)), 'd_oem': rng.uniform(8, 60), 'cycle_t': t}
      out = c.apply(copy.deepcopy(before), m, t)
      if not present:
        assert out == before and c.correction == 0.0
      else:
        assert abs(c.correction) <= DELTA_CLAMP_M + 1e-9
        assert all(out[k] == before[k] for k in before if k != 'dRel')
        if was_present and dt <= 0.25:  # no step larger than the exit fade, ever
          assert abs(c.correction - prev) <= DELTA_EXIT_RATE_MPS * dt + 1e-9
      prev, was_present = c.correction, present


def test_gate_fuzz_only_prob_ever_changes():
  import random
  rng = random.Random(17)
  for _ in range(300):
    f = Feeder()
    objs = [obj(uid=rng.choice((0, 1, 2, 3)), d=rng.uniform(0, 90), az=rng.randint(600, 1450),
                v_raw=rng.randint(0, 3457), age=rng.uniform(0, 5), oid=rng.randint(1, 63), slot=k)
            for k in range(rng.randint(0, 4))]
    t = None
    for _i in range(20):
      t = f.cycle([copy.copy(o) for o in objs])
    before = lead(prob=rng.uniform(0, 1), d=rng.uniform(0, 90))
    out = f.conf.apply(copy.deepcopy(before), rng.uniform(0, 30), t + rng.uniform(-0.2, 0.4))
    assert all(out[k] == before[k] for k in before if k != 'modelProb')
    assert (out['modelProb'] > 0.9) == (before['modelProb'] > 0.9)
    assert (out['modelProb'] > 0.5) == (before['modelProb'] > 0.5)
