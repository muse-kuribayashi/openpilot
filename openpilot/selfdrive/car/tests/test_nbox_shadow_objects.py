import pathlib
from collections import namedtuple

import pytest

from openpilot.selfdrive.car import nbox_shadow_objects as sh

M = namedtuple('M', 'address dat src')
NS = 1_000_000_000
PERIOD = int(NS / 14.88)


def cycle(objects=((0, 7, 400, 1024, 1728),)):
  """objects: (slot, oem_id, dist_raw, az_raw, v_raw). Full 8x5 block."""
  f = {0x201: bytes(8)}
  for k in range(8):
    x = [bytearray(b'\xff' * 8) for _ in range(5)]
    for slot, oid, dist, az, v in objects:
      if slot == k:
        x = [bytearray(8) for _ in range(5)]
        x[0][1], x[0][6] = 116, 3
        x[0][2], x[0][3] = dist >> 4, (dist & 15) << 4
        x[0][4], x[0][5] = az >> 3, (az & 7) << 5
        x[1][2], x[1][3] = 500 >> 4, (500 & 15) << 4
        a, b = min(az + 70, 2047), max(az - 70, 0)
        x[3][0], x[3][1] = a >> 3, (a & 7) << 5
        x[3][2], x[3][3] = b >> 3, (b & 7) << 5
        x[3][6] = oid
        x[4][0], x[4][1] = v >> 4, (v & 15) << 4
    for a, d in zip(sh._object_addrs(k), x, strict=True):
      f[a] = bytes(d)
  return f


def feed(rec, frames, t_ns, bus=2):
  return rec.update([(t_ns, [M(a, d, bus) for a, d in frames.items()])])


def run(rec, cycles, start=0):
  """Feed cycles one period apart, then a closing header; return records."""
  out = []
  for i, c in enumerate(cycles):
    out += feed(rec, c, start + i * PERIOD)
  out += rec.update([(start + len(cycles) * PERIOD, [M(0x201, bytes(8), 2)])])
  return [sh.decode_payload(p) for p in out]


def test_decode_raw_and_provisional():
  o, = sh.decode_cycle(cycle(((2, 7, 400, 1184, 1888),)))
  assert (o.slot, o.oem_id, o.dist_raw, o.az_raw, o.v_raw) == (2, 7, 400, 1184, 1888)
  assert (o.inv_raw, o.bbox_a_raw, o.bbox_b_raw, o.f0b1, o.f0b6) == (500, 1254, 1114, 116, 3)
  assert o.d_m == 20.0 and o.v_mps_provisional == 1.0
  assert o.y_m_provisional == pytest.approx(20.0 * 0.08670277073708013)  # tan(160/1850), provisional
  assert sh.decode_cycle(cycle(())) == []
  assert sh.decode_cycle(cycle(((0, 7, 4095, 1024, 1728),))) == []  # sentinel
  z, = sh.decode_cycle(cycle(((0, 7, 0, 1024, 1728),)))  # zero distance: kept, flagged, not gated out
  assert z.flags & sh.F_DIST_ZERO and z.d_m == 0.0


def test_incomplete_and_stale_are_empty_never_held():
  f = cycle()
  del f[0x283]                                   # detail3 of slot 0 (the ID frame)
  assert sh.decode_cycle(f) is None
  f = cycle()
  f[0x280] = b'\x00' * 4
  assert sh.decode_cycle(f) is None
  assert sh.decode_cycle({}) is None

  rec = sh.ShadowRecorder()
  bad = cycle()
  del bad[0x2C8]
  recs = run(rec, [cycle(), bad, cycle()])
  assert [r['status'] for r in recs] == [sh.STATUS_OK, sh.STATUS_INCOMPLETE, sh.STATUS_OK]
  assert recs[1]['objects'] == []                # not the previous cycle repeated
  assert recs[2]['objects'][0]['track_uid'] == recs[0]['objects'][0]['track_uid']  # 2 periods < gap

  rec = sh.ShadowRecorder()
  feed(rec, cycle(), 0)
  out = rec.update([(5 * NS, [M(0x201, bytes(8), 2)])])
  stale, = [sh.decode_payload(p) for p in out]
  assert stale['status'] == sh.STATUS_STALE and stale['objects'] == []


def test_stable_id_across_slots_and_young_flag():
  rec = sh.ShadowRecorder()
  cycles = [cycle(((0, 7, 400, 1024, 1728), (1, 9, 800, 900, 1728))),
            cycle(((1, 7, 404, 1026, 1728), (0, 9, 796, 902, 1728))),   # slots swap
            cycle(((1, 7, 408, 1026, 1728),)),
            cycle(((1, 7, 412, 1026, 1728),))]
  recs = run(rec, cycles)
  uid = {r['cycle']: {o['oem_id']: o for o in r['objects']} for r in recs}
  assert len({uid[i][7]['track_uid'] for i in range(4)}) == 1
  assert uid[0][7]['track_uid'] != uid[0][9]['track_uid']
  assert uid[1][7]['flags'] & sh.F_SLOT_CHANGED
  assert [uid[i][7]['age_cycles'] for i in range(4)] == [1, 2, 3, 4]
  assert uid[2][7]['flags'] & sh.F_YOUNG and not uid[3][7]['flags'] & sh.F_YOUNG
  assert uid[3][7]['age_s'] == pytest.approx(3 * PERIOD / NS, abs=1e-6)


def test_id_reuse_split_on_gap_jump_and_azimuth():
  rec = sh.ShadowRecorder()
  first = run(rec, [cycle(((0, 7, 400, 1024, 1728),))])
  # same ID, similar place, but 2 s later: recycled until proven otherwise
  later = run(rec, [cycle(((0, 7, 410, 1024, 1728),))], start=2 * NS)
  assert later[-1]['objects'][0]['track_uid'] != first[0]['objects'][0]['track_uid']
  assert later[-1]['objects'][0]['flags'] & sh.F_SPLIT_GAP

  rec = sh.ShadowRecorder()
  recs = run(rec, [cycle(((0, 7, 400, 1024, 1728),)), cycle(((0, 7, 700, 1024, 1728),))])  # +15 m in one cycle
  assert recs[1]['objects'][0]['track_uid'] != recs[0]['objects'][0]['track_uid']
  assert recs[1]['objects'][0]['flags'] & sh.F_SPLIT_JUMP

  rec = sh.ShadowRecorder()
  recs = run(rec, [cycle(((0, 7, 400, 1024, 1728),)), cycle(((0, 7, 402, 1500, 1728),))])
  assert recs[1]['objects'][0]['flags'] & sh.F_SPLIT_JUMP

  # an oncoming car (~2 m/cycle) must stay one track
  rec = sh.ShadowRecorder()
  recs = run(rec, [cycle(((0, 7, 1200 - 40 * i, 700, 0),)) for i in range(6)])
  assert len({r['objects'][0]['track_uid'] for r in recs}) == 1


def test_flags_saturation_floor_far_duplicate_invalid():
  objs = sh.decode_cycle(cycle(((0, 1, 120, 1024, 0), (1, 2, 2100, 1024, 3457), (2, 3, 400, 1024, 1728))))
  assert objs[0].flags & sh.F_NEAR_FLOOR and objs[0].flags & sh.F_V_SAT_LOW
  assert objs[1].flags & sh.F_FAR and objs[1].flags & sh.F_V_SAT_HIGH
  assert objs[2].flags == 0

  rec = sh.ShadowRecorder()
  recs = run(rec, [cycle(((0, 7, 400, 1024, 1728), (1, 7, 800, 1024, 1728), (2, 0, 600, 1024, 1728), (3, 200, 500, 1024, 1728)))])
  by_slot = {o['slot']: o for o in recs[0]['objects']}
  assert by_slot[0]['track_uid'] == by_slot[1]['track_uid'] == 0
  assert by_slot[0]['flags'] & sh.F_DUPLICATE_ID and by_slot[1]['flags'] & sh.F_DUPLICATE_ID
  assert by_slot[2]['track_uid'] == 0 and by_slot[2]['flags'] & sh.F_ID_INVALID
  assert by_slot[3]['track_uid'] == 0 and by_slot[3]['flags'] & sh.F_ID_INVALID


def test_bus_time_and_multiple_cycles_per_drain():
  rec = sh.ShadowRecorder()
  assert feed(rec, cycle(), 0, bus=0) == [] and feed(rec, cycle(), PERIOD, bus=0) == []
  assert rec.cycle == 0                          # bus 0 never opens a cycle
  out = []
  out += feed(rec, cycle(), 0)
  out += feed(rec, cycle(), PERIOD)              # closes 0
  out += rec.update([(2 * PERIOD, [M(0x201, bytes(8), 2)]),
                     (3 * PERIOD, [M(0x201, bytes(8), 2)])])  # two headers, one drain
  recs = [sh.decode_payload(p) for p in out]
  assert [r['cycle'] for r in recs] == [0, 1, 2]
  assert recs[2]['status'] == sh.STATUS_INCOMPLETE and recs[2]['objects'] == []
  assert recs[0]['cycle_start_ns'] == 0 and recs[1]['cycle_start_ns'] == PERIOD


def test_payload_round_trip_and_rejects_foreign_data():
  rec = sh.ShadowRecorder()
  recs = run(rec, [cycle(((0, 7, 400, 1184, 1888),))])
  o = recs[0]['objects'][0]
  assert (o['dist_raw'], o['az_raw'], o['v_raw'], o['d_m']) == (400, 1184, 1888, 20.0)
  for bad in (b'', b'test', b'NBXS' + bytes(40), sh.encode_payload(0, 0, 0, []) + b'x'):
    with pytest.raises(ValueError):
      sh.decode_payload(bad)


def test_garbage_can_does_not_raise():
  rec = sh.ShadowRecorder()
  assert rec.update(None) == [] and rec.update([]) == []
  garbage = {0x201: b'\xff' * 8, **{a: bytes([i % 256] * 8) for i, a in enumerate(range(0x280, 0x2E0))}}
  recs = run(rec, [garbage, {0x201: b''}, cycle(((0, 63, 3999, 2047, 4079),))])
  assert len(recs) == 3                          # bounded fields: records, no exception
  assert recs[2]['objects'][0]['flags'] & sh.F_FAR


def test_no_path_to_control():
  # The recorder imports nothing from openpilot/opendbc and its only output
  # is bytes; no production code outside card.py names the reserved field
  # or this module beyond the default-OFF stage-1 confirmer in radard.
  # (Generic readers remain: loggerd logs every should_log service, and
  # a user-started webrtc bridge can request any service by name.)
  root = pathlib.Path(sh.__file__).parents[2]    # openpilot/
  src = pathlib.Path(sh.__file__).read_text()
  assert 'import openpilot' not in src and 'from openpilot' not in src and 'opendbc' not in src.split('"""')[2]
  allowed = {'nbox_shadow_objects.py', 'card.py', 'services.py', 'radard.py', 'nbox_oem_confirm.py'}  # stage 1, default OFF
  offenders = []
  for base in (root / 'selfdrive', root / 'system', root / 'cereal'):
    for p in base.rglob('*.py'):
      if p.name in allowed or 'tests' in p.parts:
        continue
      text = p.read_text(errors='ignore')
      if 'customReservedRawData0' in text or 'nbox_shadow' in text:
        offenders.append(str(p))
  assert offenders == []
  # the reserved field is logged (rlog) with no decimation, by existing schema
  from openpilot.cereal.services import SERVICE_LIST
  svc = SERVICE_LIST['customReservedRawData0']
  assert svc.should_log and svc.decimation is None and svc.frequency == 0.
