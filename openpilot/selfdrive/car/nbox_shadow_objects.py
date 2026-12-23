"""N-BOX stock-camera object stream: SHADOW / recording only.

This is NOT radar. 0x201/0x280-series arrive on the ACC-CAN camera side
(bus 2) at ~14.88 Hz as 8 objects x 5 frames; a radar-only object stream
has not been confirmed in logs. Decoded 2026-12-16, track ID found
2026-12-17 (detail frame 3 byte 6, 1..63: never duplicated among valid
objects in 24,108 + 17,553 multi-object cycles, and a change of value in
a slot coincides with a ~9 m median distance jump vs 0.15-0.20 m when it
stays). IDs are recycled after a gap, so identity is only claimed within
a time-contiguous, jump-free tracklet; see ShadowTracker.

Scales: distance raw*0.05 m is high confidence. Azimuth (centre 1024,
1850 LSB/rad, the 2026-12-17 IMU-yaw representative of 1750-1900) and
relative velocity (zero 1728, 160 LSB/(m/s)) are PROVISIONAL - the
azimuth range is still ~5% wide, the velocity scale a few
percent, and the velocity field saturates near +-10.8 m/s and lags the
distance slope by ~0.40 s. Raw values are therefore always recorded
beside the provisional conversions, and raw CAN stays in the rlog.

Structural isolation (the point of this module):
  * Output goes ONLY to customReservedRawData0, a fork-reserved Data
    field already in log.capnp/services.py (should_log, no decimation,
    so rlog only). No schema or service change.
  * Nothing here touches radarTracks/radarState. The one optional reader
    is controls/lib/nbox_oem_confirm.py (stage-1 lead confirmation,
    default OFF below; when off card does not even record and radard does
    not subscribe). Planning, controls and the UI still have no path to
    this data (unit-tested). The only generic readers are loggerd, which
    logs every should_log service, and a user-started webrtc bridge,
    which can request any service by name - can included.
  * No selection gate is applied before recording: every valid object is
    kept, short-lived and saturated included, and quality is flags only.
    A gate would hide exactly the stopped / saturated / cut-in cases a
    shadow record exists to measure. (Empty slots are not objects; the
    full raw block remains in the rlog can stream either way.)
  * card.py calls this after controls, inside a guard that disables the
    recorder on any exception. A shadow bug must never reach card.
Do not wire OEM distance/velocity VALUES to control: the OEM-vs-model
distance bias truth side and the OEM reference point are still undecided.
Stage 1 (nbox_oem_confirm) uses agreement only, never the values, and is
default OFF.

Payload v1 (little endian), decoded by decode_payload() below:
  header  '<4sBBBBQq'  magic b'NBXS', version, status, n_objects,
                        reserved, cycle, cycle_start_ns (CAN logMonoTime)
  object  '<IBBH I HHHHHH BB ffff' per object (see _OBJ)
An incomplete or stale cycle is recorded as an empty record with its
status - the last good cycle is never held or repeated.
"""
import math
import struct
from dataclasses import dataclass, field

HEADER = 0x201
CAMERA_BUS = 2
MAX_CYCLE_AGE_S = 0.20          # ~3 cycles at 14.88 Hz; older => stale/empty
MAX_TRACK_GAP_S = 0.5           # fusion study tracklet gap; longer => ID may be recycled
DIST_M_PER_LSB = 0.05           # high confidence
AZ_CENTER, AZ_LSB_PER_RAD_PROV = 1024, 1850.0   # provisional: 2026-12-17 IMU-yaw representative, range 1750-1900
# Stage-1 OEM lead confirmation (controls/lib/nbox_oem_confirm.py). Default
# OFF: card records nothing, radard adds no subscription, behaviour is the
# pre-existing model-only code. Flipping this is a deliberate, reviewed
# change - it is not a user toggle and nothing reads it from Params.
NBOX_OEM_LEAD_CONFIRM_ENABLED = True
# Stage 2b delta-only distance correction (same module, separate switch).
# Also default OFF, and NOT validated: the 2026-12-17 replay measured the
# raw-anchor version (clamp 25.3/21.1%, exit step p95 1.0 m); this smoothed/
# rate-limited/faded version still has to be replayed before any car decision.
NBOX_OEM_DELTA_ENABLED = False
V_ZERO, V_LSB_PER_MPS_PROV = 1728, 160.0         # provisional, a few % (fits ~150-169)
NEAR_FLOOR_M = 6.5              # objects stop at ~5.75-6.0 m; below this is the floor, not range
FAR_M = 100.0
YOUNG_CYCLES = 3                # <=3 cycles so far: not yet persistent (15.9-21.0% end this short)
V_SAT_LOW_RAW, V_SAT_HIGH_RAW = 50, 3400   # analysis unsaturated gate; observed raw range 0..3457

STATUS_OK, STATUS_INCOMPLETE, STATUS_STALE = 0, 1, 2

# object flags
F_YOUNG = 1 << 0           # age <= YOUNG_CYCLES (short-lived candidate; true length known offline)
F_V_SAT_LOW = 1 << 1
F_V_SAT_HIGH = 1 << 2
F_NEAR_FLOOR = 1 << 3
F_FAR = 1 << 4
F_DUPLICATE_ID = 1 << 5    # same OEM ID twice in one cycle: recorded untracked (uid 0)
F_ID_INVALID = 1 << 6      # detail3 b6 outside 1..63: recorded untracked (uid 0)
F_SPLIT_JUMP = 1 << 7      # new uid: distance/azimuth jump under a reused ID
F_SPLIT_GAP = 1 << 8       # new uid: ID seen before, but after MAX_TRACK_GAP_S (or time went backwards)
F_SLOT_CHANGED = 1 << 9
F_DIST_ZERO = 1 << 10      # dist_raw 0 in an otherwise valid slot: kept, flagged

_MAGIC, _VERSION = b'NBXS', 1
_HDR = struct.Struct('<4sBBBBQq')
# uid, oem_id, slot, flags, age_cycles, dist_raw, az_raw, v_raw, inv_raw,
# bbox_a_raw, bbox_b_raw, f0b1, f0b6, f0_counter, f4_counter, d_m, y_m_prov, v_mps_prov, age_s
_OBJ = struct.Struct('<IBBHIHHHHHHBBBBffff')


@dataclass
class ShadowObject:
  slot: int
  oem_id: int               # detail3 b6 as seen (may be invalid; see flags)
  dist_raw: int
  az_raw: int
  v_raw: int
  inv_raw: int              # detail1: inverse-distance-like, physical name unproven
  bbox_a_raw: int           # detail3 lateral edges, same LSB as azimuth
  bbox_b_raw: int
  f0b1: int                 # detail0 b1: apparent-width group, NOT a proven class
  f0b6: int                 # detail0 b6: meaning unproven
  f0_counter: int           # detail0 b3 low nibble, alive-counter-like (freeze check)
  f4_counter: int           # 5th frame b1 low nibble, counter-like
  d_m: float
  y_m_provisional: float
  v_mps_provisional: float
  track_uid: int = 0        # 0 = untracked; else unique per tracklet in this card session
  age_cycles: int = 0
  age_s: float = 0.0
  flags: int = 0


def _detail0(k):
  return (0x280 + 4 * k) if k < 4 else (0x2D0 + 4 * (k - 4))


def _object_addrs(k):
  return [_detail0(k) + p for p in range(4)] + [0x2C8 + k]


def decode_cycle(frames):
  """frames: {addr: 8 bytes}. Returns list[ShadowObject], or None if the
  cycle is structurally incomplete (caller records it empty, never holds
  the previous cycle). All 8x5 frames must be present and 8 bytes: in the
  2026-12-17 samples frame presence was 0.99997, so this costs ~nothing
  and keeps a half-updated object block out of the record."""
  if HEADER not in frames:
    return None
  for k in range(8):
    for a in _object_addrs(k):
      if a not in frames or len(frames[a]) != 8:
        return None
  out = []
  for k in range(8):
    x = [frames[a] for a in _object_addrs(k)]
    dist_raw = (x[0][2] << 4) | (x[0][3] >> 4)
    if dist_raw >= 4000 or x[4][0] == 0xFF:
      continue              # empty slot (both halves must agree)
    az_raw = (x[0][4] << 3) | (x[0][5] >> 5)
    v_raw = (x[4][0] << 4) | (x[4][1] >> 4)
    d = dist_raw * DIST_M_PER_LSB  # <200 m by the dist_raw<4000 validity rule
    o = ShadowObject(
      slot=k, oem_id=x[3][6], dist_raw=dist_raw, az_raw=az_raw, v_raw=v_raw,
      inv_raw=(x[1][2] << 4) | (x[1][3] >> 4),
      bbox_a_raw=(x[3][0] << 3) | (x[3][1] >> 5),
      bbox_b_raw=(x[3][2] << 3) | (x[3][3] >> 5),
      f0b1=x[0][1], f0b6=x[0][6], f0_counter=x[0][3] & 0x0F, f4_counter=x[4][1] & 0x0F, d_m=d,
      y_m_provisional=d * math.tan((az_raw - AZ_CENTER) / AZ_LSB_PER_RAD_PROV),
      v_mps_provisional=(v_raw - V_ZERO) / V_LSB_PER_MPS_PROV)
    if v_raw <= V_SAT_LOW_RAW:
      o.flags |= F_V_SAT_LOW
    if v_raw >= V_SAT_HIGH_RAW:
      o.flags |= F_V_SAT_HIGH
    if d <= NEAR_FLOOR_M:
      o.flags |= F_NEAR_FLOOR
    if d > FAR_M:
      o.flags |= F_FAR
    if dist_raw == 0:
      o.flags |= F_DIST_ZERO
    out.append(o)
  return out


@dataclass
class _Track:
  uid: int
  first_t: float
  last_t: float
  last_d: float
  last_az: int
  last_slot: int
  age_cycles: int = 1


class ShadowTracker:
  """OEM ID + time continuity. A reused ID starts a new uid when the gap
  exceeds MAX_TRACK_GAP_S or the object jumps implausibly (distance
  3.0 + 25*dt m, azimuth 300 LSB - the fusion study's episode limits; an
  oncoming car legitimately moves ~2 m/cycle and stays one track).
  A reuse after a short gap at a similar place is undetectable from this
  stream and is not claimed to be caught."""

  def __init__(self):
    self.tracks: dict[int, _Track] = {}   # oem_id -> track (<=63 entries)
    self.next_uid = 1

  def update(self, objects, t):
    counts: dict[int, int] = {}
    for o in objects:
      counts[o.oem_id] = counts.get(o.oem_id, 0) + 1
    for o in objects:
      if not 1 <= o.oem_id <= 63:
        o.flags |= F_ID_INVALID | F_YOUNG
        continue
      if counts[o.oem_id] > 1:
        o.flags |= F_DUPLICATE_ID | F_YOUNG
        self.tracks.pop(o.oem_id, None)   # identity ambiguous: do not resume it later
        continue
      tr = self.tracks.get(o.oem_id)
      split = 0
      if tr is not None:
        dt = t - tr.last_t
        if dt <= 0 or dt > MAX_TRACK_GAP_S:
          split = F_SPLIT_GAP
        elif abs(o.d_m - tr.last_d) > 3.0 + 25.0 * dt or abs(o.az_raw - tr.last_az) > 300:
          split = F_SPLIT_JUMP
      if tr is None or split:
        tr = _Track(self.next_uid, t, t, o.d_m, o.az_raw, o.slot)
        self.next_uid += 1
        self.tracks[o.oem_id] = tr
        o.flags |= split
      else:
        if o.slot != tr.last_slot:
          o.flags |= F_SLOT_CHANGED
        tr.age_cycles += 1
        tr.last_t, tr.last_d, tr.last_az, tr.last_slot = t, o.d_m, o.az_raw, o.slot
      o.track_uid, o.age_cycles, o.age_s = tr.uid, tr.age_cycles, t - tr.first_t
      if o.age_cycles <= YOUNG_CYCLES:
        o.flags |= F_YOUNG
    return objects


@dataclass
class ShadowRecorder:
  """Groups bus-2 frames by 0x201 header, tracks, and returns payloads.
  Input is card's can_list: [(nanos, [CanData(address, dat, src)]), ...],
  so cycle times are CAN logMonoTime (replay-consistent), not wall time."""
  frames: dict = field(default_factory=dict)
  started_ns: int | None = None
  cycle: int = 0
  tracker: ShadowTracker = field(default_factory=ShadowTracker)

  def _finish(self, now_ns):
    started = self.started_ns if self.started_ns is not None else now_ns
    if (now_ns - started) / 1e9 > MAX_CYCLE_AGE_S or now_ns < started:
      status, objects = STATUS_STALE, []
    else:
      objects = decode_cycle(self.frames)
      if objects is None:
        status, objects = STATUS_INCOMPLETE, []
      else:
        status = STATUS_OK
        self.tracker.update(objects, started / 1e9)
    payload = encode_payload(self.cycle, started, status, objects)
    self.cycle += 1
    return payload

  def update(self, can_list):
    # can_capnp_to_list yields plain (address, data, src) tuples, not
    # CanData objects (Neon round-3: the .src attribute access raised
    # AttributeError every cycle and polluted the log). Accept both.
    out = []
    for nanos, msgs in can_list or []:
      for m in msgs:
        if isinstance(m, tuple):
          address, dat, src = m[0], m[1], m[2]
        else:
          address, dat, src = m.address, m.dat, m.src
        if src != CAMERA_BUS:
          continue
        if address == HEADER:
          if self.frames:
            out.append(self._finish(nanos))
          self.frames, self.started_ns = {HEADER: bytes(dat)}, nanos
        elif self.frames and (0x280 <= address <= 0x2DF):
          self.frames[address] = bytes(dat)
    return out


def encode_payload(cycle, cycle_start_ns, status, objects):
  parts = [_HDR.pack(_MAGIC, _VERSION, status, len(objects), 0, cycle, cycle_start_ns)]
  for o in objects:
    parts.append(_OBJ.pack(o.track_uid, o.oem_id & 0xFF, o.slot, o.flags, o.age_cycles,
                           o.dist_raw, o.az_raw, o.v_raw, o.inv_raw, o.bbox_a_raw, o.bbox_b_raw,
                           o.f0b1, o.f0b6, o.f0_counter, o.f4_counter, o.d_m, o.y_m_provisional, o.v_mps_provisional, o.age_s))
  return b''.join(parts)


_OBJ_FIELDS = ('track_uid', 'oem_id', 'slot', 'flags', 'age_cycles', 'dist_raw', 'az_raw', 'v_raw',
               'inv_raw', 'bbox_a_raw', 'bbox_b_raw', 'f0b1', 'f0b6', 'f0_counter', 'f4_counter', 'd_m', 'y_m_provisional',
               'v_mps_provisional', 'age_s')


def decode_payload(data):
  """Offline reader for one customReservedRawData0 payload. Raises
  ValueError on anything that is not a v1 shadow record, so other uses of
  the reserved field can never be silently misread as objects."""
  if len(data) < _HDR.size:
    raise ValueError('short shadow payload')
  magic, version, status, n, _reserved, cycle, started_ns = _HDR.unpack_from(data)
  if magic != _MAGIC or version != _VERSION:
    raise ValueError(f'not a shadow v{_VERSION} payload: {magic!r} v{version}')
  if len(data) != _HDR.size + n * _OBJ.size:
    raise ValueError('shadow payload length does not match object count')
  return {'cycle': cycle, 'cycle_start_ns': started_ns, 'status': status,
          'objects': [dict(zip(_OBJ_FIELDS, _OBJ.unpack_from(data, _HDR.size + i * _OBJ.size), strict=True))
                      for i in range(n)]}
