"""N-BOX stock-camera objects, STAGE 1: lead confirmation only.

Default OFF (NBOX_OEM_LEAD_CONFIRM_ENABLED in nbox_shadow_objects). This is
the smallest step that puts the OEM camera object stream in the radard path
without letting it move the car. Design record: control-track-20261217/
IMPLEMENTATION.md (off-car). Facts it is built on (2026-12-17, two drives,
NO ground-truth labels): azimuth 1850 LSB/rad representative (1750-1900),
OEM distance changes ~10%/~18% smaller than the model, the two ego-speed
systems disagree ~6%, the OEM reference point b is undecided, gate E below
covered 68.8/72.7% of model-lead cycles with 96.0/95.3% 2 s persistence,
and the holes are real (stopped cars partly, saturation, young close
cut-ins, the ~6 m floor).

Invariants, by construction and unit test - later stages must keep them:
  * An OEM object alone NEVER creates a lead and NEVER strengthens braking.
    Confirmation is only considered for a lead the unmodified model path
    already produced this frame (present, vision-only, filtered prob > 0.5).
  * No OEM distance/velocity value enters the lead. dRel/yRel/vRel/vLead/
    vLeadK/aLeadK/aLeadTau/present/radar/radarTrackId are returned
    bit-identical; the only field that may change is modelProb.
  * modelProb is raised at most to CONFIRMED_PROB_FLOOR (0.85), and only
    when it was already in (0.5, 0.9]. Downstream that changes nothing:
    long_mpc.process_lead branches on model_prob > 0.5 (already true) and
    the FCW crash counter on leadOne.modelProb > 0.9 (still false; a prob
    already > 0.9 is left untouched). No other production code reads
    modelProb. So stage 1 has ZERO control and warning delta - its value is
    proving the card -> reserved field -> radard -> gate path on the car and
    logging agreement, before any stage that can move a number.
  * No dropout hold. Extending `present` past the model's own asymmetric
    prob filter would put an obstacle in the MPC where the model-only code
    has a fake fast lead, i.e. it could strengthen braking, using current
    model lead values whose prob just collapsed (unvalidated) or stale
    cached ones (worse). Freeze/occlusion behaviour of the OEM tracker is
    also unproven. The 2026-12-17 off-car replay (REPLAY.md) then measured
    it: of 182/92 model-lead dropouts only 4/1 had a unique match the cycle
    before, a 0.5 s hold adds +0.79/+0.47 s of lead time (0.04/0.03%), and
    4 of the 5 held cases jump >4 m on return. Dropout hold is not a stage
    to sell; it is dropped, not deferred as a plan.
  * Fail closed to model-only: stale, incomplete, ambiguous, frozen,
    saturated, young, off-centre, out-of-range, oncoming-like, broken
    payload, card restart, or any exception (handled in radard, which then
    disables this for the session) all mean "no confirmation", immediately,
    with no state carried into the lead.

Gate = the analysed shadow gate E (stationary-inclusive + loose model
agreement), causal, plus control-path guards (model range, uniqueness,
freshness, freeze). It is a SUBSET gate by design: it rejects everything
under 8 m, young cut-ins and saturated objects, so absence of confirmation
means nothing about whether a car is there.
"""
import math
from statistics import median

from openpilot.selfdrive.car.nbox_shadow_objects import AZ_CENTER, AZ_LSB_PER_RAD_PROV, STATUS_OK, decode_payload

CONFIRMED_PROB_FLOOR = 0.85   # < 0.9 on purpose: must not arm the FCW counter
PROB_TOUCH_MAX = 0.9          # a prob already above this is never touched

# Gate E (2026-12-17 analysis), unchanged numbers
MIN_AGE_S = 1.0               # OEM tracklet age
MAX_ABS_Y_M = 1.5             # |y| at 1850 LSB/rad on the OEM distance
MIN_D_M, MAX_D_M = 8.0, 60.0  # OEM distance; under 8 m is the ~6 m floor's country
V_RAW_LO, V_RAW_HI = 50, 3400  # relative-velocity field unsaturated (exclusive)
MIN_V_OBJ = -1.5              # past-1s distance slope + vEgo; rejects oncoming-like
AGREE_C_M, AGREE_K = 6.0, 0.15  # |d_oem - d_model| <= 6 m + 15% of d_model

# Control-path guards on top of gate E
MAX_CYCLE_AGE_S = 0.25        # model time - OEM cycle start. A cycle is published when the
MIN_CYCLE_AGE_S = -0.10       # next header arrives (~67 ms), radard runs at 20 Hz; the
                              # on-device distribution is unmeasured - measure before
                              # trusting these bounds for anything that moves a number.
SLOPE_WINDOW_S = 1.0
MIN_SLOPE_SPAN_S = 0.3
FROZEN_CYCLES = 4             # identical dist/az raw this many cycles while moving (the replay's
                              # 1.0 s all-fields version fired 0 times; this is stricter and
                              # its real-log false-reject rate is unmeasured)
FROZEN_MIN_V_EGO = 2.0        # ...is treated as a frozen tracker, not a perfect follow
HISTORY_GAP_S = 0.6           # a uid silent longer than this starts over (restart safety)
HISTORY_KEEP_S = 2.0


class OemLeadConfirmer:
  """Consumes customReservedRawData0 payloads; confirms at most one lead.

  State is only per-tracklet distance history for the causal slope. Nothing
  here can create, delete or revalue a lead."""

  def __init__(self):
    self.history: dict[int, list[tuple[float, float, tuple[int, int, int]]]] = {}
    self.current: tuple[float, list[dict]] | None = None  # (cycle start s, objects)
    self.last_cycle: int | None = None
    self.last_start_ns: int | None = None

  def _clear(self):
    self.history.clear()
    self.current = None

  def update_payload(self, data: bytes) -> bool:
    """One reserved-field payload. Returns True if it became the current
    cycle. Anything broken or out of order clears the current cycle."""
    try:
      rec = decode_payload(bytes(data))
    except Exception:
      self.current = None
      return False
    cycle, start_ns = rec['cycle'], rec['cycle_start_ns']
    if self.last_start_ns is not None:
      if start_ns == self.last_start_ns and cycle == self.last_cycle:
        return self.current is not None  # same cycle redelivered: keep, do not re-add history
      if start_ns <= self.last_start_ns or (self.last_cycle is not None and cycle <= self.last_cycle):
        self._clear()  # time went backwards or card restarted (uids are reissued)
    self.last_cycle, self.last_start_ns = cycle, start_ns
    if rec['status'] != STATUS_OK:
      self.current = None  # incomplete/stale cycle: no confirmation, never hold the last one
      return False
    t = start_ns / 1e9
    for o in rec['objects']:
      uid = o['track_uid']
      if not uid:
        continue
      h = self.history.get(uid, [])
      if h and t - h[-1][0] > HISTORY_GAP_S:
        h = []
      h.append((t, float(o['d_m']), (o['dist_raw'], o['az_raw'], o['v_raw'])))
      self.history[uid] = [e for e in h if t - e[0] <= HISTORY_KEEP_S]
    self.history = {u: h for u, h in self.history.items() if h and t - h[-1][0] <= HISTORY_KEEP_S}
    self.current = (t, rec['objects'])
    return True

  def _slope(self, uid: int, t: float) -> float | None:
    """Past-1s endpoint slope, same shape as the analysis: median of the
    last 3 distances minus median of the first 3, over the span."""
    h = [e for e in self.history.get(uid, []) if t - SLOPE_WINDOW_S <= e[0] <= t]
    if len(h) < 2 or h[-1][0] - h[0][0] < MIN_SLOPE_SPAN_S:
      return None
    return (median(e[1] for e in h[-3:]) - median(e[1] for e in h[:3])) / (h[-1][0] - h[0][0])

  def _frozen(self, uid: int, v_ego: float) -> bool:
    h = self.history.get(uid, [])
    return v_ego > FROZEN_MIN_V_EGO and len(h) >= FROZEN_CYCLES and len({e[2][:2] for e in h[-FROZEN_CYCLES:]}) == 1  # dist+az only

  def match(self, lead: dict, v_ego: float, model_t: float) -> dict | None:
    """The one gate-E object agreeing with this model lead, or None."""
    if self.current is None or not lead.get('present') or lead.get('radar'):
      return None
    prob, d_model = lead.get('modelProb', 0.0), lead.get('dRel', float('nan'))
    if not (math.isfinite(prob) and math.isfinite(d_model) and math.isfinite(v_ego)):
      return None
    if prob <= 0.5 or not MIN_D_M <= d_model <= MAX_D_M:
      return None
    t, objects = self.current
    if not MIN_CYCLE_AGE_S <= model_t - t <= MAX_CYCLE_AGE_S:
      return None
    candidates = []
    for o in objects:
      uid, d = o['track_uid'], float(o['d_m'])
      if not uid or not math.isfinite(d) or o['age_s'] < MIN_AGE_S:
        continue
      if not MIN_D_M <= d <= MAX_D_M or not V_RAW_LO < o['v_raw'] < V_RAW_HI:
        continue
      if abs(d * math.tan((o['az_raw'] - AZ_CENTER) / AZ_LSB_PER_RAD_PROV)) >= MAX_ABS_Y_M:
        continue
      if abs(d - d_model) > AGREE_C_M + AGREE_K * d_model:
        continue
      slope = self._slope(uid, t)
      if slope is None or not math.isfinite(slope) or v_ego + slope <= MIN_V_OBJ:
        continue
      if self._frozen(uid, v_ego):
        continue
      candidates.append({'uid': uid, 'd_oem': d, 'cycle_t': t})
    return candidates[0] if len(candidates) == 1 else None  # ambiguity is not confirmation

  def confirmed(self, lead: dict, v_ego: float, model_t: float) -> bool:
    return self.match(lead, v_ego, model_t) is not None

  def apply(self, lead: dict, v_ego: float, model_t: float, match: dict | None = None) -> dict:
    """The lead dict, with modelProb possibly floored. Every other field,
    and the dict itself when unconfirmed, is exactly what radard built.
    A match computed by the caller may be passed in to avoid recomputing."""
    if match is None and not self.confirmed(lead, v_ego, model_t):
      return lead
    prob = lead['modelProb']
    if prob > PROB_TOUCH_MAX or prob >= CONFIRMED_PROB_FLOOR:
      return lead
    return {**lead, 'modelProb': CONFIRMED_PROB_FLOOR}


# --- Stage 2b: delta-only distance correction (separate switch, default OFF) ---
#
# Why delta only: the replay killed the alternatives. Absolute blending (2a)
# carries the undecided reference point b straight into the lead - near range
# it lengthens the gap (correction median +0.58/+0.26 m at 8-15 m, i.e. weaker
# braking), far range it sits on the clamp (72.5% at 40-60 m on the return).
# Velocity correction is NOT here: +/-0.5 m/s moves the real MPC command 3-5x
# more than +/-1.0 m (worst 0.30 vs 0.15 m/s^2, 0.40 combined), and the OEM
# 1 s slope is ~0.5 s late. If it ever comes, it is its own stage.
#
# What the replay measured was the RAW version: anchor = one cycle of raw
# model distance, no rate limit, hard exit. Clamp 25.3/21.1%, exit step p95
# 1.0 m, 10 s re-anchor step p95 1.0 m, fused 1-cycle jumps smaller than
# model-only (p95 2.60/1.43 vs 3.02/1.70 m) - less jitter, NOT proven closer
# to truth, there are no labels. This class is the improvement the replay
# asked for and it is UNMEASURED on real logs: median anchor, median current,
# correction rate limit, exit fade, re-anchor through zero. Replay it before
# any car decision. Note the trade: fused segments lasted a median
# 0.39/0.81 s, so a 5-cycle anchor means many short segments never correct
# at all. That is the safe side of the trade, and it caps the benefit.
DELTA_GAIN = 0.25             # same as the replayed 2b
DELTA_CLAMP_M = 1.0           # |correction| never exceeds this
DELTA_ANCHOR_CYCLES = 5       # OEM cycles of continuous match before correcting
DELTA_CURRENT_CYCLES = 3      # median window for the current distances
DELTA_RATE_MPS = 0.5          # correction may move at most this fast while matched
DELTA_EXIT_RATE_MPS = 2.0     # ...and fades to zero at most this fast (1 m in 0.5 s)
DELTA_REANCHOR_S = 10.0       # anchor lifetime; re-anchoring goes through zero
DELTA_MAX_DT_S = 0.25         # a longer frame gap is a reset, not a big step


class OemDeltaCorrector:
  """clip(0.25*((d_oem-d_oem0)-(d_model-d_model0)), +/-1.0 m) on dRel only.

  Only ever applied to a lead the model already produced and the gate
  matched; an OEM object alone creates nothing, and a vanished lead resets
  immediately (no correction is carried onto the next lead). vRel/vLead/
  aLeadK/probability are untouched. While the model lead stays present but
  the gate is lost, the correction fades out instead of stepping - so for
  at most 0.5 s a bounded (<=1.0 m) correction can outlive the match."""

  def __init__(self):
    self.correction = 0.0
    self.uid = None
    self.anchor = None        # (d_model0, d_oem0)
    self.anchor_t = None
    self.samples: list[tuple[float, float]] = []  # (d_model, d_oem), one per OEM cycle
    self.last_cycle_t = None
    self.last_t = None

  def _reset(self, keep_correction=False):
    self.uid = self.anchor = self.anchor_t = self.last_cycle_t = None
    self.samples = []
    if not keep_correction:
      self.correction = 0.0

  def _move_toward(self, target: float, rate: float, dt: float):
    step = max(-rate * dt, min(rate * dt, target - self.correction))
    self.correction = max(-DELTA_CLAMP_M, min(DELTA_CLAMP_M, self.correction + step))

  def apply(self, lead: dict, match: dict | None, model_t: float) -> dict:
    if not lead.get('present') or lead.get('radar') or not math.isfinite(lead.get('dRel', float('nan'))):
      self._reset()
      self.last_t = model_t
      return lead
    dt = 0.0 if self.last_t is None else model_t - self.last_t
    self.last_t = model_t
    if dt < 0 or dt > DELTA_MAX_DT_S:
      self._reset()
      dt = 0.0

    if match is None:
      self._reset(keep_correction=True)  # anchor is gone; only the fade remains
      self._move_toward(0.0, DELTA_EXIT_RATE_MPS, dt)
    else:
      if match['uid'] != self.uid:
        self._reset(keep_correction=True)
        self.uid = match['uid']
      if match['cycle_t'] != self.last_cycle_t:  # radard is faster than the OEM cycle
        self.last_cycle_t = match['cycle_t']
        self.samples.append((float(lead['dRel']), float(match['d_oem'])))
        if self.anchor is None and len(self.samples) >= DELTA_ANCHOR_CYCLES:
          self.anchor = (median(e[0] for e in self.samples), median(e[1] for e in self.samples))
          self.anchor_t = model_t
        self.samples = self.samples[-max(DELTA_ANCHOR_CYCLES, DELTA_CURRENT_CYCLES):]
      if self.anchor is not None and self.anchor_t is not None and model_t - self.anchor_t > DELTA_REANCHOR_S:
        self._reset(keep_correction=True)  # re-anchor from scratch, correction fades meanwhile
        self.uid = match['uid']
      if self.anchor is None:
        self._move_toward(0.0, DELTA_EXIT_RATE_MPS, dt)
      else:
        cur = self.samples[-DELTA_CURRENT_CYCLES:]
        d_model, d_oem = median(e[0] for e in cur), median(e[1] for e in cur)
        target = DELTA_GAIN * ((d_oem - self.anchor[1]) - (d_model - self.anchor[0]))
        self._move_toward(max(-DELTA_CLAMP_M, min(DELTA_CLAMP_M, target)), DELTA_RATE_MPS, dt)

    if self.correction == 0.0:
      return lead
    return {**lead, 'dRel': lead['dRel'] + self.correction}
