"""Traffic-light colour judge for signalobsd (phase 1: observation only).

Pure numpy, no other dependencies, so it can be unit tested and run
offline against recorded frames. (scipy is deliberately not used: it is
not part of this fork's on-device dependency set.)

Method (calibrated on Mo's drives, see SIGNAL-OBSERVE-BUILD.md):
- The driving model publishes no traffic-light state, so colour is judged
  from the road camera directly.
- Japanese LED signals flicker at ~100 Hz. A single frame can catch a lamp
  in a dim phase, and at dusk the rendered hue of a red lamp wobbles between
  red and yellow from frame to frame (measured on route 0000004c seg 62:
  the same red lamp voted red in 20 sampled frames and yellow in 10).
  Judging is therefore done by majority vote over a ~0.5 s window
  (10 frames at 20 Hz): the red phase of route 00000054 seg 38 voted red
  43/45 frames, its green phase 23/23, a red phase on route 0000004c
  seg 66 voted red in every sampled frame once the lamp was located.
- Per frame, lamp-like blobs (bright, saturated) are located without
  assuming a colour. Each blob votes for a colour from the median RGB
  shares of its pixels (shares are far more stable than raw channel
  ratios under exposure swings).
- Clutter is the main enemy, not hue: tail lights of queued cars and red
  signs are also bright red blobs. Signals live in the upper part of the
  image, so the search region stops at 47% of the frame height, and the
  tracked lamp must be roundish (a real lamp at these distances is a
  compact disc). Elongated streaks (merged tail lights, sign boards)
  never become the tracked lamp.
- Arrow lamps cannot be told from round lamps by colour. The
  'arrow-or-unknown' class is used when a second lamp of a different
  colour is lit beside the tracked one at housing spacing (the classic
  red + green-arrow layout), or when a stable glyph-like blob is the
  only observation (a lone lit arrow). It never overrides a strong
  colour verdict on shape evidence alone: sign fragments and gantry
  clutter produce non-roundish blobs at real intersections (measured on
  route 0000004c seg 62, where a red bank sign sits ~50 px from the
  signal), while the colour votes there were unanimously correct.
"""

import numpy as np

RED = 'red'
YELLOW = 'yellow'
GREEN = 'green'
ARROW_OR_UNKNOWN = 'arrow-or-unknown'
UNKNOWN = 'unknown'

# canonical processing width; larger frames are block-averaged down to this
TARGET_W = 512
# search region as fractions of the frame: signals live in the upper part,
# tail lights of a lead car sit lower and are excluded by the 0.47 cut
ROI_Y = (0.02, 0.47)
ROI_X = (0.04, 0.96)

MIN_FRAMES = 4          # voting frames needed for any verdict
MAJORITY = 0.55         # winning share of votes required for a colour verdict
CENTROID_MATCH_PX = 30  # at processing scale, for tracking one lamp across frames
HOUSING_DX = (6, 48)    # horizontal spacing of two lamps in one housing
HOUSING_DY = 14


def _prepare(rgb):
  """Downscale an RGB uint8 frame to roughly TARGET_W wide by block averaging.

  A 526 px wide qcamera frame is left untouched; a 1928 px wide road camera
  frame is averaged down by 4x, which also softens LED flicker a little.
  """
  h, w = rgb.shape[:2]
  k = max(1, int(round(w / TARGET_W)))
  if k == 1:
    return rgb.astype(np.float32)
  nh, nw = h // k, w // k
  cropped = rgb[:nh * k, :nw * k].astype(np.float32)
  return cropped.reshape(nh, k, nw, k, 3).mean(axis=(1, 3))


def _lamp_pixels(f):
  """Bright + saturated pixels: lamp candidates regardless of colour."""
  mx = f.max(axis=2)
  mn = f.min(axis=2)
  return (mx > 100) & ((mx - mn) > 50)


def _blob_colour_vote(blob_rgb):
  """Vote for one blob. blob_rgb is an (N, 3) float array of its pixels.

  Returns 'red'/'yellow'/'green' or None when the hue is ambiguous.
  Uses median per-pixel RGB shares, which are robust to the clipped core
  of a bright lamp.
  """
  s = blob_rgb.sum(axis=1, keepdims=True)
  shares = blob_rgb / np.maximum(s, 1.0)
  r, g, b = np.median(shares, axis=0)
  # Yellow is checked first: a saturated amber LED (e.g. shares
  # r .60 / g .40 / b .00) also satisfies the red inequalities, while a
  # true red never satisfies yellow's (its green share is far too low).
  # The |r-g| band is wide because real amber cores measured on route
  # 00000054 sat at |r-g| ~0.17.
  if r > b + 0.20 and g > b + 0.20 and abs(r - g) <= 0.22:
    return YELLOW
  if r > g + 0.12 and r > b + 0.15:
    return RED
  if g > r + 0.08 and g > b + 0.05:
    return GREEN
  return None


class _Blob:
  def __init__(self, cx, cy, area, fill, aspect, vote):
    self.cx, self.cy = cx, cy
    self.area = area
    self.fill = fill
    self.aspect = aspect
    self.vote = vote

  @property
  def roundish(self):
    return self.fill >= 0.42 and 0.4 <= self.aspect <= 2.5


def _label_components(mask):
  """Connected components (8-connectivity) of a boolean mask.

  Lamp-like pixels are sparse, so a union-find over the set pixels only
  is cheap. Returns a list of (ys, xs) index arrays, one per component.
  """
  ys, xs = np.nonzero(mask)
  if len(ys) == 0:
    return []
  index = {}
  for i in range(len(ys)):
    index[(int(ys[i]), int(xs[i]))] = i
  parent = list(range(len(ys)))

  def find(a):
    while parent[a] != a:
      parent[a] = parent[parent[a]]
      a = parent[a]
    return a

  for i in range(len(ys)):
    y, x = int(ys[i]), int(xs[i])
    for dy, dx in ((0, 1), (1, -1), (1, 0), (1, 1)):
      j = index.get((y + dy, x + dx))
      if j is not None:
        ra, rb = find(i), find(j)
        if ra != rb:
          parent[ra] = rb
  groups = {}
  for i in range(len(ys)):
    groups.setdefault(find(i), []).append(i)
  out = []
  for members in groups.values():
    m = np.array(members)
    out.append((ys[m], xs[m]))
  return out


def find_blobs(rgb):
  """Find lamp-like blobs in one frame. Returns a list of _Blob."""
  f = _prepare(rgb)
  h, w = f.shape[:2]
  y0, y1 = int(h * ROI_Y[0]), int(h * ROI_Y[1])
  x0, x1 = int(w * ROI_X[0]), int(w * ROI_X[1])
  roi = f[y0:y1, x0:x1]
  mask = _lamp_pixels(roi)
  blobs = []
  for ys, xs in _label_components(mask):
    area = len(ys)
    if area < 3 or area > 600:
      continue
    bh = ys.max() - ys.min() + 1
    bw = xs.max() - xs.min() + 1
    fill = area / float(bh * bw)
    aspect = bw / float(bh)
    vote = _blob_colour_vote(roi[ys, xs])
    blobs.append(_Blob(xs.mean() + x0, ys.mean() + y0, area, fill, aspect, vote))
  return blobs


def _candidate_score(b):
  """How signal-like a blob is, for choosing which lamp to track."""
  if b.vote is None:
    return -1.0
  score = min(b.area, 120)
  if b.roundish:
    score += 100.0
  return score


class SignalJudge:
  """Accumulates frames over one ~0.5 s window and votes on the colour.

  Usage: judge.add_frame(rgb) for each frame, then judge.result() ->
  (colour, confidence, n_votes). Confidence is the winning vote share;
  it is recorded with every observation so downstream learning can weight
  or discard shaky windows.
  """

  def __init__(self):
    self.reset()

  def reset(self):
    self.votes = {}
    self.n_votes = 0
    self.track = None        # (cx, cy) of the lamp being tracked
    self.arrow_track = None  # (cx, cy) of a stable non-roundish coloured blob
    self.arrow_frames = 0
    self.housing_frames = 0  # frames with two differently coloured lamps side by side

  def _near(self, b, pos):
    return abs(b.cx - pos[0]) <= CENTROID_MATCH_PX and abs(b.cy - pos[1]) <= CENTROID_MATCH_PX

  def add_frame(self, rgb):
    blobs = find_blobs(rgb)
    if not blobs:
      return
    scored = sorted(blobs, key=_candidate_score, reverse=True)

    # --- pick or follow the tracked lamp (roundish, colour-voting only)
    primary = None
    if self.track is not None:
      near = [b for b in scored if b.roundish and b.vote is not None and self._near(b, self.track)]
      if near:
        primary = near[0]
    if primary is None and self.track is None:
      for b in scored:
        if b.roundish and b.vote is not None:
          primary = b
          break
    if primary is not None:
      self.track = (primary.cx, primary.cy)
      self.votes[primary.vote] = self.votes.get(primary.vote, 0) + 1
      self.n_votes += 1

      # --- housing evidence: another roundish lamp of a different colour
      # lit beside the tracked one at housing spacing. Restricted to
      # pairs involving green: the real arrow layout is red lamp +
      # green arrow (or the reverse). Red+yellow pairs turned out to be
      # producible by sign fragments of slightly different hue (measured
      # on route 0000004c seg 62) and are not a standard arrow layout.
      for other in blobs:
        if other is primary or not other.roundish or other.vote is None or other.vote == primary.vote:
          continue
        if 'green' not in (primary.vote, other.vote):
          continue
        if abs(other.cy - primary.cy) <= HOUSING_DY and HOUSING_DX[0] <= abs(other.cx - primary.cx) <= HOUSING_DX[1]:
          self.housing_frames += 1
          break

    # --- arrow evidence: a coloured, non-roundish blob at a stable spot.
    # The shape must still be glyph-like (an arrow at these distances is
    # a compact glyph, aspect within ~0.25..4); thin streaks from sign
    # edges or gantry bars do not count. With a tracked lamp, only a
    # blob beside it in the same housing counts (a pedestrian signal or
    # a far cross-street lamp must not poison a clean colour verdict).
    # With no tracked lamp, a lone stable arrow glyph is itself the
    # observation.
    arrow_candidates = [b for b in blobs if b.vote is not None and not b.roundish and b.area >= 5
                        and b.fill >= 0.25 and 0.25 <= b.aspect <= 3.0]
    if self.track is not None:
      arrow_candidates = [b for b in arrow_candidates
                          if abs(b.cy - self.track[1]) <= HOUSING_DY + 2
                          and HOUSING_DX[0] <= abs(b.cx - self.track[0]) <= HOUSING_DX[1] + 24]
    if arrow_candidates:
      b = max(arrow_candidates, key=lambda b: b.area)
      if self.arrow_track is None or self._near(b, self.arrow_track):
        self.arrow_track = (b.cx, b.cy)
        self.arrow_frames += 1

  def result(self):
    # A strong colour verdict stands on its own. The only arrow evidence
    # allowed to override it is the two-colour housing (a lit lamp of a
    # second colour at housing spacing is specific to arrow layouts);
    # lone-glyph evidence is too easily produced by sign fragments and
    # gantry clutter to override unanimous colour votes, so it only
    # decides when there is no colour verdict of its own (the case of a
    # lone lit arrow with the main lamp dark). Known limitation, accepted
    # for phase 1: a red lamp with a non-roundish arrow glyph beside it
    # is recorded as red; the main-phase colour stays correct for cycle
    # learning, and the arrow nuance is deferred.
    if self.n_votes >= MIN_FRAMES:
      winner, count = max(self.votes.items(), key=lambda kv: kv[1])
      share = count / self.n_votes
      if share >= MAJORITY:
        if self.housing_frames >= 3:
          return ARROW_OR_UNKNOWN, share, self.n_votes
        return winner, share, self.n_votes
      return UNKNOWN, share, self.n_votes
    if self.housing_frames >= 3 or self.arrow_frames >= MIN_FRAMES:
      return ARROW_OR_UNKNOWN, 0.0, self.n_votes
    return UNKNOWN, 0.0, self.n_votes
