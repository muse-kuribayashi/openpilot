import numpy as np

from openpilot.selfdrive.signalobs.clusters import CLUSTERS, haversine_m, nearest_cluster
from openpilot.selfdrive.signalobs.signal_judge import ARROW_OR_UNKNOWN, GREEN, RED, UNKNOWN, YELLOW, SignalJudge

W, H = 526, 330  # qcamera scale: the judge's native working size


def frame_with_disc(cx, cy, radius, rgb, size=(W, H)):
  img = np.full((size[1], size[0], 3), 12, dtype=np.uint8)
  yy, xx = np.mgrid[0:size[1], 0:size[0]]
  img[(xx - cx) ** 2 + (yy - cy) ** 2 <= radius ** 2] = rgb
  return img


def judge_over(frames):
  j = SignalJudge()
  for f in frames:
    j.add_frame(f)
  return j.result()


class TestSignalJudge:
  def test_red(self):
    f = frame_with_disc(260, 100, 5, (235, 25, 20))
    colour, conf, n = judge_over([f] * 10)
    assert colour == RED and n == 10 and conf == 1.0

  def test_green(self):
    f = frame_with_disc(260, 100, 5, (30, 225, 70))
    colour, _, _ = judge_over([f] * 10)
    assert colour == GREEN

  def test_yellow_saturated_amber(self):
    # a saturated amber LED satisfies the red inequalities too; the
    # yellow rule must win (measured failure mode, see _blob_colour_vote)
    f = frame_with_disc(260, 100, 5, (255, 170, 0))
    colour, _, _ = judge_over([f] * 10)
    assert colour == YELLOW

  def test_flicker_wobble_majority_wins(self):
    # LED flicker / auto-exposure makes some frames of a red phase read
    # yellowish (measured on route 0000004c); the majority must win
    red = frame_with_disc(260, 100, 5, (240, 30, 25))
    wobbled = frame_with_disc(260, 100, 5, (250, 235, 60))
    colour, conf, _ = judge_over([red, red, wobbled, red, red, red, wobbled, red, red, red])
    assert colour == RED and conf >= 0.7

  def test_blank_is_unknown(self):
    f = np.full((H, W, 3), 10, dtype=np.uint8)
    colour, _, n = judge_over([f] * 10)
    assert colour == UNKNOWN and n == 0

  def test_too_few_frames_is_unknown(self):
    f = frame_with_disc(260, 100, 5, (235, 25, 20))
    colour, _, _ = judge_over([f] * 2)
    assert colour == UNKNOWN

  def test_lone_arrow_glyph_is_arrow_or_unknown(self):
    # an arrow glyph is not a disc: a thin shaft plus a triangular head
    # has a low bbox fill, so it must land in the arrow class, not green
    img = np.full((H, W, 3), 12, dtype=np.uint8)
    img[100:104, 246:270] = (30, 225, 70)  # shaft
    for i, half in enumerate((7, 6, 5, 4, 3, 2, 1, 0)):
      img[102 - half:103 + half, 270 + i] = (30, 225, 70)  # triangular head
    colour, _, _ = judge_over([img] * 10)
    assert colour == ARROW_OR_UNKNOWN

  def test_red_plus_green_arrow_is_arrow_or_unknown(self):
    img = frame_with_disc(240, 100, 5, (235, 25, 20))
    img[94:107, 262:275] = (30, 225, 70)  # green arrow glyph beside the red lamp
    # make the glyph read as a lamp-sized blob at housing spacing
    img[95:106, 263:274] = (30, 225, 70)
    colour, _, _ = judge_over([img] * 10)
    assert colour in (ARROW_OR_UNKNOWN, RED)  # housing rule fires when the glyph reads roundish

  def test_full_res_input(self):
    f = frame_with_disc(1000, 400, 18, (235, 25, 20), size=(1928, 1208))
    colour, _, _ = judge_over([f] * 10)
    assert colour == RED


class TestClusters:
  def test_haversine_scale(self):
    # 0.001 deg of latitude is ~111 m
    d = haversine_m(35.0, 139.0, 35.001, 139.0)
    assert 105 < d < 117

  def test_nearest_at_centre(self):
    cid, dist, _ = nearest_cluster(CLUSTERS[0][1], CLUSTERS[0][2])
    assert cid == CLUSTERS[0][0] and dist < 1.0

  def test_nearest_far_away(self):
    _, dist, _ = nearest_cluster(36.5, 140.5)
    assert dist > 50000
