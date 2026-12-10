#!/usr/bin/env python3
"""signalobsd: traffic-light observation daemon (phase 1: record only).

Part of the signal countdown project (SIGNAL-COUNTDOWN-STUDY.md). This
daemon only *observes*: it reads the road camera when the car is slow or
stopped near one of the known signal-stop clusters (see clusters.py),
judges the signal colour with signal_judge, and appends one JSON line
per ~1 s judgement window to `signalobs.jsonl` in the current loggerd
segment directory. Writing alongside the route data means the existing
collection paths pick the records up unchanged: the resident VAIO
archive pulls whole segment directories, and analysis pulls read the
same directories.

Hard phase-1 boundaries:
- It publishes nothing. No PubMaster, no params writes; controlsd,
  plannerd and modeld cannot see this process's output in any form.
- It writes exactly one file pattern: signalobs.jsonl inside segment
  directories under the loggerd log root. Nothing else on disk.
- Vision work is gated twice (GPS geofence around the stop clusters,
  and vEgo below 6 m/s), so outside those places the daemon is a 5 Hz
  SubMaster poll and nothing more.
- Kill switch: set the SignalObservationDisabled param to true and the
  daemon releases the camera and idles. Observation is enabled by
  default (Mo approved starting observation, 2026-12-09).

Record format (one JSON object per line):
  t_wall     wall clock, seconds (device clock)
  t_mono     monotonic seconds, for ordering within a drive
  cluster    cluster id from clusters.py
  dist_m     distance to the cluster centre when the window closed
  colour     red / yellow / green / arrow-or-unknown / unknown
  confidence winning vote share of the window (0 when no colour verdict)
  votes      number of voting frames in the window
  v_ego      ego speed when the window closed, m/s
  lat, lon   GPS position when the window closed
"""

import json
import os
import time

import numpy as np

import cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.system.hardware.hw import Paths
from openpilot.selfdrive.signalobs.clusters import nearest_cluster
from openpilot.selfdrive.signalobs.signal_judge import SignalJudge

GEOFENCE_M = 150.0        # start observing this close to a cluster centre
MAX_SPEED = 6.0           # m/s; signals are judged on approach and at rest
WINDOW_FRAMES = 5         # frames per judgement window (~1 s at 5 Hz sampling)
PARAM_CHECK_S = 2.0


def nv12_to_rgb(buf):
  """Convert a VisionIPC NV12 buffer to an RGB uint8 array at quarter size.

  Quarter size (one sample per 4x4 luma block, 482x302 for the road
  camera) is the judge's own working scale, and keeping the conversion
  this small is what bounds the daemon's CPU: the conversion plus one
  judge pass costs ~30 ms on a throttled dev VM and less on device, at
  5 Hz sampling, and only inside the geofence at low speed. BT.601
  limited range, as produced by camerad.
  """
  data = np.frombuffer(buf.data, dtype=np.uint8)
  h, w, stride = buf.height, buf.width, buf.stride
  y = data[:stride * h].reshape(h, stride)[:, :w]
  uv_offset = getattr(buf, 'uv_offset', stride * h)
  uv = data[uv_offset:uv_offset + stride * (h // 2)].reshape(h // 2, stride)[:, :w]
  uv = uv.reshape(h // 2, w // 2, 2)[::2, ::2].astype(np.float32)
  yy = y[::4, ::4].astype(np.float32)
  u = uv[:, :, 0] - 128.0
  v = uv[:, :, 1] - 128.0
  yy = 1.164 * (yy - 16.0)
  r = yy + 1.596 * v
  g = yy - 0.813 * v - 0.391 * u
  b = yy + 2.018 * u
  return np.clip(np.stack([r, g, b], axis=2), 0, 255).astype(np.uint8)


class SegmentWriter:
  """Appends records to signalobs.jsonl in the newest segment directory."""

  def __init__(self):
    self.log_root = Paths.log_root()
    self.current = None
    self.checked = 0.0

  def _newest_segment(self):
    try:
      entries = [e for e in os.scandir(self.log_root) if e.is_dir()]
    except OSError:
      return None
    if not entries:
      return None
    return max(entries, key=lambda e: e.stat().st_mtime).path

  def write(self, record):
    now = time.monotonic()
    if self.current is None or now - self.checked > 5.0:
      self.current = self._newest_segment()
      self.checked = now
    if self.current is None:
      return
    try:
      with open(os.path.join(self.current, 'signalobs.jsonl'), 'a') as f:
        f.write(json.dumps(record) + '\n')
    except OSError:
      self.current = None


def main():
  params = Params()
  # NOTE (2026-12-10 commIssue): never subscribe to carState here. msgq
  # queues hold at most NUM_READERS=15 readers and carState already has
  # exactly 15 onroad readers; a 16th makes msgq evict ALL readers on
  # every reconnect cycle, starving loggerd and every downstream daemon
  # (see COMMISSUE-ROOTCAUSE-20261210.md). Ego speed comes from livePose
  # instead (6 readers; velocityDevice.x within ~0.2 m/s median of vEgo).
  sm = messaging.SubMaster(['livePose', 'gpsLocationExternal'])
  writer = SegmentWriter()
  judge = SignalJudge()
  vipc = None
  vipc_retry_after = 0.0
  window_cluster = None
  window_frames = 0
  last_param_check = 0.0
  disabled = False
  frame_parity = 0

  while True:
    sm.update(100)
    now = time.monotonic()

    if now - last_param_check > PARAM_CHECK_S:
      disabled = params.get_bool('SignalObservationDisabled')
      last_param_check = now
      if disabled and vipc is not None:
        vipc = None

    lat = lon = None
    if sm.alive['gpsLocationExternal'] and sm['gpsLocationExternal'].hasFix:
      lat = sm['gpsLocationExternal'].latitude
      lon = sm['gpsLocationExternal'].longitude
    v_ego = max(0.0, sm['livePose'].velocityDevice.x) if sm.alive['livePose'] and sm.valid['livePose'] else None

    gated = (not disabled and lat is not None and v_ego is not None and v_ego < MAX_SPEED)
    cluster_id, dist_m = (None, None)
    if gated:
      cluster_id, dist_m, _ = nearest_cluster(lat, lon)
      gated = dist_m <= GEOFENCE_M

    if not gated:
      if window_frames > 0:
        judge.reset()
        window_frames = 0
        window_cluster = None
      time.sleep(0.05)
      continue

    if window_cluster is not None and cluster_id != window_cluster:
      judge.reset()
      window_frames = 0
    window_cluster = cluster_id

    if vipc is None:
      if now < vipc_retry_after:
        time.sleep(0.05)
        continue
      try:
        from msgq.visionipc import VisionIpcClient, VisionStreamType
        vipc = VisionIpcClient('camerad', VisionStreamType.VISION_STREAM_ROAD, False)
        vipc.connect_to_vipc_server()
      except Exception:
        vipc = None
        vipc_retry_after = now + 5.0
        continue

    buf = vipc.recv()
    if buf is None:
      time.sleep(0.005)
      continue
    frame_parity += 1
    if frame_parity % 4 != 0:
      continue  # sample at 5 Hz; the judge needs votes, not every frame
    try:
      judge.add_frame(nv12_to_rgb(buf))
    except Exception:
      continue
    window_frames += 1

    if window_frames >= WINDOW_FRAMES:
      colour, confidence, n_votes = judge.result()
      writer.write({
        't_wall': time.time(),
        't_mono': now,
        'cluster': cluster_id,
        'dist_m': round(dist_m, 1),
        'colour': colour,
        'confidence': round(confidence, 3),
        'votes': n_votes,
        'v_ego': round(v_ego, 2),
        'lat': lat,
        'lon': lon,
      })
      judge.reset()
      window_frames = 0


if __name__ == '__main__':
  main()
