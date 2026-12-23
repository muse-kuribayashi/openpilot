#!/usr/bin/env python3
"""commuteshadowd: Phase 0 shadow-mode GPS commute logger (zero control impact).

Hard structural guarantees (verified by test_commuteshadowd.py AST check):
- NEVER subscribes to `carState` (sits at msgq NUM_READERS=15 ceiling; adding a
  16th reader evicts all readers and triggers commIssue disengagement).
- Publishes NOTHING (zero PubMaster).
- Writes NO Params (read-only check of CommuteShadowEnabled every 2.0 s).
- Must be listed in selfdrived.py `self.ignored_processes` so any unexpected
  exit never disengages driving assistance (lesson from commit ff1ea124a).
- Runs at os.nice(15); all SQLite/OS errors disable DB writes rather than crash.
"""

from collections import deque
import math
import os
import signal
import sqlite3
import subprocess
import sys
import time

# ---------------------------------------------------------------------------
# Constants (Round 5/6 spec)
# ---------------------------------------------------------------------------
DEFAULT_DB_PATH = "/data/commute_shadow.sqlite"
PARAM_FLAG = "CommuteShadowEnabled"
PARAM_CHECK_S = 2.0

# GpsTrustGate thresholds (calibrated on raw-route8b, 30 segs, n=11,181 fixes)
EARTH_R_M = 6371000.0
HACC_EXIT_M = 12.0           # hysteresis exit (raw-route8b cliff: p90=10.12 m, p95=184.40 m)
HACC_ENTER_M = 8.0           # hysteresis re-enter
MIN_SATS = 5
MAX_SPEED_ACC_MS = 1.0
MAX_SPEED_DIFF_MS = 2.0
SETTLE_AFTER_LOSS_S = 3.0    # wait 3.0 s after any trust loss / tunnel exit
MAX_STEP_DT_S = 1.0
STEP_FLOOR_M = 10.0
STEP_MARGIN_M = 6.0

# 50 m x 50 m fixed grid at ~35 deg N (Japan) x 8 heading sectors (45 deg each)
LAT_DEG_50M = 0.00045        # ~50.0 m N-S
LON_DEG_50M = 0.00055        # ~50.1 m E-W at 35 deg N

# Lane geometry & centre stability (matches e2e_lateral_pull_v7_fixed.py)
PULL_LOOKAHEAD = 10.0
PROB_MIN = 0.5
WIDTH0_RANGE = (2.0, 5.5)
WIDTH10_RANGE = (2.4, 5.0)
WIDTH_STEP_MAX = 1.2
CENTRE_STAB_TAU = 5.0
CENTRE_STD_MAX = 0.18

# Contamination guards for clean == 1
MIN_SPEED_MS = 50.0 / 3.6
MIN_CELL_FRAMES = 5          # >= 0.5 s at 10 Hz downsample
MAX_CELL_DEV_STD = 0.08
ROLLING_WINDOW_S = 10.0
ROLLING_MIN_SAMPLES = 20     # >= 2.0 s at 10 Hz before rolling std is valid
MAX_ROLLING10_DEV_STD = 0.12 # closes sinusoidal weave-crest loophole (route94 2nd half)
MAX_CURV_ABS = 7.0e-4        # FADE_LO
STOP_SPEED_MS = 0.5

COMMIT_EVERY_CELLS = 5
DOWNSAMPLE_MOD = 2           # 20 Hz modelV2 -> 10 Hz shadow processing

SCHEMA_SQL = """
PRAGMA journal_mode = WAL;
PRAGMA synchronous = NORMAL;
PRAGMA temp_store = MEMORY;

CREATE TABLE IF NOT EXISTS drives (
  drive_id TEXT PRIMARY KEY,
  start_ts REAL NOT NULL,
  end_ts REAL,
  total_frames INTEGER NOT NULL DEFAULT 0,
  gps_trust_frames INTEGER NOT NULL DEFAULT 0,
  jump_count INTEGER NOT NULL DEFAULT 0,
  raw_cell_passes INTEGER NOT NULL DEFAULT 0,
  clean_cell_passes INTEGER NOT NULL DEFAULT 0,
  git_commit TEXT
);

CREATE TABLE IF NOT EXISTS cell_passes (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  drive_id TEXT NOT NULL,
  pass_ts REAL NOT NULL,
  lat_bin INTEGER NOT NULL,
  lon_bin INTEGER NOT NULL,
  hdg_bin INTEGER NOT NULL,
  n_frames INTEGER NOT NULL,
  dev_mean REAL,
  dev_std REAL,
  dev_rstd10 REAL,
  centre_std_max REAL,
  v_mean REAL,
  v_min REAL,
  curv_abs_max REAL,
  freeze_proxy_rate REAL,
  gps_hacc_med REAL,
  gps_sats_min INTEGER,
  stop_flag INTEGER NOT NULL DEFAULT 0,
  clean INTEGER NOT NULL DEFAULT 0
);

CREATE INDEX IF NOT EXISTS idx_cell_key
  ON cell_passes(lat_bin, lon_bin, hdg_bin, pass_ts);
"""


# ---------------------------------------------------------------------------
# Pure-Python helpers (testable without cereal/msgq)
# ---------------------------------------------------------------------------
def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
  p1, p2 = math.radians(lat1), math.radians(lat2)
  dp = math.radians(lat2 - lat1)
  dl = math.radians(lon2 - lon1)
  a = math.sin(dp * 0.5) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl * 0.5) ** 2
  return 2.0 * EARTH_R_M * math.atan2(math.sqrt(a), math.sqrt(max(0.0, 1.0 - a)))


def quantize_cell(lat: float, lon: float, bearing_deg: float) -> tuple[int, int, int]:
  """Quantize (lat, lon, bearing_deg) into (lat_bin, lon_bin, hdg_bin)."""
  lat_bin = math.floor(lat / LAT_DEG_50M)
  lon_bin = math.floor(lon / LON_DEG_50M)
  hdg_bin = int(((bearing_deg % 360.0) + 22.5) // 45.0) % 8
  return lat_bin, lon_bin, hdg_bin


def _interp_y(xs, ys, xq: float) -> float:
  if len(xs) < 2 or len(xs) != len(ys):
    return float('nan')
  if xq <= xs[0]:
    return float(ys[0])
  for i in range(1, len(xs)):
    if xq <= xs[i]:
      dx = xs[i] - xs[i - 1]
      if dx <= 0.0:
        return float(ys[i])
      return float(ys[i - 1] + (ys[i] - ys[i - 1]) * (xq - xs[i - 1]) / dx)
  return float(ys[-1])


def path_deviation_and_guard(model_v2) -> tuple[float, float, bool]:
  """Compute (dev, centre, geom_ok) at PULL_LOOKAHEAD from modelV2."""
  dev = float('nan')
  centre = float('nan')
  probs_ok = False
  width_ok = False
  if len(model_v2.laneLineProbs) >= 3:
    probs_ok = (float(model_v2.laneLineProbs[1]) > PROB_MIN and
                float(model_v2.laneLineProbs[2]) > PROB_MIN)
  if len(model_v2.laneLines) >= 3:
    ll1, ll2 = model_v2.laneLines[1], model_v2.laneLines[2]
    y1_0, y2_0 = _interp_y(ll1.x, ll1.y, 0.0), _interp_y(ll2.x, ll2.y, 0.0)
    y1_10, y2_10 = _interp_y(ll1.x, ll1.y, PULL_LOOKAHEAD), _interp_y(ll2.x, ll2.y, PULL_LOOKAHEAD)
    path_10 = _interp_y(model_v2.position.x, model_v2.position.y, PULL_LOOKAHEAD)
    if all(math.isfinite(val) for val in (y1_0, y2_0, y1_10, y2_10, path_10)):
      w0 = abs(y1_0 - y2_0)
      w10 = abs(y1_10 - y2_10)
      width_ok = (WIDTH0_RANGE[0] <= w0 <= WIDTH0_RANGE[1] and
                  WIDTH10_RANGE[0] <= w10 <= WIDTH10_RANGE[1] and
                  abs(w10 - w0) <= WIDTH_STEP_MAX)
      centre = 0.5 * (y1_10 + y2_10)
      dev = path_10 - centre
  geom_ok = bool(probs_ok and width_ok and math.isfinite(dev) and math.isfinite(centre))
  return dev, centre, geom_ok


def _mean_std(vals: list[float]) -> tuple[float, float]:
  n = len(vals)
  if n == 0:
    return float('nan'), float('nan')
  mu = sum(vals) / n
  var = sum((x - mu) ** 2 for x in vals) / n
  return mu, math.sqrt(max(0.0, var))


def _median(vals: list[float]) -> float:
  if not vals:
    return float('nan')
  s = sorted(vals)
  mid = len(s) // 2
  if len(s) % 2 == 1:
    return float(s[mid])
  return 0.5 * (s[mid - 1] + s[mid])


class GpsTrustGate:
  """7-condition GPS trust gate with hAcc hysteresis and 3.0 s settle timer."""

  def __init__(self):
    self.hacc_ok = False
    self.good_since = None
    self.prev_fix = None  # (t_mono, lat, lon)
    self.jump_count = 0

  def update(self, t_mono: float, gps_alive: bool, gps, lp_alive: bool, lp_valid: bool, lp) -> tuple[bool, float | None, bool]:
    """Returns (gps_trust_ok, v_ego_or_none, jump_detected)."""
    jump = False
    if not (gps_alive and gps is not None and bool(gps.hasFix)):
      self.hacc_ok = False
      self.good_since = None
      self.prev_fix = None
      return False, None, False

    hacc = float(gps.horizontalAccuracy)
    if self.hacc_ok:
      if not math.isfinite(hacc) or hacc > HACC_EXIT_M:
        self.hacc_ok = False
    else:
      if math.isfinite(hacc) and hacc <= HACC_ENTER_M:
        self.hacc_ok = True

    lp_ok = bool(lp_alive and lp_valid and lp is not None and
                 lp.inputsOK and lp.posenetOK and lp.sensorsOK)
    v_ego = max(0.0, float(lp.velocityDevice.x)) if lp_ok else None
    v_gps = float(gps.speed)

    step_ok = True
    lat, lon = float(gps.latitude), float(gps.longitude)
    if not (math.isfinite(lat) and math.isfinite(lon)):
      step_ok = False
      self.prev_fix = None
    else:
      if self.prev_fix is not None and v_ego is not None:
        prev_t, prev_lat, prev_lon = self.prev_fix
        dt_gps = t_mono - prev_t
        if 0.0 < dt_gps <= MAX_STEP_DT_S:
          dist = haversine_m(prev_lat, prev_lon, lat, lon)
          limit = max(STEP_FLOOR_M, max(v_ego, v_gps if math.isfinite(v_gps) else 0.0) * dt_gps + STEP_MARGIN_M)
          if dist > limit:
            step_ok = False
            jump = True
            self.jump_count += 1
      self.prev_fix = (t_mono, lat, lon)

    speed_ok = (v_ego is not None and math.isfinite(v_gps) and
                abs(v_gps - v_ego) <= MAX_SPEED_DIFF_MS)
    sacc = float(gps.speedAccuracy)
    sacc_ok = math.isfinite(sacc) and sacc <= MAX_SPEED_ACC_MS
    sats_ok = int(gps.satelliteCount) >= MIN_SATS

    raw_ok = self.hacc_ok and sats_ok and sacc_ok and lp_ok and speed_ok and step_ok
    if not raw_ok:
      self.good_since = None
      return False, v_ego, jump

    if self.good_since is None:
      self.good_since = t_mono
    trust_ok = (t_mono - self.good_since) >= (SETTLE_AFTER_LOSS_S - 1e-9)
    return trust_ok, v_ego, jump


class _CellAccumulator:
  def __init__(self, cell_key: tuple[int, int, int], pass_ts: float):
    self.cell_key = cell_key
    self.pass_ts = pass_ts
    self.devs: list[float] = []
    self.rstd10s: list[float] = []
    self.c_stds: list[float] = []
    self.vs: list[float] = []
    self.curvs: list[float] = []
    self.haccs: list[float] = []
    self.sats: list[int] = []
    self.freeze_proxies: list[int] = []
    self.geom_oks: list[int] = []
    self.trust_oks: list[int] = []
    self.en_oks: list[int] = []
    self.lat_oks: list[int] = []
    self.n_frames = 0

  def add(self, dev: float, rstd10: float, c_std: float, v_ego: float, curv_abs: float,
          hacc: float, sats: int, freeze_proxy: bool, geom_ok: bool,
          trust_ok: bool, enabled: bool, lat_active: bool) -> None:
    self.n_frames += 1
    if math.isfinite(dev):
      self.devs.append(dev)
    if math.isfinite(rstd10):
      self.rstd10s.append(rstd10)
    if math.isfinite(c_std):
      self.c_stds.append(c_std)
    if math.isfinite(v_ego):
      self.vs.append(v_ego)
    if math.isfinite(curv_abs):
      self.curvs.append(curv_abs)
    if math.isfinite(hacc):
      self.haccs.append(hacc)
    self.sats.append(int(sats))
    self.freeze_proxies.append(1 if freeze_proxy else 0)
    self.geom_oks.append(1 if geom_ok else 0)
    self.trust_oks.append(1 if trust_ok else 0)
    self.en_oks.append(1 if enabled else 0)
    self.lat_oks.append(1 if lat_active else 0)


class CellTracker:
  """Aggregates frame samples into 50 m x 8-heading cell passes with guards."""

  def __init__(self, drive_id: str):
    self.drive_id = drive_id
    self.c_mean = 0.0
    self.c_var = 0.0
    self.prev_t = None
    self.dev_window: deque[tuple[float, float]] = deque()
    self.current: _CellAccumulator | None = None

  def _update_centre_ew(self, t_mono: float, centre: float) -> float:
    if self.prev_t is None:
      dt = 0.1
    else:
      dt = t_mono - self.prev_t
      if dt <= 0.0 or dt > 1.0:
        self.c_mean = 0.0
        self.c_var = 0.0
        dt = 0.1
    self.prev_t = t_mono
    if math.isfinite(centre):
      a_s = 1.0 - math.exp(-dt / CENTRE_STAB_TAU)
      delta = centre - self.c_mean
      self.c_mean += a_s * delta
      self.c_var = (1.0 - a_s) * (self.c_var + a_s * delta * delta)
    return math.sqrt(max(0.0, self.c_var))

  def _update_rolling_dev_std(self, t_mono: float, dev: float) -> float:
    if math.isfinite(dev):
      self.dev_window.append((t_mono, dev))
    cutoff = t_mono - ROLLING_WINDOW_S
    while self.dev_window and self.dev_window[0][0] < cutoff:
      self.dev_window.popleft()
    if len(self.dev_window) < ROLLING_MIN_SAMPLES:
      return float('nan')
    _, std = _mean_std([x[1] for x in self.dev_window])
    return std

  def _finalize(self, acc: _CellAccumulator) -> dict:
    lat_bin, lon_bin, hdg_bin = acc.cell_key
    dev_mean, dev_std = _mean_std(acc.devs)
    dev_rstd10 = max(acc.rstd10s) if acc.rstd10s else float('nan')
    centre_std_max = max(acc.c_stds) if acc.c_stds else float('nan')
    v_mean, _ = _mean_std(acc.vs)
    v_min = min(acc.vs) if acc.vs else float('nan')
    curv_abs_max = max(acc.curvs) if acc.curvs else float('nan')
    freeze_proxy_rate = (sum(acc.freeze_proxies) / acc.n_frames) if acc.n_frames > 0 else 1.0
    gps_hacc_med = _median(acc.haccs)
    gps_sats_min = min(acc.sats) if acc.sats else 0

    stop_flag = 1 if (math.isfinite(v_min) and v_min < STOP_SPEED_MS) else 0

    all_trust = (acc.n_frames > 0 and all(acc.trust_oks))
    all_en = (acc.n_frames > 0 and all(acc.en_oks))
    all_lat = (acc.n_frames > 0 and all(acc.lat_oks))
    all_geom = (acc.n_frames > 0 and all(acc.geom_oks))
    all_devs_present = (len(acc.devs) == acc.n_frames)

    clean = int(
      all_trust and
      all_en and
      all_lat and
      all_geom and
      all_devs_present and
      acc.n_frames >= MIN_CELL_FRAMES and
      math.isfinite(v_mean) and v_mean >= MIN_SPEED_MS and
      math.isfinite(centre_std_max) and centre_std_max <= CENTRE_STD_MAX and
      math.isfinite(dev_std) and dev_std <= MAX_CELL_DEV_STD and
      math.isfinite(dev_rstd10) and dev_rstd10 <= MAX_ROLLING10_DEV_STD and
      math.isfinite(curv_abs_max) and curv_abs_max <= MAX_CURV_ABS and
      freeze_proxy_rate == 0.0
    )

    return {
      "drive_id": self.drive_id,
      "pass_ts": acc.pass_ts,
      "lat_bin": lat_bin,
      "lon_bin": lon_bin,
      "hdg_bin": hdg_bin,
      "n_frames": acc.n_frames,
      "dev_mean": dev_mean if math.isfinite(dev_mean) else None,
      "dev_std": dev_std if math.isfinite(dev_std) else None,
      "dev_rstd10": dev_rstd10 if math.isfinite(dev_rstd10) else None,
      "centre_std_max": centre_std_max if math.isfinite(centre_std_max) else None,
      "v_mean": v_mean if math.isfinite(v_mean) else None,
      "v_min": v_min if math.isfinite(v_min) else None,
      "curv_abs_max": curv_abs_max if math.isfinite(curv_abs_max) else None,
      "freeze_proxy_rate": freeze_proxy_rate,
      "gps_hacc_med": gps_hacc_med if math.isfinite(gps_hacc_med) else None,
      "gps_sats_min": gps_sats_min,
      "stop_flag": stop_flag,
      "clean": clean,
    }

  def step(self, t_mono: float, t_wall: float, cell_key: tuple[int, int, int] | None,
           dev: float, centre: float, geom_ok: bool, v_ego: float, curv_abs: float,
           hacc: float, sats: int, freeze_proxy: bool, trust_ok: bool,
           enabled: bool, lat_active: bool) -> dict | None:
    """Process one sample. Returns finalized cell dict when leaving a cell."""
    c_std = self._update_centre_ew(t_mono, centre)
    rstd10 = self._update_rolling_dev_std(t_mono, dev)

    completed = None
    if cell_key is None:
      if self.current is not None:
        completed = self._finalize(self.current)
        self.current = None
      return completed

    if self.current is not None and self.current.cell_key != cell_key:
      completed = self._finalize(self.current)
      self.current = None

    if self.current is None:
      self.current = _CellAccumulator(cell_key, t_wall)

    self.current.add(
      dev=dev, rstd10=rstd10, c_std=c_std, v_ego=v_ego, curv_abs=curv_abs,
      hacc=hacc, sats=sats, freeze_proxy=freeze_proxy, geom_ok=geom_ok,
      trust_ok=trust_ok, enabled=enabled, lat_active=lat_active,
    )
    return completed

  def flush(self) -> dict | None:
    if self.current is None:
      return None
    completed = self._finalize(self.current)
    self.current = None
    return completed


class CommuteShadowStore:
  """Fail-silent WAL SQLite store for Phase 0 shadow logging."""

  def __init__(self, db_path: str, drive_id: str, start_ts: float, git_commit: str = ""):
    self.db_path = db_path
    self.drive_id = drive_id
    self.start_ts = start_ts
    self.git_commit = git_commit
    self.disabled = False
    self.conn = None
    self._pending_commits = 0
    self.raw_cell_passes = 0
    self.clean_cell_passes = 0

    try:
      parent = os.path.dirname(os.path.abspath(db_path))
      if parent:
        os.makedirs(parent, exist_ok=True)
      self.conn = sqlite3.connect(db_path, timeout=0.5)
      self.conn.executescript(SCHEMA_SQL)
      self.conn.execute(
        "INSERT OR REPLACE INTO drives(drive_id, start_ts, git_commit) VALUES (?, ?, ?)",
        (drive_id, start_ts, git_commit),
      )
      self.conn.commit()
    except (sqlite3.Error, OSError):
      self.disabled = True
      if self.conn is not None:
        try:
          self.conn.close()
        except sqlite3.Error:
          pass
        self.conn = None

  def write_cell(self, rec: dict) -> None:
    if self.disabled or self.conn is None:
      return
    try:
      self.conn.execute(
        """INSERT INTO cell_passes(
             drive_id, pass_ts, lat_bin, lon_bin, hdg_bin, n_frames,
             dev_mean, dev_std, dev_rstd10, centre_std_max,
             v_mean, v_min, curv_abs_max, freeze_proxy_rate,
             gps_hacc_med, gps_sats_min, stop_flag, clean
           ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)""",
        (
          rec["drive_id"], rec["pass_ts"], rec["lat_bin"], rec["lon_bin"], rec["hdg_bin"], rec["n_frames"],
          rec["dev_mean"], rec["dev_std"], rec["dev_rstd10"], rec["centre_std_max"],
          rec["v_mean"], rec["v_min"], rec["curv_abs_max"], rec["freeze_proxy_rate"],
          rec["gps_hacc_med"], rec["gps_sats_min"], rec["stop_flag"], rec["clean"],
        ),
      )
      self.raw_cell_passes += 1
      self.clean_cell_passes += int(rec["clean"])
      self._pending_commits += 1
      if self._pending_commits >= COMMIT_EVERY_CELLS:
        self.conn.commit()
        self._pending_commits = 0
    except (sqlite3.Error, OSError):
      self.disabled = True

  def update_drive_stats(self, total_frames: int, gps_trust_frames: int, jump_count: int, end_ts: float) -> None:
    if self.disabled or self.conn is None:
      return
    try:
      self.conn.execute(
        """UPDATE drives
              SET end_ts = ?, total_frames = ?, gps_trust_frames = ?,
                  jump_count = ?, raw_cell_passes = ?, clean_cell_passes = ?
            WHERE drive_id = ?""",
        (end_ts, total_frames, gps_trust_frames, jump_count,
         self.raw_cell_passes, self.clean_cell_passes, self.drive_id),
      )
      self.conn.commit()
      self._pending_commits = 0
    except (sqlite3.Error, OSError):
      self.disabled = True

  def close(self, total_frames: int = 0, gps_trust_frames: int = 0, jump_count: int = 0) -> None:
    if self.conn is None:
      return
    try:
      if not self.disabled:
        self.update_drive_stats(total_frames, gps_trust_frames, jump_count, time.time())
        self.conn.execute("PRAGMA wal_checkpoint(TRUNCATE);")
    except (sqlite3.Error, OSError):
      pass
    finally:
      try:
        self.conn.close()
      except sqlite3.Error:
        pass
      self.conn = None


def _get_git_commit() -> str:
  try:
    out = subprocess.check_output(["git", "rev-parse", "--short", "HEAD"], stderr=subprocess.DEVNULL, timeout=1.0)
    return out.decode("utf-8", errors="ignore").strip()
  except Exception:
    return ""


def main() -> None:
  try:
    os.nice(15)
  except OSError:
    pass

  # Lazy imports so pure helpers can be unit-tested on hosts without cereal/msgq.
  import cereal.messaging as messaging
  from openpilot.common.params import Params

  params = Params()
  # NOTE: NEVER add 'carState' to SubMaster (msgq NUM_READERS=15 ceiling -> commIssue).
  # Zero PubMaster and zero Params writes: control loops cannot observe this process.
  sm = messaging.SubMaster(
    ['gpsLocationExternal', 'livePose', 'modelV2', 'selfdriveState', 'controlsState', 'carControl'],
    poll='modelV2',
  )

  drive_id = time.strftime("%Y-%m-%d--%H-%M-%S", time.localtime())
  start_ts = time.time()
  store = CommuteShadowStore(DEFAULT_DB_PATH, drive_id, start_ts, git_commit=_get_git_commit())
  gate = GpsTrustGate()
  tracker = CellTracker(drive_id)

  running = True
  def _handle_stop(_sig, _frame):
    nonlocal running
    running = False

  signal.signal(signal.SIGTERM, _handle_stop)
  signal.signal(signal.SIGINT, _handle_stop)

  total_frames = 0
  gps_trust_frames = 0
  frame_idx = 0
  last_param_check = 0.0
  enabled_flag = True

  try:
    while running:
      sm.update(100)
      t_mono = time.monotonic()

      if t_mono - last_param_check >= PARAM_CHECK_S:
        enabled_flag = bool(params.get_bool(PARAM_FLAG))
        last_param_check = t_mono
        if not enabled_flag:
          break

      if not sm.updated['modelV2']:
        continue
      frame_idx += 1
      if frame_idx % DOWNSAMPLE_MOD != 0:
        continue  # 20 Hz -> 10 Hz lightweight shadow sampling

      t_wall = time.time()
      gps_alive = bool(sm.alive['gpsLocationExternal'])
      gps = sm['gpsLocationExternal'] if gps_alive else None
      lp_alive = bool(sm.alive['livePose'])
      lp_valid = bool(sm.valid['livePose'])
      lp = sm['livePose'] if lp_alive else None

      trust_ok, v_ego, _ = gate.update(t_mono, gps_alive, gps, lp_alive, lp_valid, lp)
      total_frames += 1
      if trust_ok:
        gps_trust_frames += 1

      cell_key = None
      hacc = float('nan')
      sats = 0
      if gps_alive and gps is not None and bool(gps.hasFix):
        lat = float(gps.latitude)
        lon = float(gps.longitude)
        bearing = float(gps.bearingDeg)
        hacc = float(gps.horizontalAccuracy)
        sats = int(gps.satelliteCount)
        if math.isfinite(lat) and math.isfinite(lon) and math.isfinite(bearing):
          cell_key = quantize_cell(lat, lon, bearing)

      mv = sm['modelV2']
      dev, centre, geom_ok = path_deviation_and_guard(mv)

      enabled = bool(sm.alive['selfdriveState'] and sm['selfdriveState'].enabled)
      cc_alive = bool(sm.alive['carControl'])
      cc = sm['carControl'] if cc_alive else None
      lat_active = bool(cc is not None and cc.latActive)
      left_blinker = bool(cc is not None and cc.leftBlinker)
      right_blinker = bool(cc is not None and cc.rightBlinker)
      lc_state = str(getattr(mv.meta, 'laneChangeState', 'off'))
      freeze_proxy = bool(left_blinker or right_blinker or (lc_state != 'off') or (not lat_active))

      curv_abs = abs(float(sm['controlsState'].curvature)) if sm.alive['controlsState'] else float('nan')
      v_val = v_ego if v_ego is not None else float('nan')

      completed = tracker.step(
        t_mono=t_mono, t_wall=t_wall, cell_key=cell_key,
        dev=dev, centre=centre, geom_ok=geom_ok,
        v_ego=v_val, curv_abs=curv_abs, hacc=hacc, sats=sats,
        freeze_proxy=freeze_proxy, trust_ok=trust_ok,
        enabled=enabled, lat_active=lat_active,
      )
      if completed is not None:
        store.write_cell(completed)
  finally:
    last_rec = tracker.flush()
    if last_rec is not None:
      store.write_cell(last_rec)
    store.close(total_frames=total_frames, gps_trust_frames=gps_trust_frames, jump_count=gate.jump_count)

  sys.exit(0)


if __name__ == '__main__':
  main()
