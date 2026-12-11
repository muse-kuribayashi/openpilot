#!/usr/bin/env python3
import os
from typing import NoReturn, TypedDict

from cereal import messaging
from openpilot.common.realtime import Ratekeeper, set_core_affinity
from openpilot.common.swaglog import cloudlog

JIFFY = os.sysconf(os.sysconf_names['SC_CLK_TCK'])
PAGE_SIZE = os.sysconf(os.sysconf_names['SC_PAGE_SIZE'])


def _cpu_times() -> list[dict[str, float]]:
  cpu_times: list[dict[str, float]] = []
  try:
    with open('/proc/stat') as f:
      lines = f.readlines()[1:]
    for line in lines:
      if not line.startswith('cpu') or len(line) < 4 or not line[3].isdigit():
        break
      parts = line.split()
      cpu_times.append({
        'cpuNum': int(parts[0][3:]),
        'user': float(parts[1]) / JIFFY,
        'nice': float(parts[2]) / JIFFY,
        'system': float(parts[3]) / JIFFY,
        'idle': float(parts[4]) / JIFFY,
        'iowait': float(parts[5]) / JIFFY,
        'irq': float(parts[6]) / JIFFY,
        'softirq': float(parts[7]) / JIFFY,
      })
  except Exception:
    cloudlog.exception("failed to read /proc/stat")
  return cpu_times


def _mem_info() -> dict[str, int]:
  keys = ["MemTotal:", "MemFree:", "MemAvailable:", "Buffers:", "Cached:", "Active:", "Inactive:", "Shmem:"]
  info: dict[str, int] = dict.fromkeys(keys, 0)
  try:
    with open('/proc/meminfo') as f:
      for line in f:
        parts = line.split()
        if parts and parts[0] in info:
          info[parts[0]] = int(parts[1]) * 1024
  except Exception:
    cloudlog.exception("failed to read /proc/meminfo")
  return info


_STAT_POS = {
  'pid': 1,
  'state': 3,
  'ppid': 4,
  'utime': 14,
  'stime': 15,
  'cutime': 16,
  'cstime': 17,
  'priority': 18,
  'nice': 19,
  'num_threads': 20,
  'starttime': 22,
  'vsize': 23,
  'rss': 24,
  'processor': 39,
}

class ProcStat(TypedDict):
  name: str
  pid: int
  state: str
  ppid: int
  utime: int
  stime: int
  cutime: int
  cstime: int
  priority: int
  nice: int
  num_threads: int
  starttime: int
  vms: int
  rss: int
  processor: int


def _parse_proc_stat(stat: str) -> ProcStat | None:
  open_paren = stat.find('(')
  close_paren = stat.rfind(')')
  if open_paren == -1 or close_paren == -1 or open_paren > close_paren:
    return None
  name = stat[open_paren + 1:close_paren]
  stat = stat[:open_paren] + stat[open_paren:close_paren].replace(' ', '_') + stat[close_paren:]
  parts = stat.split()
  if len(parts) < 52:
    return None
  try:
    return {
      'name': name,
      'pid': int(parts[_STAT_POS['pid'] - 1]),
      'state': parts[_STAT_POS['state'] - 1][0],
      'ppid': int(parts[_STAT_POS['ppid'] - 1]),
      'utime': int(parts[_STAT_POS['utime'] - 1]),
      'stime': int(parts[_STAT_POS['stime'] - 1]),
      'cutime': int(parts[_STAT_POS['cutime'] - 1]),
      'cstime': int(parts[_STAT_POS['cstime'] - 1]),
      'priority': int(parts[_STAT_POS['priority'] - 1]),
      'nice': int(parts[_STAT_POS['nice'] - 1]),
      'num_threads': int(parts[_STAT_POS['num_threads'] - 1]),
      'starttime': int(parts[_STAT_POS['starttime'] - 1]),
      'vms': int(parts[_STAT_POS['vsize'] - 1]),
      'rss': int(parts[_STAT_POS['rss'] - 1]),
      'processor': int(parts[_STAT_POS['processor'] - 1]),
    }
  except Exception:
    cloudlog.exception("failed to parse /proc/<pid>/stat")
    return None

class SmapsData(TypedDict):
  pss: int       # bytes
  pss_anon: int  # bytes
  pss_shmem: int # bytes


_SMAPS_KEYS = {b'Pss:', b'Pss_Anon:', b'Pss_Shmem:'}

# smaps_rollup (kernel 4.14+) is ideal but missing on some BSP kernels;
# fall back to per-VMA smaps (any kernel). Pss_Anon/Pss_Shmem only in 5.x+.
_smaps_path: str | None = None  # auto-detected on first call

# per-VMA smaps is expensive (kernel walks page tables for every VMA).
# cache results and only refresh every N cycles to keep CPU low.
# Refreshes are staggered round-robin over the N cycles: route 63 (2026-12-11)
# showed the old all-at-once refresh as a 53%-of-one-core burst over the 2 s
# message window every 40 s (50 processes with RSS > 5 MB, ~1 s of CPU in one
# message, on core 5 next to the UI and plannerd), against 3.0% for ordinary
# messages. Each process still refreshes every 40 s; only the phase differs.
_smaps_cache: dict[int, SmapsData] = {}
_smaps_slot: dict[int, int] = {}
_smaps_next_slot = 0
_smaps_cycle = 0
_SMAPS_EVERY = 20  # refresh every 20th cycle (40s at 0.5Hz)


def _read_smaps(pid: int) -> SmapsData:
  global _smaps_path
  try:
    if _smaps_path is None:
      _smaps_path = 'smaps_rollup' if os.path.exists(f'/proc/{pid}/smaps_rollup') else 'smaps'

    result: SmapsData = {'pss': 0, 'pss_anon': 0, 'pss_shmem': 0}
    with open(f'/proc/{pid}/{_smaps_path}', 'rb') as f:
      for line in f:
        parts = line.split()
        if len(parts) >= 2 and parts[0] in _SMAPS_KEYS:
          val = int(parts[1]) * 1024  # kB -> bytes
          if parts[0] == b'Pss:':
            result['pss'] += val
          elif parts[0] == b'Pss_Anon:':
            result['pss_anon'] += val
          elif parts[0] == b'Pss_Shmem:':
            result['pss_shmem'] += val
    return result
  except (FileNotFoundError, PermissionError, ProcessLookupError, OSError):
    return {'pss': 0, 'pss_anon': 0, 'pss_shmem': 0}


def _get_smaps_cached(pid: int) -> SmapsData:
  """Return cached smaps data, refreshing every _SMAPS_EVERY cycles on this
  pid's own slot (see above). A pid seen for the first time is read at once."""
  global _smaps_next_slot
  if pid not in _smaps_slot:
    _smaps_slot[pid] = _smaps_next_slot % _SMAPS_EVERY
    _smaps_next_slot += 1
    _smaps_cache[pid] = _read_smaps(pid)
  elif _smaps_cycle == _smaps_slot[pid]:
    _smaps_cache[pid] = _read_smaps(pid)
  return _smaps_cache.get(pid, {'pss': 0, 'pss_anon': 0, 'pss_shmem': 0})


class ProcExtra(TypedDict):
  pid: int
  name: str
  exe: str
  cmdline: list[str]


_proc_cache: dict[int, ProcExtra] = {}


def _get_proc_extra(pid: int, name: str) -> ProcExtra:
  cache: ProcExtra | None = _proc_cache.get(pid)
  if cache is None or cache.get('name') != name:
    exe = ''
    cmdline: list[str] = []
    try:
      exe = os.readlink(f'/proc/{pid}/exe')
    except OSError:
      pass
    try:
      with open(f'/proc/{pid}/cmdline', 'rb') as f:
        cmdline = [c.decode('utf-8', errors='replace') for c in f.read().split(b'\0') if c]
    except OSError:
      pass
    cache = {'pid': pid, 'name': name, 'exe': exe, 'cmdline': cmdline}
    _proc_cache[pid] = cache
  return cache


def _procs() -> list[ProcStat]:
  stats: list[ProcStat] = []
  for pid_str in os.listdir('/proc'):
    if not pid_str.isdigit():
      continue
    try:
      with open(f'/proc/{pid_str}/stat') as f:
        stat = f.read()
      parsed = _parse_proc_stat(stat)
      if parsed is not None:
        stats.append(parsed)
    except OSError:
      continue
  return stats


# Most of /proc is idle kernel threads (494 of 586 entries in a 2026-12-10
# onroad procLog), and serializing + logging all of them at 0.5 Hz is the
# bulk of procLog. Keep the message rate, cpuTimes, mem and every userspace
# process untouched, and thin only kernel threads:
#   - a full snapshot on the first cycle and every _KERNEL_FULL_EVERY cycles
#     (60 s), so cumulative CPU of every kernel thread stays in the log
#   - in between, kernel threads that are always relevant to latency/memory
#     analysis, plus any kernel thread that is new, burned CPU since the last
#     cycle, or is running / in uninterruptible sleep right now
# An idle kernel thread carries no information beyond its cumulative ticks,
# which the full snapshots preserve; one that starts consuming CPU (kworker,
# irq/*, driver threads) reappears in the very next message. If kthreadd is
# not pid 2 (not the case on device), nothing is classified as kernel and
# the old behaviour is kept.
_KERNEL_FULL_EVERY = 30  # cycles; 60 s at 0.5 Hz
_KERNEL_ALWAYS = ('kthreadd', 'kswapd', 'kcompactd', 'khugepaged', 'ksmd', 'oom_reaper',
                  'ksoftirqd/', 'migration/', 'watchdog/', 'cpuhp/', 'idle_inject/',
                  'rcu_', 'rcu/', 'rcuos/', 'rcuop/', 'writeback', 'kblockd', 'kthrotld',
                  'jbd2/', 'mmcqd/', 'kdevtmpfs')
_proc_cycle = 0
_kernel_prev: dict[int, tuple[int, int]] = {}  # pid -> (starttime, utime + stime)


def _thin_kernel_threads(procs: list[ProcStat]) -> list[ProcStat]:
  global _proc_cycle, _kernel_prev
  full = _proc_cycle % _KERNEL_FULL_EVERY == 0
  _proc_cycle += 1

  kept: list[ProcStat] = []
  current: dict[int, tuple[int, int]] = {}
  for r in procs:
    if r['pid'] != 2 and r['ppid'] != 2:  # not kthreadd or its child: userspace
      kept.append(r)
      continue
    ticks = r['utime'] + r['stime']
    current[r['pid']] = (r['starttime'], ticks)
    prev = _kernel_prev.get(r['pid'])
    if (full or prev is None or prev[0] != r['starttime'] or ticks != prev[1]
        or r['state'] in ('R', 'D') or r['name'].startswith(_KERNEL_ALWAYS)):
      kept.append(r)
  _kernel_prev = current
  return kept


def build_proc_log_message(msg) -> None:
  pl = msg.procLog

  procs = _thin_kernel_threads(_procs())
  alive = {r['pid'] for r in procs}
  for cache in (_smaps_cache, _smaps_slot):
    for pid in [pid for pid in cache if pid not in alive]:
      del cache[pid]
  l = pl.init('procs', len(procs))
  for i, r in enumerate(procs):
    proc = l[i]
    proc.pid = r['pid']
    proc.state = ord(r['state'][0])
    proc.ppid = r['ppid']
    proc.cpuUser = r['utime'] / JIFFY
    proc.cpuSystem = r['stime'] / JIFFY
    proc.cpuChildrenUser = r['cutime'] / JIFFY
    proc.cpuChildrenSystem = r['cstime'] / JIFFY
    proc.priority = r['priority']
    proc.nice = r['nice']
    proc.numThreads = r['num_threads']
    proc.startTime = r['starttime'] / JIFFY
    proc.memVms = r['vms']
    proc.memRss = r['rss'] * PAGE_SIZE
    proc.processor = r['processor']
    proc.name = r['name']

    extra = _get_proc_extra(r['pid'], r['name'])
    proc.exe = extra['exe']
    cmdline = proc.init('cmdline', len(extra['cmdline']))
    for j, arg in enumerate(extra['cmdline']):
      cmdline[j] = arg

    # smaps is expensive (kernel walks page tables); skip small processes, use cache
    if r['rss'] * PAGE_SIZE > 5 * 1024 * 1024:
      smaps = _get_smaps_cached(r['pid'])
      proc.memPss = smaps['pss']
      proc.memPssAnon = smaps['pss_anon']
      proc.memPssShmem = smaps['pss_shmem']

  cpu_times = _cpu_times()
  cpu_list = pl.init('cpuTimes', len(cpu_times))
  for i, ct in enumerate(cpu_times):
    cpu = cpu_list[i]
    cpu.cpuNum = ct['cpuNum']
    cpu.user = ct['user']
    cpu.nice = ct['nice']
    cpu.system = ct['system']
    cpu.idle = ct['idle']
    cpu.iowait = ct['iowait']
    cpu.irq = ct['irq']
    cpu.softirq = ct['softirq']

  mem_info = _mem_info()
  pl.mem.total = mem_info["MemTotal:"]
  pl.mem.free = mem_info["MemFree:"]
  pl.mem.available = mem_info["MemAvailable:"]
  pl.mem.buffers = mem_info["Buffers:"]
  pl.mem.cached = mem_info["Cached:"]
  pl.mem.active = mem_info["Active:"]
  pl.mem.inactive = mem_info["Inactive:"]
  pl.mem.shared = mem_info["Shmem:"]

  global _smaps_cycle
  _smaps_cycle = (_smaps_cycle + 1) % _SMAPS_EVERY


def main() -> NoReturn:
  # Diagnostics only, 0.5 Hz, no realtime priority: keep it off the control
  # and UI cores. Unpinned, it sat on core 5 in 554 of 600 route-63 samples
  # (core 4 in 33 more) and its smaps bursts filled that core (p95 98%),
  # competing for cache/memory bandwidth with the UI and plannerd. Same
  # little-core set athenad and uploader already use.
  try:
    set_core_affinity([0, 1, 2, 3])
  except (OSError, ValueError):
    # diagnostics must never die for a pinning failure: losing procLog
    # would cost more than running unpinned (2026-12-11 crew review)
    cloudlog.exception("proclogd: set_core_affinity failed, running unpinned")
  pm = messaging.PubMaster(['procLog'])
  rk = Ratekeeper(0.5)
  while True:
    msg = messaging.new_message('procLog', valid=True)
    build_proc_log_message(msg)
    pm.send('procLog', msg)
    rk.keep_time()


if __name__ == '__main__':
  main()
