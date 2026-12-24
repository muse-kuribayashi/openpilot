# Muse Pilot X tuning UI (2026-12-24): phone browser big +/- buttons
# over Tailscale. Zero SubMaster subscriptions (cereal 16-reader cap untouched).
# Drive+14: H1 lateral keys hidden, Slot A/B presets, append-only history JSONL,
# and 400 ms per-key debounce to avoid accidental double-tap jumps.
import json
import os
import time
from datetime import datetime, timezone, timedelta
from http.server import BaseHTTPRequestHandler, HTTPServer
from urllib.parse import urlparse, parse_qs

from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.mpx_tune import ACTIVE_UI_KEYS, STEP_SIZES, TUNABLES, active_snapshot_hash, tune

PORT = 8899
DEBOUNCE_S = 0.40
DATA_DIR = os.environ.get("MPX_TUNE_DATA_DIR", "/data")
PRESET_DIR = os.path.join(DATA_DIR, "mpxtune_presets")
HISTORY_PATH = os.path.join(DATA_DIR, "mpxtune_history.jsonl")
JST = timezone(timedelta(hours=9))

_last_set_t = {}

PAGE = """<!doctype html><html lang=ja><head><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1">
<title>Muse Pilot X Tuning</title>
<style>body{font-family:sans-serif;margin:12px;background:#111;color:#eee}
.bar{display:flex;gap:8px;margin-bottom:12px}
.bar button{flex:1;padding:12px 0;font-size:14px;border-radius:10px;border:0;background:#357;color:#fff}
.bar button.base{background:#444}
.bar button.save{background:#464}
.row{margin:14px 0;border-bottom:1px solid #333;padding-bottom:10px}
label{display:block;font-size:15px;margin-bottom:8px}
.val{font-weight:bold;color:#7fd;font-size:20px}
.btns{display:flex;gap:10px}
button{flex:1;padding:22px 0;font-size:28px;border-radius:12px;border:0;background:#2a4;color:#fff}
button.minus{background:#a42}
.note{font-size:12px;color:#999;margin-top:12px}</style></head>
<body><h2>Muse Pilot X Tuning (縦専用 / H1)</h2>
<div class=bar>
  <button class=base onclick="call('/reset')">Baseline</button>
  <button onclick="call('/preset/load?slot=A')">Slot A</button>
  <button onclick="call('/preset/load?slot=B')">Slot B</button>
</div>
<div class=bar>
  <button class=save onclick="call('/preset/save?slot=A')">Aへ保存</button>
  <button class=save onclick="call('/preset/save?slot=B')">Bへ保存</button>
</div>
<div id=rows></div>
<div class=note>横系キーは H1 バイパス中のため非表示（誤操作防止）。</div>
<script>
let T={};
async function load(){const d=await(await fetch('/api')).json();T=d.active;render()}
function render(){let h='';for(let k in T){let t=T[k];
h+='<div class=row><label>'+t.label+' <span class=val id=v_'+k+'>'+Number(t.value).toFixed(3)+'</span> (既定 '+t.default+')</label>'
+'<div class=btns><button class=minus onclick="step(\\''+k+'\\',-1)">−</button>'
+'<button onclick="step(\\''+k+'\\',1)">＋</button></div></div>'}
document.getElementById('rows').innerHTML=h}
async function step(k,dir){let t=T[k];let s=t.step;
let v=Math.min(t.max,Math.max(t.min,Math.round((t.value+dir*s)*10000)/10000));
const r=await fetch('/set?k='+k+'&v='+v);
if(r.ok){t.value=v;document.getElementById('v_'+k).textContent=v.toFixed(3)}}
async function call(u){await fetch(u);load()}
load();
</script></body></html>"""


def _append_history(action, slot="", key="", old=None, new=None, params=None):
  try:
    os.makedirs(DATA_DIR, exist_ok=True)
    vals = {k: round(float(params.get("MpxTune" + k) or TUNABLES[k][0]), 4) for k in ACTIVE_UI_KEYS} if params else {}
    rec = {
      "ts_wall": datetime.now(JST).isoformat(timespec="seconds"),
      "ts_mono_ns": time.monotonic_ns(),
      "action": action,
      "slot": slot,
      "key": key,
      "old": old,
      "new": new,
      "hash": active_snapshot_hash(vals) if vals else "",
    }
    with open(HISTORY_PATH, "a") as f:
      f.write(json.dumps(rec, ensure_ascii=False) + "\n")
  except Exception:
    pass


def _preset_path(slot):
  return os.path.join(PRESET_DIR, f"slot_{slot.lower()}.json")


def _atomic_write_json(path, data):
  os.makedirs(os.path.dirname(path), exist_ok=True)
  tmp = path + ".tmp"
  with open(tmp, "w") as f:
    json.dump(data, f, ensure_ascii=False, sort_keys=True)
  os.replace(tmp, path)


def handle_request(path, query, params=None, now=None):
  """Pure handler returning (status, body, content_type) for easy unit testing."""
  p = params if params is not None else Params()
  t_now = time.monotonic() if now is None else now
  q = parse_qs(query)

  if path == "/api":
    active = {
      k: {
        "value": tune(k),
        "default": TUNABLES[k][0],
        "min": TUNABLES[k][1],
        "max": TUNABLES[k][2],
        "step": STEP_SIZES.get(k, (TUNABLES[k][2] - TUNABLES[k][1]) / 20.0),
        "label": TUNABLES[k][3],
      }
      for k in ACTIVE_UI_KEYS
    }
    hidden = [k for k in TUNABLES if k not in ACTIVE_UI_KEYS]
    return 200, json.dumps({"active": active, "hidden_lateral": hidden}), "application/json"

  if path == "/set":
    k = q.get("k", [""])[0]
    if k not in ACTIVE_UI_KEYS:
      return 400, "inactive_or_unknown_key", "text/plain"
    if t_now - _last_set_t.get(k, -1e9) < DEBOUNCE_S:
      return 429, "debounced", "text/plain"
    _last_set_t[k] = t_now
    d, lo, hi, _ = TUNABLES[k]
    raw_old = p.get("MpxTune" + k)
    old = float(raw_old) if raw_old else d
    v = min(hi, max(lo, float(q.get("v", [d])[0])))
    p.put("MpxTune" + k, str(v))
    _append_history("step", key=k, old=old, new=v, params=p)
    return 200, "ok", "text/plain"

  if path == "/preset/save":
    slot = q.get("slot", [""])[0].upper()
    if slot not in ("A", "B"):
      return 400, "invalid_slot", "text/plain"
    vals = {}
    for k in ACTIVE_UI_KEYS:
      d, lo, hi, _ = TUNABLES[k]
      raw = p.get("MpxTune" + k)
      vals[k] = min(hi, max(lo, float(raw) if raw else d))
    _atomic_write_json(_preset_path(slot), {"slot": slot, "values": vals})
    _append_history("preset_save", slot=slot, params=p)
    return 200, "ok", "text/plain"

  if path == "/preset/load":
    slot = q.get("slot", [""])[0].upper()
    if slot not in ("A", "B"):
      return 400, "invalid_slot", "text/plain"
    pp = _preset_path(slot)
    if not os.path.exists(pp):
      return 404, "preset_missing", "text/plain"
    with open(pp) as f:
      vals = json.load(f).get("values", {})
    for k in ACTIVE_UI_KEYS:
      if k in vals:
        _, lo, hi, _ = TUNABLES[k]
        p.put("MpxTune" + k, str(min(hi, max(lo, float(vals[k])))))
    _append_history("preset_load", slot=slot, params=p)
    return 200, "ok", "text/plain"

  if path == "/reset":
    for k in ACTIVE_UI_KEYS:
      p.remove("MpxTune" + k)
    _append_history("reset", slot="Baseline", params=p)
    return 200, "ok", "text/plain"

  return 200, PAGE, "text/html; charset=utf-8"


class Handler(BaseHTTPRequestHandler):
  def log_message(self, *a):
    pass

  def do_GET(self):
    u = urlparse(self.path)
    code, body, ctype = handle_request(u.path, u.query)
    data = body.encode()
    self.send_response(code)
    self.send_header("Content-Type", ctype)
    self.send_header("Content-Length", str(len(data)))
    self.end_headers()
    self.wfile.write(data)


def main():
  HTTPServer(("0.0.0.0", PORT), Handler).serve_forever()


if __name__ == "__main__":
  main()
