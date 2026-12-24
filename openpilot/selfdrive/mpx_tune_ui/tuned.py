# Muse Pilot X tuning UI (2026-12-24): phone browser big +/- buttons
# over Tailscale. Values clamped to safe ranges in mpx_tune, so changes
# can never widen a safety limit. Writes Params MpxTune<Key>;
# controlsd picks values up within ~1 s.
import json
from http.server import BaseHTTPRequestHandler, HTTPServer
from urllib.parse import urlparse, parse_qs

from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.mpx_tune import TUNABLES, tune

PORT = 8899

PAGE = """<!doctype html><html lang=ja><head><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1">
<title>Muse Pilot X Tuning</title>
<style>body{font-family:sans-serif;margin:12px;background:#111;color:#eee}
.row{margin:14px 0;border-bottom:1px solid #333;padding-bottom:10px}
label{display:block;font-size:15px;margin-bottom:8px}
.val{font-weight:bold;color:#7fd;font-size:20px}
.btns{display:flex;gap:10px}
button{flex:1;padding:22px 0;font-size:28px;border-radius:12px;border:0;background:#2a4;color:#fff}
button.minus{background:#a42}
button.reset{background:#444;font-size:16px;padding:14px 0;width:100%}</style></head>
<body><h2>Muse Pilot X Tuning</h2>
<div id=rows></div>
<button class=reset onclick=resetAll()>Drive+9既定に戻す</button>
<script>
let T={};
async function load(){T=await(await fetch('/api')).json();render()}
function render(){let h='';for(let k in T){let t=T[k];
h+='<div class=row><label>'+t.label+' <span class=val id=v_'+k+'>'+Number(t.value).toFixed(4)+'</span> (既定 '+t.default+')</label>'
+'<div class=btns><button class=minus onclick="step(\\''+k+'\\',-1)">−</button>'
+'<button onclick="step(\\''+k+'\\',1)">＋</button></div></div>'}
document.getElementById('rows').innerHTML=h}
async function step(k,dir){let t=T[k];let s=(t.max-t.min)/40;
let v=Math.min(t.max,Math.max(t.min,t.value+dir*s));t.value=v;
document.getElementById('v_'+k).textContent=v.toFixed(4);
await fetch('/set?k='+k+'&v='+v)}
async function resetAll(){await fetch('/reset');load()}
load();
</script></body></html>"""


class Handler(BaseHTTPRequestHandler):
  def log_message(self, *a):
    pass

  def _send(self, body, ctype="text/html; charset=utf-8"):
    data = body.encode()
    self.send_response(200)
    self.send_header("Content-Type", ctype)
    self.send_header("Content-Length", str(len(data)))
    self.end_headers()
    self.wfile.write(data)

  def do_GET(self):
    u = urlparse(self.path)
    q = parse_qs(u.query)
    params = Params()
    if u.path == "/api":
      out = {k: {"value": tune(k), "default": d, "min": lo, "max": hi, "label": label}
             for k, (d, lo, hi, label) in TUNABLES.items()}
      self._send(json.dumps(out), "application/json")
    elif u.path == "/set":
      k = q.get("k", [""])[0]
      if k in TUNABLES:
        d, lo, hi, _ = TUNABLES[k]
        v = min(hi, max(lo, float(q.get("v", [d])[0])))
        params.put("MpxTune" + k, str(v))
      self._send("ok", "text/plain")
    elif u.path == "/reset":
      for k in TUNABLES:
        params.remove("MpxTune" + k)
      self._send("ok", "text/plain")
    else:
      self._send(PAGE)


def main():
  HTTPServer(("0.0.0.0", PORT), Handler).serve_forever()


if __name__ == "__main__":
  main()
