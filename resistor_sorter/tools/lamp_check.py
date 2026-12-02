#!/usr/bin/env python3
"""Lamp positioning helper: the camera's latest frame next to a reference frame from the
calibrated setup, with brightness numbers to match. Reads snapshots/latest.jpg, which
live_view.py keeps fresh (turn its live snapshots on: GET localhost:8790/live?on=1).

Usage: python tools/lamp_check.py [--http 8791] [--ref snapshots/moving/pass68k_good/m03.jpg]
"""
import argparse
import json
import os
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LATEST = os.path.join(ROOT, "snapshots", "latest.jpg")


def brightness(path):
    img = cv2.imread(path)
    if img is None:
        return None
    L = cv2.cvtColor(img, cv2.COLOR_BGR2LAB)[:, :, 0].astype(float)
    h = L.shape[0]
    rows = [float(np.median(L[i * h // 3:(i + 1) * h // 3])) for i in range(3)]  # top/middle/bottom
    return {"median": float(np.median(L)), "p95": float(np.percentile(L, 95)), "rows": rows}


PAGE = """<!doctype html><html><head><meta charset="utf-8"><title>Lamp check</title>
<style>
:root{color-scheme:dark}body{margin:0;background:#111;color:#ddd;font:15px -apple-system,system-ui,sans-serif}
main{padding:16px;display:flex;flex-direction:column;gap:12px}
.row{display:flex;flex-wrap:wrap;gap:16px}
figure{margin:0}img{width:480px;max-width:100%;image-rendering:pixelated;border:1px solid #333;background:#000}
figcaption{color:#999;font-size:13px;margin-top:4px}
table{border-collapse:collapse}td,th{padding:4px 12px;border-bottom:1px solid #333;text-align:right}
th{text-align:left;color:#999;font-weight:normal}
.ok{color:#6d6}.low{color:#f88}.high{color:#fc6}
</style></head><body><main>
<div class="row">
 <figure><img id="now"><figcaption>Camera now (updates about once a second)</figcaption></figure>
 <figure><img src="/ref.jpg"><figcaption>Reference: the setup the colours were calibrated in</figcaption></figure>
</div>
<table><tr><th></th><th>now</th><th>target</th></tr>
 <tr><th>belt (median)</th><td id="m"></td><td id="tm"></td></tr>
 <tr><th>highlights (top 5 %)</th><td id="p"></td><td id="tp"></td></tr>
 <tr><th>top / middle / bottom</th><td id="r"></td><td id="tr"></td></tr></table>
<div id="msg"></div>
</main><script>
function cls(v,t){return v<t*0.8?'low':v>t*1.25?'high':'ok'}
async function tick(){
 try{const j=await (await fetch('/stats')).json();
  document.getElementById('now').src='/now.jpg?'+Date.now();
  const n=j.now,r=j.ref;
  if(n){
   const m=document.getElementById('m');m.textContent=n.median.toFixed(0);m.className=cls(n.median,r.median);
   const p=document.getElementById('p');p.textContent=n.p95.toFixed(0);p.className=cls(n.p95,r.p95);
   document.getElementById('r').textContent=n.rows.map(x=>x.toFixed(0)).join(' / ');
   const ok=cls(n.median,r.median)=='ok'&&cls(n.p95,r.p95)=='ok';
   document.getElementById('msg').innerHTML=ok?'<span class="ok">Close to the calibrated light.</span>':
    (n.p95<r.p95?'<span class="low">Too dark: bring the lamp closer or aim it at the belt under the camera.</span>':
     '<span class="high">Too bright: move the lamp back a little.</span>');
  }
  document.getElementById('tm').textContent=r.median.toFixed(0);
  document.getElementById('tp').textContent=r.p95.toFixed(0);
  document.getElementById('tr').textContent=r.rows.map(x=>x.toFixed(0)).join(' / ');
 }catch(e){}
 setTimeout(tick,1000)}
tick();
</script></body></html>"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--http", type=int, default=8791)
    ap.add_argument("--ref", default=os.path.join(ROOT, "snapshots", "moving", "pass68k_good", "m03.jpg"))
    a = ap.parse_args()
    ref = brightness(a.ref)

    class H(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send(self, body, ctype):
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split("?")[0]
            if path == "/":
                self.send(PAGE.encode(), "text/html; charset=utf-8")
            elif path in ("/now.jpg", "/ref.jpg"):
                f = LATEST if path == "/now.jpg" else a.ref
                try:
                    with open(f, "rb") as fh:
                        self.send(fh.read(), "image/jpeg")
                except OSError:
                    self.send_error(404)
            elif path == "/stats":
                self.send(json.dumps({"now": brightness(LATEST), "ref": ref}).encode(), "application/json")
            else:
                self.send_error(404)

    print(f"Lamp check on http://localhost:{a.http}", flush=True)
    ThreadingHTTPServer(("127.0.0.1", a.http), H).serve_forever()


if __name__ == "__main__":
    main()
