#!/usr/bin/env python3
"""Runs the whole system on one machine without Docker: database, TLS broker, API, virtual robots, dashboard.
Needs postgresql, mosquitto, openssl and node. Everything is temporary.   python tools/demo.py [--port 5173]"""
import argparse, json, os, subprocess, sys, tempfile, threading, time
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]; sys.path[:0] = [str(ROOT / "cloud/api/tests"), str(ROOT / "python")]
from conftest import PW, Stack
a = argparse.ArgumentParser(); a.add_argument("--port", type=int, default=5173); a.add_argument("--info"); x = a.parse_args()
import signal; signal.signal(signal.SIGTERM, lambda *a: (_ for _ in ()).throw(KeyboardInterrupt()))
s = Stack(tempfile.mkdtemp(prefix="xivix-demo-")); procs = []
try:
    for name, site, size, extra in (("Lobby Mini", "Colombo showroom", "mini", ["--demo"]), ("STEM Lab Junior", "Kandy", "junior", ["--demo"])):
        c = s.admin.post("/robots", json=dict(name=name, site=site, size=size)).json(); f = s.d / f"{c['robot_id']}.json"; f.write_text(json.dumps(c))
        procs.append(subprocess.Popen([sys.executable, "-m", "xivix.virtual_robot", "--config", str(f), "--size", size, *extra], cwd=ROOT / "python"))
    s.admin.post("/robots", json=dict(name="Concept Human", site="R&D", size="human"))
    procs.append(subprocess.Popen(["node", "node_modules/vite/bin/vite.js", "preview", "--port", str(x.port), "--strictPort"], cwd=ROOT / "dashboard", env={**os.environ, "XIVIX_API": f"http://127.0.0.1:{s.port}"}))
    print(f"\nDashboard  http://localhost:{x.port}\nSign in    admin@test.lk / {PW}   (throw-away demo account)\nCtrl+C to stop", flush=True)
    if x.info: Path(x.info).write_text(json.dumps(dict(api=s.url, dir=str(s.d))))
    while True: time.sleep(1)
except KeyboardInterrupt: pass
finally:
    for p in procs: p.terminate()
    s.close()
