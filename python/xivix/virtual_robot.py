"""A virtual XIVIX: physics + the real control core, connected to the cloud exactly like the ESP32 firmware.

  python -m xivix.virtual_robot --config robot.json [--size mini] [--demo] [--wear l_knee]
robot.json is the document returned by POST /api/v1/robots."""
import argparse, json, os, queue, ssl, tempfile, time
import numpy as np
import paho.mqtt.client as mqtt
from .sim import Sim
from .core import GESTURES, SKILLS


def telemetry(s: Sim, ts=None):
    o = s.ctl.o; q = s.ctl.s; v = s.vbat / s.cells; r = [float(x) for x in s.rpy]
    pct = float(np.interp(v, [3.10, 3.45, 3.60, 3.70, 3.80, 3.95, 4.15], [0, 8, 25, 45, 60, 80, 100]))
    R = lambda a, n: [round(float(x), n) for x in a]
    return dict(v=1, ts=ts or int(time.time() * 1000), state=s.ctl.state, faults=int(o.faults), bat=int(pct), vbat=round(s.vbat, 2), ibat=round(s.i_bat, 2), rpy=R(r, 3),
                foot=R([sum(q.force[:4]), sum(q.force[4:])], 1), alt=round(s.ctl.extra[0], 3), hold=int(s.ctl.extra[2] > 0), vx=round(float(np.hypot(*s.d.qvel[:2])), 3) if s.ctl.state in ("walk", "run") else round(s.ctl.extra[1], 3), steps=0, falls=0, tof=2000, rssi=-52,
                q=R(q.q, 3), load=R(s.tau / s.stall, 2), temp=[int(t) for t in s.temp], drag=R(s.ctl.drag, 3))


class Virtual:
    def __init__(self, conf, size="mini", wear=None, seed=0):
        self.sim = Sim(size, seed=seed); self.inbox = queue.Queue(); self.base = f"xivix/v1/{conf['robot_id']}/"; self.up = False
        if wear: self.sim.extra_friction[[j.name for j in self.sim.r.joints].index(wear)] = 0.25 * self.sim.stall[3]
        c = self.c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=conf["robot_id"]); c.username_pw_set(conf["mqtt_user"], conf["mqtt_password"])
        with tempfile.NamedTemporaryFile("w", suffix=".pem", delete=False) as f: f.write(conf["ca_pem"])
        c.tls_set(f.name, tls_version=ssl.PROTOCOL_TLS_CLIENT); os.unlink(f.name)
        c.will_set(self.base + "status", '{"online":false}', 1, True); c.on_connect = self._on; c.on_disconnect = lambda *a: setattr(self, "up", False); c.on_message = lambda c, u, m: self.inbox.put((m.topic, m.payload))
        host, port = conf["mqtt_uri"].removeprefix("mqtts://").split(":"); c.connect(host, int(port), 15); c.loop_start()

    def _on(self, c, u, f, rc, p):
        if rc.is_failure: print("refused", rc); return
        self.up = True; c.subscribe([(self.base + "cmd", 1), (self.base + "ota", 1)]); c.publish(self.base + "status", '{"online":true,"fw":"1.0.0-sim"}', 1, True)

    def command(self, raw):
        d = json.loads(raw); k = d["cmd"]; ok, why = False, ""
        if k not in ("stop", "estop") and abs(time.time() * 1000 - d["ts"]) > 3000: why = "expired"
        elif k == "walk": ok = self.sim.ctl.command("walk", d["vx"], d["vy"], d["wz"])
        elif k == "run": ok = self.sim.ctl.command("run", d["vx"], 0, d["wz"])
        elif k == "jump": ok = d["name"] in SKILLS[:5] and self.sim.ctl.command("jump", d["name"])
        elif k in ("pick", "place"): ok = self.sim.ctl.command(k, d["width"] / 2, d["height"])
        elif k == "autoup": ok = self.sim.ctl.command("auto_up", d["on"])
        elif k == "getup": ok = self.sim.ctl.command("getup")
        elif k == "head": ok = self.sim.ctl.command("head", d["yaw"], d["pitch"])
        elif k == "gesture": ok = d["name"] in GESTURES and self.sim.ctl.command("gesture", d["name"])
        else:
            if k == "clear" and self.sim.ctl.state in ("fallen", "fault", "estop") and not self.sim.upright: self.sim.put_on_stand()
            ok = self.sim.ctl.command(k)
        self.c.publish(self.base + "ack", json.dumps(dict(id=d["id"], ok=bool(ok), reason="" if ok else why or "refused")), 1)

    def run(self, seconds=None, demo=False, realtime=True):
        t0, n, last, keep = time.time(), 0, None, 0
        plan = iter([(3, "stand"), (7, "gesture ayubowan"), (13, "walk"), (30, "stop"), (34, "gesture wave"), (38, "gesture dance"), (45, "walk"), (75, "stop")] * 1) if demo else iter(()); nxt = next(plan, None); walking = False; off = 0
        while seconds is None or time.time() - t0 < seconds:
            while not self.inbox.empty():
                t, raw = self.inbox.get()
                if t.endswith("cmd"):
                    nxt, walking = None, False                       # someone took over: the demo steps aside
                    try: self.command(raw)
                    except (KeyError, ValueError, TypeError): pass
            el = time.time() - t0 - off
            if nxt and el > nxt[0]:
                a = nxt[1].split(); walking = a[0] == "walk"
                if not walking: self.sim.ctl.command(*a)
                nxt = next(plan, None)
                if nxt is None: plan = iter([(13, "walk"), (40, "stop"), (44, "gesture wave")]); off += el - 10; nxt = next(plan)
            if walking and time.time() - keep > .4: self.sim.ctl.command("walk", 0.06, 0, 0.12); keep = time.time()
            m = 25 if self.sim.ctl.state in ("jump", "run", "getup") else 50          # 100 ms of robot time, 50 ms in fast motion
            for _ in range(m): self.sim.step()
            tel = telemetry(self.sim); self.c.publish(self.base + "telemetry", json.dumps(tel), 0)
            if (tel["state"], tel["faults"]) != last: last = (tel["state"], tel["faults"]); self.c.publish(self.base + "event", json.dumps(dict(ts=tel["ts"], type="state", detail=f"{last[0]}:{last[1]}")), 1)
            n += m / 50
            if realtime: time.sleep(max(0, t0 + n * .1 - time.time()))
        self.c.publish(self.base + "status", '{"online":false}', 1, True); time.sleep(.3); self.c.loop_stop(); self.c.disconnect(); return n


if __name__ == "__main__":
    a = argparse.ArgumentParser(); a.add_argument("--config", required=True); a.add_argument("--size", default="mini"); a.add_argument("--demo", action="store_true"); a.add_argument("--wear"); a.add_argument("--seconds", type=float); x = a.parse_args()
    Virtual(json.load(open(x.config)), x.size, x.wear).run(x.seconds, x.demo)
