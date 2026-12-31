"""MQTT side: ingest telemetry, raise alerts, send commands, manage device credentials, feed live viewers."""
import asyncio, json, logging, queue, ssl, threading, time, uuid
from datetime import datetime, timedelta, timezone
import paho.mqtt.client as mqtt
from psycopg.types.json import Json
from maintenance.model import HealthModel
from . import config, db
log = logging.getLogger("hub"); ROOT = "xivix/v1/"
FAULTS = ["overcurrent", "overtemperature", "battery_low", "battery_empty", "imu", "joint_lost", "fall", "estop", "command_timeout", "temperature_warning"]
SEVERE = {"overcurrent": "critical", "overtemperature": "critical", "battery_low": "warning", "battery_empty": "critical", "imu": "critical", "joint_lost": "critical", "fall": "critical", "estop": "critical", "command_timeout": "info", "temperature_warning": "warning"}


def ts(ms): return datetime.fromtimestamp(ms / 1000, timezone.utc)


def valid(d):
    """Accept only well-formed telemetry; a robot is a remote device and its data is not trusted."""
    num = lambda v: isinstance(v, (int, float)) and not isinstance(v, bool) and v == v and abs(v) < 1e13
    return isinstance(d, dict) and all(num(d.get(k)) for k in ("ts", "faults", "bat", "vbat", "ibat", "vx", "steps")) and all(num(d.get(k, 0)) for k in ("alt", "hold")) and isinstance(d.get("state"), str) and len(d["state"]) < 16 \
        and all(isinstance(d.get(k), list) and len(d[k]) == n and all(num(v) and abs(v) < 1e4 for v in d[k]) for k, n in (("rpy", 3), ("foot", 2), ("q", 24), ("load", 24), ("temp", 24), ("drag", 24)))


class Hub:
    def __init__(self):
        self.q = queue.Queue(20000); self.subs = set(); self.loop = None; self.wait = {}; self.ctl = queue.Queue(); self.lock = threading.Lock()
        self.state, self.last_saved, self.seen, self.win, self.models, self.fault_bits = {}, {}, {}, {}, {}, {}
        self.stats = dict(received=0, stored=0, rejected=0, dropped=0); self.stop = threading.Event()
        c = self.c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="xivix-api-" + uuid.uuid4().hex[:6])
        c.username_pw_set(config.MQTT_USER, config.MQTT_PASSWORD); c.tls_set(config.MQTT_CA, tls_version=ssl.PROTOCOL_TLS_CLIENT)
        c.on_connect, c.on_message = self._connected, self._message; c.reconnect_delay_set(1, 20)

    def start(self, loop):
        self.loop = loop; self.c.connect_async(config.MQTT_HOST, config.MQTT_PORT, 30); self.c.loop_start()
        self.threads = [threading.Thread(target=f, daemon=True) for f in (self._ingest, self._watch)]
        for t in self.threads: t.start()

    def close(self): self.stop.set(); self.c.loop_stop(); self.c.disconnect()

    def _connected(self, c, u, f, rc, p):
        if rc.is_failure: log.error("broker refused us: %s", rc); return
        c.subscribe([(ROOT + "+/" + t, 1 if t != "telemetry" else 0) for t in ("telemetry", "backlog", "event", "ack", "status")] + [("$CONTROL/dynamic-security/v1/response", 1)]); log.info("broker connected")
        threading.Thread(target=self._grant, daemon=True).start()

    def _message(self, c, u, m):
        if m.topic.startswith("$CONTROL"): self.ctl.put(m.payload); return
        try: self.q.put_nowait((m.topic, m.payload, time.time()))
        except queue.Full: self.stats["dropped"] += 1

    def _grant(self):
        """The admin role of the security plugin may not publish to robot topics until we allow it."""
        try: self._dynsec(*[dict(command="addRoleACL", rolename="admin", acltype="publishClientSend", topic=ROOT + "+/" + k, allow=True) for k in ("cmd", "ota")])
        except Exception as e: log.error("could not set broker permissions: %r", e)

    # ---- credentials: each robot may only use its own topics
    def _dynsec(self, *cmds):
        with self.lock:
            while not self.ctl.empty(): self.ctl.get_nowait()
            self.c.publish("$CONTROL/dynamic-security/v1", json.dumps(dict(commands=list(cmds))), 1)
            r = json.loads(self.ctl.get(timeout=8))["responses"]
            bad = [x for x in r if x.get("error") and "already" not in x["error"].lower() and "not found" not in x["error"].lower()]
            if bad: raise RuntimeError(str(bad))

    def add_device(self, rid, secret):
        t = f"{ROOT}{rid}/"; pub = [dict(acltype="publishClientSend", topic=t + k, allow=True) for k in ("telemetry", "backlog", "event", "ack", "status")]
        sub = [dict(acltype="subscribeLiteral", topic=t + k, allow=True) for k in ("cmd", "ota")] + [dict(acltype="publishClientReceive", topic=t + k, allow=True) for k in ("cmd", "ota")]
        self._dynsec(dict(command="createRole", rolename=rid, acls=pub + sub), dict(command="createClient", username=rid, password=secret, clientid=rid, roles=[dict(rolename=rid)]))

    def remove_device(self, rid): self._dynsec(dict(command="deleteClient", username=rid), dict(command="deleteRole", rolename=rid))

    # ---- commands
    async def command(self, rid, body, who):
        cid = str(uuid.uuid4()); f = asyncio.get_running_loop().create_future(); self.wait[cid] = f
        keep = body["cmd"] not in ("walk", "run")                                 # walking repeats several times a second; log only the start
        if keep: db.q("INSERT INTO commands(id,robot,who,body) VALUES(%s,%s,%s,%s)", cid, rid, who, Json(body))
        self.c.publish(f"{ROOT}{rid}/cmd", json.dumps(dict(body, id=cid, ts=int(time.time() * 1000))), 1)
        try: r = await asyncio.wait_for(f, 3)
        except asyncio.TimeoutError: r = dict(ok=False, reason="no answer from the robot")
        finally: self.wait.pop(cid, None)
        if keep: db.q("UPDATE commands SET ok=%s,reason=%s WHERE id=%s", r["ok"], r["reason"], cid)
        return dict(id=cid, **r)

    def ota(self, rid, m): self.c.publish(f"{ROOT}{rid}/ota", json.dumps(m), 1)

    # ---- alerts
    def alert(self, rid, code, sev, detail=""):
        if db.q("INSERT INTO alerts(robot,code,severity,detail) VALUES(%s,%s,%s,%s) ON CONFLICT DO NOTHING RETURNING id", rid, code, sev, detail): self.emit(dict(kind="alert", robot=rid, code=code, severity=sev, detail=detail))

    def clear(self, rid, code):
        if db.q("UPDATE alerts SET closed=now() WHERE robot=%s AND code=%s AND closed IS NULL RETURNING id", rid, code): self.emit(dict(kind="alert_closed", robot=rid, code=code))

    def emit(self, m):
        def put():
            for q_ in list(self.subs):
                if q_.qsize() < 200: q_.put_nowait(m)
        if self.loop and not self.loop.is_closed(): self.loop.call_soon_threadsafe(put)

    # ---- ingest thread
    def _ingest(self):
        while not self.stop.is_set():
            try: topic, raw, at = self.q.get(timeout=.5)
            except queue.Empty: continue
            try: self._handle(topic, raw, at)
            except Exception: self.stats["rejected"] += 1; log.exception("bad message on %s", topic)

    def _handle(self, topic, raw, at):
        _, _, rid, kind = topic.split("/"); d = json.loads(raw)
        if kind in ("telemetry", "backlog"):
            self.stats["received"] += 1
            if not valid(d): self.stats["rejected"] += 1; return
            live = kind == "telemetry"
            if live:
                self.emit(dict(kind="telemetry", robot=rid, data=d, received=int(at * 1000)))
                first = rid not in self.seen or at - self.seen[rid] > config.OFFLINE_AFTER; self.seen[rid] = at
                self._faults(rid, int(d["faults"]))
                if first: self.clear(rid, "offline"); db.q("UPDATE robots SET online=true WHERE id=%s", rid)
                self._health(rid, d)
                same = self.state.get(rid) == (d["state"], d["faults"]); self.state[rid] = (d["state"], d["faults"])
                if same and at - self.last_saved.get(rid, 0) < 0.95: return  # 1 Hz history plus every state change, 10 Hz live
                self.last_saved[rid] = at; db.q("UPDATE robots SET last=%s,last_seen=to_timestamp(%s) WHERE id=%s", Json(d), at, rid)
            r = d["rpy"]
            db.q("INSERT INTO telemetry VALUES(%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s) ON CONFLICT DO NOTHING", ts(d["ts"]), rid, d["state"], int(d["faults"]), int(d["bat"]), d["vbat"], d["ibat"], *r, d["vx"], int(d["steps"]), int(d.get("rssi", 0)), d["q"], d["load"], [int(x) for x in d["temp"]])
            self.stats["stored"] += 1
        elif kind == "event": db.q("INSERT INTO events(ts,robot,type,detail) VALUES(%s,%s,%s,%s)", ts(d["ts"]), rid, str(d["type"])[:40], str(d["detail"])[:200]); self.emit(dict(kind="event", robot=rid, type=str(d["type"])[:40], detail=str(d["detail"])[:200]))
        elif kind == "ack":
            f = self.wait.get(d.get("id"))
            if f: self.loop.call_soon_threadsafe(lambda: f.done() or f.set_result(dict(ok=bool(d["ok"]), reason=str(d.get("reason", ""))[:80])))
        elif kind == "status":
            on = bool(d.get("online")); db.q("UPDATE robots SET online=%s,fw=COALESCE(%s,fw) WHERE id=%s", on, d.get("fw"), rid)
            if on: self.clear(rid, "offline")
            else: self.alert(rid, "offline", "warning", "connection lost")
            self.emit(dict(kind="status", robot=rid, online=on))

    def _faults(self, rid, bits):
        old = self.fault_bits.get(rid); self.fault_bits[rid] = bits
        if old == bits: return
        for i, n in enumerate(FAULTS):
            if bits >> i & 1: self.alert(rid, n, SEVERE[n])
            else: self.clear(rid, n)

    def _health(self, rid, d):
        if d["state"] != "walk": return
        w = self.win.setdefault(rid, dict(t=d["ts"], drag=[], temp=[])); w["drag"].append(d["drag"]); w["temp"].append(d["temp"])
        if len(w["drag"]) < 300: return                                      # 30 s of walking at 10 Hz
        self.win.pop(rid); m = self.models.get(rid)
        if not m: r = db.one("SELECT model FROM robots WHERE id=%s", rid); m = self.models[rid] = HealthModel((r or {}).get("model"))
        h = m.update(m.window(w["drag"], w["temp"])); db.q("UPDATE robots SET health=%s,model=%s WHERE id=%s", Json(h), Json(m.state()), rid)
        for x in h:
            c = "wear:" + x["joint"]
            if x["status"] in ("wear", "replace"): self.alert(rid, c, "critical" if x["status"] == "replace" else "warning", f"health {x['health']} %")
            elif x["score"] < 2.5: self.clear(rid, c)
        self.emit(dict(kind="health", robot=rid, health=h))

    def _watch(self):
        while not self.stop.wait(5):
            try:
                for r in db.q("UPDATE robots SET online=false WHERE online AND last_seen < now()-%s RETURNING id", timedelta(seconds=config.OFFLINE_AFTER)):
                    self.seen.pop(r["id"], None); self.alert(r["id"], "offline", "warning", "no telemetry"); self.emit(dict(kind="status", robot=r["id"], online=False))
            except Exception: log.exception("watchdog")
