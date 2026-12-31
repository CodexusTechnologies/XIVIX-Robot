import json, ssl, sys, threading, time
from pathlib import Path
import httpx, pytest
import paho.mqtt.client as mqtt
sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "python"))


def frame(ts=None, **k):
    d = dict(v=1, ts=ts or int(time.time()*1000), state="stand", faults=0, bat=80, vbat=11.8, ibat=.5, rpy=[0, 0, 0], foot=[4, 4], vx=0, steps=0, falls=0, tof=900, rssi=-50, q=[0]*24, load=[0.1]*24, temp=[31]*24, drag=[0.02]*24); d.update(k); return json.dumps(d)


def device(conf, d, user=None, pw=None):
    ca = Path(d)/"dev.pem"; ca.write_text(conf["ca_pem"]); c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=user or conf["robot_id"]); c.got = []; c.rc = None
    c.username_pw_set(user or conf["mqtt_user"], pw or conf["mqtt_password"]); c.tls_set(str(ca), tls_version=ssl.PROTOCOL_TLS_CLIENT)
    c.on_connect = lambda c, u, f, rc, p: setattr(c, "rc", rc); c.on_message = lambda c, u, m: c.got.append((m.topic, m.payload)); h, p = conf["mqtt_uri"][8:].split(":"); c.connect(h, int(p)); c.loop_start()
    for _ in range(50):
        if c.rc is not None: break
        time.sleep(.05)
    return c


def until(f, t=8):
    e = time.time() + t
    while time.time() < e:
        if f(): return True
        time.sleep(.1)
    return False


@pytest.fixture(scope="module")
def bot(stack): return stack.admin.post("/robots", json=dict(name="Lobby", size="mini")).json()


def test_login_and_roles(stack):
    u = stack.url
    assert httpx.get(u + "/robots").status_code == 401
    assert httpx.post(u + "/auth/login", json=dict(email="admin@test.lk", password="nope")).status_code == 401
    assert httpx.get(u + "/robots", headers={"Authorization": "Bearer abc"}).status_code == 401
    assert stack.admin.post("/users", json=dict(email="v@test.lk", password="viewer-pass-1", role="viewer")).status_code == 201
    v = stack.client("v@test.lk", "viewer-pass-1")
    assert v.get("/robots").status_code == 200 and v.post("/robots", json=dict(name="x")).status_code == 403 and v.post("/robots/x/commands", json=dict(cmd="stand")).status_code == 403
    assert stack.admin.post("/users", json=dict(email="s@test.lk", password="short", role="viewer")).status_code == 422


def test_device_isolation(stack, bot, tmp_path):
    other = stack.admin.post("/robots", json=dict(name="Other")).json(); c = device(bot, tmp_path); assert not c.rc.is_failure
    c.subscribe(f"xivix/v1/{other['robot_id']}/cmd"); c.subscribe("#"); time.sleep(.3)
    c.publish(f"xivix/v1/{other['robot_id']}/telemetry", frame(bat=1), 1); o = device(other, tmp_path); o.subscribe(f"xivix/v1/{other['robot_id']}/cmd"); time.sleep(.3)
    stack.admin.post(f"/robots/{other['robot_id']}/commands", json=dict(cmd="stop"))
    assert o.got and not c.got, "a robot must never see another robot's commands"
    assert stack.admin.get(f"/robots/{other['robot_id']}").json()["last"] is None, "a robot must not be able to post as another"
    assert device(bot, tmp_path, pw="wrong").rc.is_failure
    assert stack.admin.delete(f"/robots/{other['robot_id']}").status_code == 204 and device(other, tmp_path).rc.is_failure
    for x in (c, o): x.disconnect()


def test_telemetry_alerts_and_history(stack, bot, tmp_path):
    c, r = device(bot, tmp_path), bot["robot_id"]; t = f"xivix/v1/{r}/"
    for i in range(3): c.publish(t + "telemetry", frame(), 1); time.sleep(1)
    assert until(lambda: stack.admin.get(f"/robots/{r}").json()["online"]); assert stack.admin.get(f"/robots/{r}/telemetry").json()[-1]["bat"] == 80
    rej = stack.admin.get("/health").json()["rejected"]
    for bad in ("{", "[]", frame(q=[0]*21), frame(bat="x"), json.dumps({"ts": 1})): c.publish(t + "telemetry", bad, 1)
    assert until(lambda: stack.admin.get("/health").json()["rejected"] == rej + 5)
    c.publish(t + "telemetry", frame(faults=(1 << 6) | (1 << 2), state="fallen"), 1); al = lambda: {a["code"]: a for a in stack.admin.get("/alerts?open=true").json()}
    assert until(lambda: {"fall", "battery_low"} <= al().keys()); assert al()["fall"]["severity"] == "critical"
    assert stack.admin.post(f"/alerts/{al()['fall']['id']}/ack").status_code == 200 and al()["fall"]["acked_by"] == "admin@test.lk"
    c.publish(t + "telemetry", frame(), 1); assert until(lambda: "fall" not in al())
    old = int(time.time()*1000) - 600000
    for i in range(20): c.publish(t + "backlog", frame(ts=old + i*1000, bat=55), 1)
    assert until(lambda: any(abs(p["bat"] - 55) < .1 for p in stack.admin.get(f"/robots/{r}/telemetry?minutes=20").json())), "buffered frames must land at their original time"
    c.disconnect()


def test_command_round_trip_and_timeout(stack, bot, tmp_path):
    c, r = device(bot, tmp_path), bot["robot_id"]
    a = stack.admin.post(f"/robots/{r}/commands", json=dict(cmd="stand")).json(); assert not a["ok"] and "no answer" in a["reason"]
    c.on_message = lambda c, u, m: c.publish(f"xivix/v1/{r}/ack", json.dumps(dict(id=json.loads(m.payload)["id"], ok=True, reason="")), 1); c.subscribe(f"xivix/v1/{r}/cmd"); time.sleep(.3)
    assert stack.admin.post(f"/robots/{r}/commands", json=dict(cmd="gesture", name="ayubowan")).json()["ok"]
    assert stack.admin.post(f"/robots/{r}/commands", json=dict(cmd="gesture", name="nope")).status_code == 422 and stack.admin.post(f"/robots/{r}/commands", json=dict(cmd="walk", vx=9)).status_code == 422
    got = []; c.on_message = lambda c, u, m: (got.append(json.loads(m.payload)), c.publish(f"xivix/v1/{r}/ack", json.dumps(dict(id=json.loads(m.payload)["id"], ok=True, reason="")), 1))
    for want in (dict(cmd="jump", name="backflip"), dict(cmd="run", vx=1.5, wz=.1), dict(cmd="pick", width=.4, height=.86), dict(cmd="place", width=.4, height=.86), dict(cmd="autoup", on=0), dict(cmd="getup")):
        assert stack.admin.post(f"/robots/{r}/commands", json=want).json()["ok"]; assert want.items() <= got[-1].items(), "every value must reach the robot"
    assert stack.admin.post(f"/robots/{r}/commands", json=dict(cmd="jump", name="moon")).status_code == 422
    c.disconnect()


def test_firmware(stack, bot):
    img = (0x20020000).to_bytes(4, "little") + (0x08000401).to_bytes(4, "little") + b"\1" * 500
    up = lambda data, **k: stack.admin.post("/firmware", files=dict(file=("f.bin", data)), data=dict(dict(target="stm32", version="1.0.1", size="mini"), **k))
    assert up(b"junk" * 9).status_code == 422 and up(img, version="1").status_code == 422
    f = up(img).json(); assert len(f["sha256"]) == 64 and up(img).status_code == 409
    url = f"{stack.url}/firmware/{f['id']}/image"
    assert httpx.get(url).status_code == 401 and httpx.get(url, auth=(bot["robot_id"], "bad")).status_code == 401
    assert httpx.get(url, auth=(bot["robot_id"], bot["mqtt_password"])).content == img
    assert stack.admin.post("/firmware/deploy", json=dict(robot=bot["robot_id"], firmware=f["id"])).status_code == 409, "no updates while standing"


def test_live_virtual_robot(stack, tmp_path):
    """End to end: physics + control core -> TLS MQTT -> API -> WebSocket, with a command going back."""
    from websockets.sync.client import connect
    from xivix.virtual_robot import Virtual
    conf = stack.admin.post("/robots", json=dict(name="Sim")).json(); v = Virtual(conf); th = threading.Thread(target=v.run, args=(14,)); th.start(); tok = stack.admin.headers["Authorization"].split()[1]
    with connect(stack.url.replace("http", "ws") + "/live") as ws:
        ws.send(json.dumps(dict(token=tok))); assert json.loads(ws.recv())["kind"] == "ready"
        t0 = time.time(); n, lag, states, sent = 0, [], set(), False
        while time.time() - t0 < 11:
            m = json.loads(ws.recv(timeout=5))
            if m["kind"] == "telemetry" and m["robot"] == conf["robot_id"]:
                n += 1; lag.append(time.time()*1000 - m["data"]["ts"]); states.add(m["data"]["state"])
                if m["data"]["state"] == "ready" and not sent: sent = True; threading.Thread(target=lambda: stack.admin.post(f"/robots/{conf['robot_id']}/commands", json=dict(cmd="stand"))).start()
    th.join(); lag.sort(); print("frames", n, "p50", lag[len(lag)//2], "p99", lag[int(len(lag)*.99)])
    assert "stand" in states and n > 90 and lag[int(len(lag)*.99)] < 1000
    with connect(stack.url.replace("http", "ws") + "/live") as ws:
        ws.send('{"token":"bad"}')
        with pytest.raises(Exception): ws.recv(timeout=5)


def test_broker_restart_recovers(stack, bot, tmp_path):
    stack.bp.terminate(); stack.bp.wait(); assert until(lambda: not stack.admin.get("/health").json()["ok"]); stack.broker()
    assert until(lambda: stack.admin.get("/health").json()["ok"], 30); c = device(bot, tmp_path); c.publish(f"xivix/v1/{bot['robot_id']}/telemetry", frame(bat=33), 1)
    assert until(lambda: stack.admin.get(f"/robots/{bot['robot_id']}").json()["last"]["bat"] == 33); c.disconnect()


def test_login_throttle(stack):
    codes = [httpx.post(stack.url + "/auth/login", json=dict(email="x@y.z", password="bad")).status_code for _ in range(12)]; assert codes[-1] == 429
