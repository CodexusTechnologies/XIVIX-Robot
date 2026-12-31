"""XIVIX cloud API."""
import asyncio, hashlib, json, logging, os, re, secrets
from contextlib import asynccontextmanager
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Literal, Optional
from fastapi import Depends, FastAPI, File, Form, HTTPException, Request, UploadFile, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.security import HTTPBasic, HTTPBasicCredentials
from pydantic import BaseModel, Field
from . import config, db, security
from .hub import Hub
logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(message)s")
hub = Hub(); V = "/api/v1"


@asynccontextmanager
async def life(app):
    db.start()
    if not db.one("SELECT 1 FROM users"): db.q("INSERT INTO users(email,pw,role) VALUES(%s,%s,'admin')", config.ADMIN_EMAIL.lower(), security.hash_pw(config.ADMIN_PASSWORD))
    Path(config.FIRMWARE_DIR).mkdir(parents=True, exist_ok=True); hub.start(asyncio.get_running_loop()); yield
    hub.close(); db.pool.close()

app = FastAPI(title="XIVIX Cloud", version="1.0.0", lifespan=life, docs_url=V + "/docs", openapi_url=V + "/openapi.json")
viewer, operator, admin = security.user("viewer"), security.user("operator"), security.user("admin")


class Login(BaseModel): email: str = Field(max_length=200); password: str = Field(max_length=200)
class NewUser(Login): password: str = Field(min_length=10, max_length=200); role: Literal["admin", "operator", "viewer"]
class NewRobot(BaseModel): name: str = Field(min_length=1, max_length=60); size: Literal["mini", "junior", "human"] = "mini"; edition: Literal["full", "toy"] = "full"; site: str = Field("", max_length=80)
class Command(BaseModel):
    cmd: Literal["stand", "rest", "walk", "stop", "gesture", "head", "clear", "estop", "jump", "run", "getup", "pick", "place", "autoup"]
    vx: float = Field(0, ge=-1, le=3); vy: float = Field(0, ge=-1, le=1); wz: float = Field(0, ge=-2, le=2)
    yaw: float = Field(0, ge=-1.6, le=1.6); pitch: float = Field(0, ge=-.8, le=.8); name: str = Field("", max_length=30)
    on: float = Field(1, ge=0, le=1)      # autoup: get up without being asked after a fall
    width: float = Field(0, ge=0, le=.6); height: float = Field(0, ge=0, le=2)      # box to pick up, m
class Deploy(BaseModel): robot: str; firmware: int


def robot(rid):
    r = db.one("SELECT id,name,size,edition,site,created,last_seen,online,fw,last,health FROM robots WHERE id=%s", rid)
    if not r: raise HTTPException(404, "No such robot.")
    return r


@app.get(V + "/health")
def health(): db.one("SELECT 1"); return dict(ok=hub.c.is_connected(), broker=hub.c.is_connected(), **hub.stats)

@app.post(V + "/auth/login")
def login(b: Login, request: Request): return security.login(request, b.email, b.password)

@app.get(V + "/me")
def me(u=viewer): return u

@app.get(V + "/users")
def users(u=admin): return db.q("SELECT id,email,role,created FROM users ORDER BY id")

@app.post(V + "/users", status_code=201)
def add_user(b: NewUser, u=admin):
    if not re.fullmatch(r"[^@\s]+@[^@\s]+", b.email): raise HTTPException(422, "Enter a valid email address.")
    r = db.q("INSERT INTO users(email,pw,role) VALUES(%s,%s,%s) ON CONFLICT DO NOTHING RETURNING id,email,role", b.email.lower(), security.hash_pw(b.password), b.role)
    if not r: raise HTTPException(409, "That email already has an account.")
    return r[0]

@app.delete(V + "/users/{uid}", status_code=204)
def del_user(uid: int, u=admin):
    if db.one("SELECT 1 FROM users WHERE id=%s AND email=%s", uid, u["email"]): raise HTTPException(409, "You cannot delete your own account.")
    db.q("DELETE FROM users WHERE id=%s", uid)

@app.get(V + "/robots")
def robots(u=viewer): return db.q("SELECT r.id,name,size,edition,site,last_seen,online,fw,last,health,(SELECT count(*) FROM alerts a WHERE a.robot=r.id AND closed IS NULL) AS open_alerts FROM robots r ORDER BY created")

@app.post(V + "/robots", status_code=201)
def add_robot(b: NewRobot, u=admin):
    rid, secret = f"xv-{b.size}-{secrets.token_hex(4)}", secrets.token_urlsafe(24)
    try: hub.add_device(rid, secret)
    except Exception: logging.exception("provisioning"); raise HTTPException(503, "The message broker did not accept the new robot. Try again.")
    db.q("INSERT INTO robots(id,name,size,edition,site,secret_hash) VALUES(%s,%s,%s,%s,%s,%s)", rid, b.name, b.size, b.edition, b.site, security.hash_pw(secret))
    # shown once: this document is what the phone sends to the robot over Bluetooth during setup
    return dict(robot_id=rid, mqtt_uri=config.PUBLIC_MQTT_URI, mqtt_user=rid, mqtt_password=secret, api_base=config.PUBLIC_API, ca_pem=Path(config.MQTT_CA).read_text())

@app.get(V + "/robots/{rid}")
def get_robot(rid: str, u=viewer): return robot(rid)

@app.delete(V + "/robots/{rid}", status_code=204)
def del_robot(rid: str, u=admin):
    robot(rid)
    try: hub.remove_device(rid)
    except Exception: logging.exception("deprovisioning"); raise HTTPException(503, "The broker did not confirm. The robot was not removed.")
    db.q("DELETE FROM robots WHERE id=%s", rid)

@app.get(V + "/robots/{rid}/telemetry")
def history(rid: str, minutes: int = 60, points: int = 240, u=viewer):
    robot(rid); minutes, points = min(max(minutes, 1), 43200), min(max(points, 10), 1000); step = max(1, minutes * 60 // points)
    return db.q("""SELECT to_timestamp(floor(extract(epoch FROM ts)/%s)*%s) AS t, avg(bat)::real AS bat, avg(vbat)::real AS vbat, avg(ibat)::real AS ibat, avg(vx)::real AS vx, max(abs(roll))::real AS roll, max(abs(pitch))::real AS pitch,
        max((SELECT max(x) FROM unnest(temp) x))::real AS temp_max, max((SELECT max(abs(x)) FROM unnest(load) x))::real AS load_max FROM telemetry WHERE robot=%s AND ts>%s GROUP BY 1 ORDER BY 1""", step, step, rid, datetime.now(timezone.utc) - timedelta(minutes=minutes))

@app.post(V + "/robots/{rid}/commands")
async def command(rid: str, b: Command, u=operator):
    robot(rid)
    if b.cmd == "jump" and b.name not in ("jump", "leap", "turn180", "turn360", "backflip"): raise HTTPException(422, "Unknown jump.")
    if b.cmd == "walk" and b.vx > 1: raise HTTPException(422, "Too fast for walking.")
    if b.cmd == "gesture" and not db.one("SELECT 1 FROM motions WHERE name=%s", b.name): raise HTTPException(422, "Unknown motion.")
    keys = dict(walk=("vx", "vy", "wz"), gesture=("name",), head=("yaw", "pitch"), run=("vx", "wz"), jump=("name",), pick=("width", "height"), place=("width", "height"), autoup=("on",)).get(b.cmd, ())
    return await hub.command(rid, dict(cmd=b.cmd, **{k: getattr(b, k) for k in keys}), u["email"])

@app.get(V + "/robots/{rid}/commands")
def commands(rid: str, u=viewer): return db.q("SELECT * FROM commands WHERE robot=%s ORDER BY ts DESC LIMIT 100", rid)

@app.get(V + "/events")
def events(robot: Optional[str] = None, u=viewer): return db.q("SELECT * FROM events WHERE (%s::text IS NULL OR robot=%s) ORDER BY ts DESC LIMIT 200", robot, robot)

@app.get(V + "/alerts")
def alerts(open: bool = False, u=viewer): return db.q("SELECT a.*,r.name FROM alerts a JOIN robots r ON r.id=a.robot WHERE (NOT %s OR closed IS NULL) ORDER BY closed IS NOT NULL, opened DESC LIMIT 200", open)

@app.post(V + "/alerts/{aid}/ack")
def ack(aid: int, u=operator):
    r = db.q("UPDATE alerts SET acked_by=%s,acked=now() WHERE id=%s AND acked IS NULL RETURNING id", u["email"], aid)
    if not r and not db.one("SELECT 1 FROM alerts WHERE id=%s", aid): raise HTTPException(404, "No such alert.")
    return dict(ok=True)

@app.get(V + "/motions")
def motions(u=viewer): return db.q("SELECT * FROM motions ORDER BY category,name")

@app.get(V + "/firmware")
def firmware(u=viewer): return db.q("SELECT * FROM firmware ORDER BY created DESC")

@app.post(V + "/firmware", status_code=201)
async def upload(file: UploadFile = File(...), target: Literal["stm32", "esp32"] = Form(...), version: str = Form(..., pattern=r"^\d+\.\d+\.\d+$"), size: Literal["mini", "junior", "human", "any"] = Form("any"), notes: str = Form("", max_length=500), u=admin):
    cap = 384 * 1024 if target == "stm32" else 3 * 1024 * 1024; data = await file.read(cap + 1)
    if not data or len(data) > cap: raise HTTPException(413, "The file is empty or too large for this target.")
    if target == "esp32" and data[0] != 0xE9: raise HTTPException(422, "This is not an ESP32 application image.")
    if target == "stm32" and (len(data) < 8 or int.from_bytes(data[:4], "little") >> 16 not in (0x2000, 0x2001, 0x2002) or int.from_bytes(data[4:8], "little") >> 24 != 8): raise HTTPException(422, "This is not an STM32 image for the Brain board.")
    r = db.q("INSERT INTO firmware(target,size,version,sha256,bytes,notes) VALUES(%s,%s,%s,%s,%s,%s) ON CONFLICT DO NOTHING RETURNING *", target, size, version, hashlib.sha256(data).hexdigest(), len(data), notes)
    if not r: raise HTTPException(409, "This version already exists.")
    (Path(config.FIRMWARE_DIR) / f"{r[0]['id']}.bin").write_bytes(data); return r[0]

@app.post(V + "/firmware/deploy")
def deploy(b: Deploy, u=admin):
    r, f = robot(b.robot), db.one("SELECT * FROM firmware WHERE id=%s", b.firmware)
    if not f: raise HTTPException(404, "No such firmware.")
    if f["size"] not in ("any", r["size"]): raise HTTPException(409, f"This image is for {f['size']}, the robot is {r['size']}.")
    if r["last"] and r["last"].get("state") not in ("ready", "fallen", "fault", "estop"): raise HTTPException(409, "Put the robot in rest first. Updates are blocked while it is standing or moving.")
    hub.ota(b.robot, dict(target=f["target"], version=f["version"], path=f"{V}/firmware/{f['id']}/image", sha256=f["sha256"], bytes=f["bytes"])); return dict(ok=True)

@app.get(V + "/firmware/{fid}/image")
def image(fid: int, c: HTTPBasicCredentials = Depends(HTTPBasic())):
    r = db.one("SELECT secret_hash FROM robots WHERE id=%s", c.username)
    if not security.check_pw(c.password, r["secret_hash"] if r else security.DUMMY) or not r: raise HTTPException(401)
    p = Path(config.FIRMWARE_DIR) / f"{fid}.bin"
    if not p.exists(): raise HTTPException(404)
    return FileResponse(p, media_type="application/octet-stream")

@app.websocket(V + "/live")
async def live(ws: WebSocket):
    """The first message must be {"token": "..."} so that tokens never appear in URLs or proxy logs."""
    await ws.accept(); q = asyncio.Queue()
    try:
        security.decode(json.loads(await asyncio.wait_for(ws.receive_text(), 5))["token"]); hub.subs.add(q); await ws.send_json(dict(kind="ready"))
        async def drain():
            while True: await ws.receive_text()
        d = asyncio.create_task(drain())
        while not d.done():
            try: await ws.send_json(await asyncio.wait_for(q.get(), 1))
            except asyncio.TimeoutError: pass
    except (HTTPException, ValueError, KeyError, TypeError, asyncio.TimeoutError):
        try: await ws.close(4401)
        except RuntimeError: pass
    except (WebSocketDisconnect, RuntimeError): pass
    finally: hub.subs.discard(q)
