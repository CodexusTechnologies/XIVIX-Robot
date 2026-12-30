"""Integration tests against a real PostgreSQL, a real TLS broker and the real API. Needs postgres, mosquitto and openssl on the machine."""
import glob, json, os, shutil, socket, subprocess, sys, tempfile, time
from pathlib import Path
import httpx, pytest
ROOT = Path(__file__).resolve().parents[3]
PW = "test-password-1"


def free():
    s = socket.socket(); s.bind(("127.0.0.1", 0)); p = s.getsockname()[1]; s.close(); return p


class Stack:
    def __init__(self, d):
        self.d, self.procs = Path(d), []; os.chmod(d, 0o755); sh = lambda *a, **k: subprocess.run(a, check=True, capture_output=True, **k)
        c = self.d / "certs"; c.mkdir()
        sh("openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "2", "-subj", "/CN=test CA", "-addext", "basicConstraints=critical,CA:TRUE", "-addext", "keyUsage=critical,keyCertSign", "-keyout", c/"ca.key", "-out", c/"ca.crt")
        sh("openssl", "req", "-newkey", "rsa:2048", "-nodes", "-subj", "/CN=localhost", "-keyout", c/"s.key", "-out", c/"s.csr"); (c/"x").write_text("subjectAltName=DNS:localhost\n")
        sh("openssl", "x509", "-req", "-in", c/"s.csr", "-CA", c/"ca.crt", "-CAkey", c/"ca.key", "-CAcreateserial", "-days", "2", "-extfile", c/"x", "-out", c/"s.crt")
        self.mport, self.port, pg = free(), free(), free(); mq = "broker-password-1"
        sh("mosquitto_ctrl", "dynsec", "init", self.d/"dyn.json", "xivix-admin", mq)
        plug = next(p for q in ("/usr/lib/*/", "/usr/lib/", "/opt/homebrew/lib/") for p in glob.glob(q + "mosquitto_dynamic_security.so"))
        (self.d/"m.conf").write_text(f"per_listener_settings false\nlistener {self.mport}\ncafile {c}/ca.crt\ncertfile {c}/s.crt\nkeyfile {c}/s.key\nallow_anonymous false\nplugin {plug}\nplugin_opt_config_file {self.d}/dyn.json\n" + ("user root\n" if os.getuid() == 0 else ""))
        self.mlog = open(self.d/"m.log", "w"); self.broker()
        b = sorted(glob.glob("/usr/lib/postgresql/*/bin"))[-1]; data = self.d/"pg"; pre = []
        data.mkdir()
        if os.getuid() == 0: shutil.chown(data, "postgres"); pre = ["setpriv", "--reuid=postgres", "--regid=postgres", "--clear-groups"]
        sh(*pre, b + "/initdb", "-D", str(data), "-U", "xivix", "--auth=trust", cwd="/")
        self.procs.append(subprocess.Popen([*pre, b + "/postgres", "-D", str(data), "-p", str(pg), "-k", "", "-h", "127.0.0.1"], cwd="/", stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
        for _ in range(100):
            if subprocess.run([b + "/pg_isready", "-h", "127.0.0.1", "-p", str(pg)], capture_output=True).returncode == 0: break
            time.sleep(.1)
        (self.d/"maintenance").mkdir(); shutil.copy(ROOT/"ai/maintenance/model.py", self.d/"maintenance/model.py"); (self.d/"maintenance/__init__.py").touch()
        env = {**os.environ, "DATABASE_URL": f"postgresql://xivix@127.0.0.1:{pg}/postgres", "JWT_SECRET": "j" * 40, "ADMIN_EMAIL": "admin@test.lk", "ADMIN_PASSWORD": PW, "MQTT_HOST": "localhost", "MQTT_PORT": str(self.mport), "MQTT_CA": str(c/"ca.crt"),
               "MQTT_PASSWORD": mq, "PUBLIC_MQTT_URI": f"mqtts://localhost:{self.mport}", "PUBLIC_API": f"http://localhost:{self.port}", "FIRMWARE_DIR": str(self.d/"fw"), "PYTHONPATH": f"{ROOT}/cloud/api:{self.d}"}
        self.log = open(self.d/"api.log", "w"); self.procs.append(subprocess.Popen([sys.executable, "-m", "uvicorn", "xivix_api.main:app", "--port", str(self.port)], env=env, stdout=self.log, stderr=self.log))
        self.url = f"http://127.0.0.1:{self.port}/api/v1"
        for _ in range(150):
            try:
                if httpx.get(self.url + "/health").json()["ok"]: break
            except (httpx.HTTPError, ValueError): pass
            time.sleep(.1)
        else: raise RuntimeError(open(self.d/"api.log").read())
        time.sleep(.5); self.admin = self.client("admin@test.lk", PW)

    def broker(self): self.bp = subprocess.Popen(["mosquitto", "-c", str(self.d/"m.conf")], stdout=self.mlog, stderr=self.mlog); time.sleep(.6)

    def client(self, email, pw):
        t = httpx.post(self.url + "/auth/login", json=dict(email=email, password=pw)); t.raise_for_status(); return httpx.Client(base_url=self.url, headers={"Authorization": "Bearer " + t.json()["token"]}, timeout=20)

    def close(self):
        for p in reversed(self.procs + [self.bp]): p.terminate()
        for p in self.procs: p.wait(10)


@pytest.fixture(scope="session")
def stack():
    d = tempfile.mkdtemp(prefix="xivix-"); s = Stack(d); yield s
    s.close(); shutil.rmtree(d, ignore_errors=True)
