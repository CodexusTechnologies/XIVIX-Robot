"""Database schema and access. TimescaleDB is used when present; plain PostgreSQL also works."""
import logging
from psycopg.rows import dict_row
from psycopg_pool import ConnectionPool
from . import config
SCHEMA = """
CREATE TABLE IF NOT EXISTS users(id serial PRIMARY KEY, email text UNIQUE NOT NULL, pw text NOT NULL, role text NOT NULL CHECK(role IN('admin','operator','viewer')), created timestamptz DEFAULT now());
CREATE TABLE IF NOT EXISTS robots(id text PRIMARY KEY, name text NOT NULL, size text NOT NULL CHECK(size IN('mini','junior','human')), edition text NOT NULL DEFAULT 'full', site text NOT NULL DEFAULT '',
  secret_hash text NOT NULL, created timestamptz DEFAULT now(), last_seen timestamptz, online boolean DEFAULT false, fw text, last jsonb, health jsonb, model jsonb);
CREATE TABLE IF NOT EXISTS telemetry(ts timestamptz NOT NULL, robot text NOT NULL REFERENCES robots ON DELETE CASCADE, state text, faults bigint, bat smallint, vbat real, ibat real, roll real, pitch real, yaw real,
  vx real, steps bigint, rssi smallint, q real[], load real[], temp smallint[], PRIMARY KEY(robot, ts));
CREATE TABLE IF NOT EXISTS events(id bigserial PRIMARY KEY, ts timestamptz NOT NULL DEFAULT now(), robot text REFERENCES robots ON DELETE CASCADE, type text NOT NULL, detail text);
CREATE TABLE IF NOT EXISTS alerts(id bigserial PRIMARY KEY, robot text NOT NULL REFERENCES robots ON DELETE CASCADE, code text NOT NULL, severity text NOT NULL, detail text, opened timestamptz DEFAULT now(), closed timestamptz, acked_by text, acked timestamptz);
CREATE UNIQUE INDEX IF NOT EXISTS one_open_alert ON alerts(robot, code) WHERE closed IS NULL;
CREATE TABLE IF NOT EXISTS commands(id uuid PRIMARY KEY, ts timestamptz DEFAULT now(), robot text REFERENCES robots ON DELETE CASCADE, who text, body jsonb, ok boolean, reason text);
CREATE TABLE IF NOT EXISTS firmware(id serial PRIMARY KEY, target text NOT NULL CHECK(target IN('stm32','esp32')), size text, version text NOT NULL, sha256 text NOT NULL, bytes int NOT NULL, notes text, created timestamptz DEFAULT now(), UNIQUE(target, size, version));
CREATE TABLE IF NOT EXISTS motions(name text PRIMARY KEY, category text, seconds real, builtin boolean DEFAULT true, labels jsonb);
"""
MOTIONS = [("wave", "greeting", 2.7, {"en": "Wave", "si": "අත වැනීම", "ta": "கை அசைத்தல்"}), ("ayubowan", "greeting", 4.4, {"en": "Ayubowan", "si": "ආයුබෝවන්", "ta": "வணக்கம்"}),
           ("nod", "expression", 1.3, {"en": "Nod", "si": "හිස වැනීම", "ta": "தலையசைத்தல்"}), ("shake", "expression", 1.6, {"en": "Shake head", "si": "හිස දෙපසට", "ta": "தலை ஆட்டல்"}),
           ("point", "guide", 2.8, {"en": "Point", "si": "පෙන්වීම", "ta": "சுட்டிக்காட்டு"}), ("celebrate", "show", 4.3, {"en": "Celebrate", "si": "ප්‍රීති වීම", "ta": "கொண்டாட்டம்"}),
           ("squat", "exercise", 3.0, {"en": "Squat", "si": "ඇණ තියාගැනීම", "ta": "குந்துதல்"}), ("dance", "show", 7.2, {"en": "Dance", "si": "නැටුම", "ta": "நடனம்"})]
pool = ConnectionPool(config.DATABASE_URL, min_size=1, max_size=8, open=False, kwargs=dict(row_factory=dict_row, autocommit=True))


def start():
    import json
    pool.open(wait=True, timeout=60)
    with pool.connection() as c:
        c.execute(SCHEMA)
        try:
            c.execute("CREATE EXTENSION IF NOT EXISTS timescaledb")
            c.execute("SELECT create_hypertable('telemetry','ts',if_not_exists=>true,migrate_data=>true)")
            c.execute("SELECT add_retention_policy('telemetry',INTERVAL '180 days',if_not_exists=>true)")
        except Exception as e: logging.warning("TimescaleDB not available, using plain tables: %s", str(e).splitlines()[0])
        for n, k, s, l in MOTIONS: c.execute("INSERT INTO motions VALUES(%s,%s,%s,true,%s) ON CONFLICT(name) DO UPDATE SET seconds=excluded.seconds, labels=excluded.labels WHERE motions.builtin", (n, k, s, json.dumps(l)))


def q(sql, *a):
    with pool.connection() as c:
        r = c.execute(sql, a); return r.fetchall() if r.description else []


def one(sql, *a):
    r = q(sql, *a); return r[0] if r else None
