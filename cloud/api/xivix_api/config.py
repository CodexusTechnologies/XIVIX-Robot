"""Settings come from the environment. The service refuses to start with missing or weak secrets."""
import os, sys


def need(name, minimum=1):
    v = os.environ.get(name, "")
    if os.environ.get(name + "_FILE"): v = open(os.environ[name + "_FILE"]).read().strip()
    if len(v) < minimum: sys.exit(f"{name} must be set ({minimum}+ characters)")
    return v


DATABASE_URL = need("DATABASE_URL")
JWT_SECRET = need("JWT_SECRET", 32)
ADMIN_EMAIL = need("ADMIN_EMAIL")
ADMIN_PASSWORD = need("ADMIN_PASSWORD", 10)
MQTT_HOST = os.environ.get("MQTT_HOST", "broker")
MQTT_PORT = int(os.environ.get("MQTT_PORT", "8883"))
MQTT_CA = need("MQTT_CA")
MQTT_USER = os.environ.get("MQTT_USER", "xivix-admin")
MQTT_PASSWORD = need("MQTT_PASSWORD", 12)
PUBLIC_MQTT_URI = os.environ.get("PUBLIC_MQTT_URI", "mqtts://localhost:8883")
PUBLIC_API = os.environ.get("PUBLIC_API", "https://localhost")
FIRMWARE_DIR = os.environ.get("FIRMWARE_DIR", "/data/firmware")
TOKEN_HOURS = 12
OFFLINE_AFTER = 20          # s without telemetry
