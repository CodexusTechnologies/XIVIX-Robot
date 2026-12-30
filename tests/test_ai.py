import json, sys
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT / "ai/maintenance")); sys.path.insert(0, str(ROOT / "ai/vision"))
from model import HealthModel, JOINTS


def feed(h, n, wear=None, rate=0., busy=1., seed=0):
    rng = np.random.default_rng(seed); base = np.array([.05, .2, .15, .25, .18, .1]*2 + [.05]*12); out = None; first = None
    for k in range(n):
        L = base*busy*rng.normal(1, .05, 24)
        if wear is not None: L[wear] *= 1 + rate*k
        out = h.update(L)
        if first is None and wear is not None and out[wear]["status"] in ("wear", "replace"): first = k
    return out, first


def test_wear_is_found_and_only_on_the_worn_joint():
    h = HealthModel(); feed(h, 25); out, first = feed(h, 80, wear=3, rate=.012, seed=1); assert first is not None and out[3]["status"] in ("wear", "replace") and [x["joint"] for x in out if x["status"] in ("wear", "replace")] == ["l_knee"]


def test_no_false_alarms_or_state_loss():
    h = HealthModel(); feed(h, 25); out, _ = feed(h, 400, seed=2); assert all(x["status"] == "ok" for x in out)
    g = HealthModel(json.loads(json.dumps(h.state()))); assert g.update([.1]*24) == h.update([.1]*24) and len(JOINTS) == 24


def test_voice_report(): r = json.loads((ROOT/"ai/voice/report.json").read_text()); assert r["accuracy"] > .85


def test_vision():
    from detect import faces, largest_blob
    from skimage import data
    f = faces(data.astronaut()[..., ::-1]); assert len(f) == 1 and 150 < f[0]["x"] + f[0]["w"]/2 < 280 and not faces(np.full((240, 320, 3), 127, np.uint8))
    im = np.full((240, 320, 3), 60, np.uint8); im[100:140, 200:250] = (20, 20, 220); b = largest_blob(im, "red"); assert abs(b["x"] - 224.5) < 2 and abs(b["y"] - 119.5) < 2 and largest_blob(im, "green") is None
