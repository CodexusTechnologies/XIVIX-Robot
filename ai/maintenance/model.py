"""Predictive maintenance: learns each joint's normal drag and temperature and flags drift before a failure.

Works on 30 s windows taken only while the robot walks, so posture and idle time do not blur the baseline.
A joint is judged against its own history and against its left/right twin. No labels are needed."""
from __future__ import annotations
from dataclasses import dataclass, field
import math
import numpy as np
JOINTS = [f"{s}_{j}" for s in "lr" for j in ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")] + \
         [f"{s}_{j}" for s in "lr" for j in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow")] + ["head_yaw", "head_pitch", "l_wrist", "r_wrist"]
TWIN = [i + 6 if i < 6 else i - 6 if i < 12 else i + 4 if i < 16 else i - 4 if i < 20 else 45 - i if i > 21 else None for i in range(24)]
LEARN = 20                 # windows used as the baseline (10 minutes of walking)
FLOOR = 0.012              # smallest believable spread, as a fraction of stall torque


@dataclass
class JointHealth:
    learned: list = field(default_factory=list)
    ewma: float | None = None
    mean: float = 0.; spread: float = 0.
    trend: list = field(default_factory=list)


class HealthModel:
    def __init__(self, state=None):
        self.j = [JointHealth() for _ in range(24)]
        if state:
            for h, s in zip(self.j, state): h.learned, h.ewma, h.mean, h.spread, h.trend = s["learned"], s["ewma"], s["mean"], s["spread"], s["trend"]

    def state(self): return [dict(learned=h.learned, ewma=h.ewma, mean=h.mean, spread=h.spread, trend=h.trend[-60:]) for h in self.j]

    @staticmethod
    def window(drag, temps):
        """Feature per joint from samples [n, 24]: mean drag plus a small term for heating above the body median.

        Drag is the part of the motor torque that opposes motion, measured on the robot at 500 Hz. Plain load is a
        poor wear signal: it is dominated by body weight, and friction even helps to hold a loaded joint."""
        D, T = np.asarray(drag, float), np.asarray(temps, float)
        return D.mean(0) + 0.002 * np.maximum(0, T.mean(0) - np.median(T.mean(0)) - 10)

    def update(self, feature):
        """Feed one window; returns a list of dicts (health 0-100, status, minutes left if a trend is clear)."""
        out = []
        for i, (h, x) in enumerate(zip(self.j, feature)):
            x = float(x)
            if len(h.learned) < LEARN:
                h.learned.append(x); h.mean = float(np.median(h.learned))
                h.spread = max(FLOOR, 1.4826 * float(np.median(np.abs(np.array(h.learned) - h.mean))), 0.08 * abs(h.mean))
                out.append(dict(joint=JOINTS[i], health=100, status="learning", score=0.0, minutes_left=None)); continue
            h.ewma = x if h.ewma is None else h.ewma + 0.25 * (x - h.ewma)
            z = (h.ewma - h.mean) / h.spread
            t = TWIN[i]
            if t is not None and self.j[t].ewma is not None:       # both sides working harder means a heavier job, not wear
                zt = (self.j[t].ewma - self.j[t].mean) / self.j[t].spread; z = min(z, z - 0.7 * max(0., min(z, zt)))
            h.trend.append(round(z, 3)); h.trend = h.trend[-240:]
            left = None
            if len(h.trend) >= 12 and 2 < z < 8:
                y = np.array(h.trend[-24:]); k = np.polyfit(np.arange(len(y)), y, 1)[0]
                if k > 0.02: left = round((8 - z) / k * 0.5, 1)
            health = int(round(100 / (1 + math.exp(1.1 * (z - 5)))))
            out.append(dict(joint=JOINTS[i], health=health, status="replace" if z > 8 else "wear" if z > 4 else "ok", score=round(z, 2), minutes_left=left))
        # one bad joint makes the others compensate: report the cause, not the followers
        worst = max((o["score"] for o in out), default=0)
        for o in out:
            if o["status"] in ("wear", "replace") and o["score"] < 0.6 * worst: o["status"], o["minutes_left"] = "ok", None
        return out
