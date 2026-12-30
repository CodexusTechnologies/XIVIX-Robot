"""Password hashing (scrypt), signed session tokens and role checks."""
import base64, hashlib, hmac, os, time
from collections import defaultdict, deque
import jwt
from fastapi import Depends, HTTPException, Request
from fastapi.security import HTTPBearer
from . import config, db
RANK = {"viewer": 0, "operator": 1, "admin": 2}
bearer = HTTPBearer(auto_error=False)
_tries = defaultdict(deque)


def hash_pw(p, salt=None):
    salt = salt or os.urandom(16)
    return base64.b64encode(salt).decode() + "$" + base64.b64encode(hashlib.scrypt(p.encode(), salt=salt, n=2**14, r=8, p=1)).decode()


def check_pw(p, h): return hmac.compare_digest(hash_pw(p, base64.b64decode(h.split("$")[0])), h)


DUMMY = hash_pw("x")


def login(request: Request, email, password):
    ip = request.client.host if request.client else "?"; now = time.time(); t = _tries[ip]
    while t and now - t[0] > 300: t.popleft()
    if len(t) >= 10: raise HTTPException(429, "Too many attempts. Try again in a few minutes.")
    u = db.one("SELECT * FROM users WHERE email=%s", email.lower())
    if not check_pw(password, u["pw"] if u else DUMMY) or not u:          # same time spent for unknown users
        t.append(now); raise HTTPException(401, "Wrong email or password.")
    return dict(token=jwt.encode(dict(sub=u["email"], exp=int(now) + config.TOKEN_HOURS * 3600), config.JWT_SECRET, "HS256"), role=u["role"], email=u["email"])


def decode(token):
    try: e = jwt.decode(token, config.JWT_SECRET, ["HS256"], options=dict(require=["exp", "sub"]))["sub"]
    except jwt.PyJWTError: raise HTTPException(401, "Please sign in again.")
    u = db.one("SELECT email, role FROM users WHERE email=%s", e)          # role is read live, so changes apply at once
    if not u: raise HTTPException(401, "Please sign in again.")
    return u


def user(role="viewer"):
    def dep(c=Depends(bearer)):
        if not c: raise HTTPException(401, "Please sign in.")
        u = decode(c.credentials)
        if RANK[u["role"]] < RANK[role]: raise HTTPException(403, f"This needs the {role} role.")
        return u
    return Depends(dep)
