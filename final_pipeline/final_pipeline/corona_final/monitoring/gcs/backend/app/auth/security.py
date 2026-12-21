import base64
import hashlib
import hmac
import json
import os
import time

from fastapi import Depends, HTTPException, Request

from ..config import DATA_DIR

_secret_file = DATA_DIR / "secret.key"
if not _secret_file.exists():
    _secret_file.write_bytes(os.urandom(32))
SECRET = _secret_file.read_bytes()

TOKEN_TTL_S = 12 * 3600
ROLE_RANK = {"observer": 0, "operator": 1, "admin": 2}


def _b64(b: bytes) -> str:
    return base64.urlsafe_b64encode(b).rstrip(b"=").decode()


def _unb64(s: str) -> bytes:
    return base64.urlsafe_b64decode(s + "=" * (-len(s) % 4))


def make_token(username: str, role: str) -> str:
    head = _b64(json.dumps({"alg": "HS256", "typ": "JWT"}).encode())
    body = _b64(json.dumps({"sub": username, "role": role, "exp": time.time() + TOKEN_TTL_S}).encode())
    sig = _b64(hmac.new(SECRET, f"{head}.{body}".encode(), hashlib.sha256).digest())
    return f"{head}.{body}.{sig}"


def decode_token(token: str | None):
    try:
        head, body, sig = token.split(".")
        good = _b64(hmac.new(SECRET, f"{head}.{body}".encode(), hashlib.sha256).digest())
        if not hmac.compare_digest(sig, good):
            return None
        data = json.loads(_unb64(body))
        if data["exp"] < time.time():
            return None
        return data
    except Exception:
        return None


def current_user(request: Request):
    auth = request.headers.get("authorization", "")
    token = auth[7:] if auth.lower().startswith("bearer ") else request.query_params.get("token")
    data = decode_token(token)
    if not data:
        raise HTTPException(401, "Not signed in or session expired")
    return data


def require_role(minimum: str):
    def dep(user=Depends(current_user)):
        if ROLE_RANK[user["role"]] < ROLE_RANK[minimum]:
            raise HTTPException(403, f"Needs {minimum} role")
        return user
    return dep
