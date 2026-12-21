import hashlib
import hmac
import os
import sqlite3
import threading
import time

from ..config import DATA_DIR

DB_PATH = DATA_DIR / "gcs.db"
_lock = threading.Lock()
_conn = sqlite3.connect(DB_PATH, check_same_thread=False)
_conn.row_factory = sqlite3.Row

ITERATIONS = 200_000

DEFAULT_USERS = [
    ("admin", "admin@pluto", "admin"),
    ("operator", "operator@pluto", "operator"),
    ("observer", "observer@pluto", "observer"),
]


def hash_password(password: str, salt: bytes | None = None) -> str:
    salt = salt or os.urandom(16)
    h = hashlib.pbkdf2_hmac("sha256", password.encode(), salt, ITERATIONS)
    return f"pbkdf2${ITERATIONS}${salt.hex()}${h.hex()}"


def verify_password(password: str, stored: str) -> bool:
    try:
        _, iters, salt, digest = stored.split("$")
        h = hashlib.pbkdf2_hmac("sha256", password.encode(), bytes.fromhex(salt), int(iters))
        return hmac.compare_digest(h.hex(), digest)
    except Exception:
        return False


def init():
    with _lock:
        _conn.executescript(
            """
            CREATE TABLE IF NOT EXISTS users(
                username TEXT PRIMARY KEY, pw_hash TEXT NOT NULL,
                role TEXT NOT NULL, created REAL NOT NULL);
            CREATE TABLE IF NOT EXISTS events(
                id INTEGER PRIMARY KEY AUTOINCREMENT, t REAL NOT NULL, kind TEXT NOT NULL,
                level TEXT NOT NULL, drone INTEGER, code TEXT, msg TEXT);
            """
        )
        n = _conn.execute("SELECT COUNT(*) FROM users").fetchone()[0]
        if n == 0:
            for u, p, r in DEFAULT_USERS:
                _conn.execute("INSERT INTO users VALUES(?,?,?,?)", (u, hash_password(p), r, time.time()))
            print("[db] first run: created default users admin / operator / observer "
                  "(passwords are <name>@pluto) - change them with manage_users.py")
        _conn.commit()


def get_user(username: str):
    with _lock:
        return _conn.execute("SELECT * FROM users WHERE username=?", (username,)).fetchone()


def upsert_user(username: str, password: str, role: str):
    assert role in ("admin", "operator", "observer")
    with _lock:
        _conn.execute(
            "INSERT INTO users VALUES(?,?,?,?) ON CONFLICT(username) DO UPDATE SET pw_hash=excluded.pw_hash, role=excluded.role",
            (username, hash_password(password), role, time.time()),
        )
        _conn.commit()


def delete_user(username: str):
    with _lock:
        _conn.execute("DELETE FROM users WHERE username=?", (username,))
        _conn.commit()


def list_users():
    with _lock:
        return [dict(r) for r in _conn.execute("SELECT username, role, created FROM users ORDER BY username")]


def insert_event(ev: dict, kind: str = "event") -> int:
    with _lock:
        cur = _conn.execute(
            "INSERT INTO events(t,kind,level,drone,code,msg) VALUES(?,?,?,?,?,?)",
            (ev["t"], kind, ev["level"], ev.get("drone"), ev.get("code"), ev.get("msg")),
        )
        _conn.commit()
        return cur.lastrowid


def recent_events(limit: int = 300, kind: str | None = None):
    q = "SELECT id,t,kind,level,drone,code,msg FROM events"
    args: list = []
    if kind:
        q += " WHERE kind=?"
        args.append(kind)
    q += " ORDER BY id DESC LIMIT ?"
    args.append(limit)
    with _lock:
        rows = [dict(r) for r in _conn.execute(q, args)]
    return list(reversed(rows))
