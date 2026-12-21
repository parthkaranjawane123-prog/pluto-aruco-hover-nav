"""Manage GUI user accounts.

usage:
  python manage_users.py list
  python manage_users.py add <username> <password> <admin|operator|observer>
  python manage_users.py del <username>
"""
import sys

from app.storage import db

db.init()
a = sys.argv[1:]
if a[:1] == ["list"]:
    for u in db.list_users():
        print(f"{u['username']:<16}{u['role']}")
elif a[:1] == ["add"] and len(a) == 4:
    db.upsert_user(a[1], a[2], a[3]); print("saved", a[1])
elif a[:1] == ["del"] and len(a) == 2:
    db.delete_user(a[1]); print("deleted", a[1])
else:
    print(__doc__)
