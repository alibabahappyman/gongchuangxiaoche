"""Nano-local accounts. Passwords never cross the camera API after login."""
import hashlib
import secrets
import sqlite3
import threading
import time
from collections import deque
from contextlib import closing

SLOTS = {'vision':'admin', 'control01':'1', 'control02':'2', 'control03':'3'}


def derive(password, salt):
    return hashlib.scrypt(password.encode(), salt=salt, n=32768, r=8, p=2,
                          maxmem=67108864, dklen=32)


class Accounts:
    def __init__(self, path):
        self.path = path
        self.gate = threading.Lock()
        self.attempts = deque()
        self.sessions = {}

    def authenticate(self, user, password):
        if not isinstance(user, str) or not isinstance(password, str) or len(password)>128:
            return None
        if not self.gate.acquire(False):
            raise BlockingIOError()
        try:
            now = time.monotonic()
            while self.attempts and now-self.attempts[0]>60:
                self.attempts.popleft()
            if len(self.attempts)>=12:
                raise BlockingIOError()
            self.attempts.append(now)
            with closing(sqlite3.connect(self.path.as_uri()+'?mode=ro', uri=True)) as db:
                row = db.execute('SELECT salt, verifier FROM users WHERE username=?',(user,)).fetchone()
            candidate = derive(password, row[0] if row else bytes(16))
            if row and secrets.compare_digest(candidate,row[1]) and user in SLOTS:
                self.attempts.pop()
                return SLOTS[user]
        finally:
            self.gate.release()

    # Session methods run under the same lock as Team.refresh and Team.control.
    def issue(self, team, slot, client):
        if slot not in team.names:
            return None
        now = time.monotonic()
        self.sessions = {k:v for k,v in self.sessions.items() if v[1]>now and team.valid(v[0])}
        if len(self.sessions)>=128:
            del self.sessions[next(iter(self.sessions))]
        token = 'session.'+secrets.token_urlsafe(32)
        self.sessions[token.encode()] = ((slot,client,team.hashes.get(slot)), now+8*3600)
        return token

    def identify(self, team, token, client):
        entry = self.sessions.get(token)
        if entry:
            actor, expiry = entry
            if expiry<=time.monotonic() or not team.valid(actor):
                self.sessions.pop(token,None)
            elif actor[1]==client:
                return actor[0]

    def logout(self, team, token, client):
        if self.identify(team,token,client):
            actor = self.sessions.pop(token)[0]
            if team.owner == actor:
                team.owner = team.pending = None
            elif team.pending and team.pending[0] == actor:
                team.pending = None
