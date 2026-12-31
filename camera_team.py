"""Identity and single-operator lease. Caller serializes mutations."""
import hashlib
import json
import secrets
import time
from pathlib import Path


class Team:
    LEASE_SECONDS = 20

    def __init__(self, key, viewer, path=None):
        self.key, self.viewer, self.path = key, viewer, path
        self.owner = self.pending = None
        self.expires = 0
        self.refresh()

    def refresh(self):
        data = json.loads(Path(self.path).read_text()) if self.path else {}
        members = data.get('members', data)
        self.names = {'admin': data.get('admin', '视觉管理员'), 'view': '观看者'}
        self.hashes = {}
        for slot, entry in members.items():
            if slot not in ('1','2','3'):
                raise ValueError('Invalid member')
            if isinstance(entry, str):
                entry = dict(digest=entry)
            if entry.get('enabled', True):
                self.hashes[slot] = entry['digest']
                self.names[slot] = entry.get('name', '电控 ' + slot)

    def identify(self, supplied):
        if secrets.compare_digest(supplied, self.key):
            return 'admin'
        if self.viewer and secrets.compare_digest(supplied, self.viewer):
            return 'view'
        digest = hashlib.sha256(supplied).hexdigest()
        for slot, expected in self.hashes.items():
            if secrets.compare_digest(expected, digest):
                return slot

    def valid(self, actor):
        return actor[0] in self.names and self.hashes.get(actor[0]) == actor[2]

    def control(self, action, identity, client, ticket=None):
        now = time.monotonic()
        actor = (identity, client, self.hashes.get(identity))
        if self.owner and (now >= self.expires or not self.valid(self.owner)):
            self.owner = self.pending = None
        if self.pending and (now >= self.pending[1] or not self.valid(self.pending[0])):
            self.pending = None
        allowed = identity != 'view'
        if action != 'status' and not allowed:
            raise ValueError('观看码仅供预览')
        if action == 'claim':
            if self.owner and self.owner != actor:
                raise ValueError('已有其他队员控制相机')
            self.owner = actor
        elif action == 'takeover':
            if not self.owner or self.owner == actor:
                raise ValueError('控制权已变化，请刷新后重试')
            if self.pending:
                raise ValueError('已有接管申请，请稍后重试')
            self.pending = (actor, now+30, secrets.token_hex(12))
        elif action == 'cancel':
            if self.pending and self.pending[0] == actor:
                self.pending = None
        elif action != 'status' and self.owner != actor:
            raise ValueError('请先申请控制权')
        if action in ('approve','reject'):
            if not self.pending or self.pending[2] != ticket:
                raise ValueError('申请已失效')
            if action == 'approve':
                self.owner, self.expires = self.pending[0], now+self.LEASE_SECONDS
            self.pending = None
        if action == 'release':
            self.owner = self.pending = None
        mine = self.owner == actor
        if mine:
            self.expires = now+self.LEASE_SECONDS
        return dict(member=self.names[identity], allowed=allowed, mine=mine,
                    holder=self.names[self.owner[0]] if self.owner else None,
                    occupied=bool(self.owner), waiting=bool(self.pending and self.pending[0]==actor),
                    applicant=self.names[self.pending[0][0]] if self.pending else None,
                    ticket=self.pending[2] if self.pending and mine else None)
