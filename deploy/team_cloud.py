"""Team storage behind nginx. Nano remains the authority for live membership."""
import http.client
import json
import re
import sqlite3
import time
from contextlib import closing
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

DB = '/var/lib/yyb-team/team.sqlite'
ORIGINS = {'https://8.217.153.127', 'http://127.0.0.1:18178',
           'http://127.0.0.1:18179', 'http://127.0.0.1:8090'}
FIELDS = set('task-input start-zone route-b route-a distance-wheel distance-ratio distance-accel clearance-disk clearance-qr clearance-rough clearance-place grip-angle push push-speed push-accel lift lift-speed lift-accel pan pan-time'.split())


def init():
    with closing(sqlite3.connect(DB)) as db:
        db.executescript("""
        CREATE TABLE IF NOT EXISTS plans(id INTEGER PRIMARY KEY, name TEXT, rev INTEGER,
          member TEXT, at INTEGER, payload TEXT, UNIQUE(name,rev));
        CREATE TABLE IF NOT EXISTS events(id INTEGER PRIMARY KEY, member TEXT,
          at INTEGER, kind TEXT, msg TEXT);
        """)


def member(token, client):
    if not re.fullmatch(r'session\.[A-Za-z0-9_-]{43}',token) or not re.fullmatch('[0-9a-f]{32}',client):
        return
    with closing(http.client.HTTPConnection('127.0.0.1',18090,timeout=5)) as conn:
        conn.request('POST','/camera/status/front',b'{}',{'X-Camera-Key':token,
                     'X-Client-ID':client,'Host':'127.0.0.1:8090'})
        response = conn.getresponse()
        if response.status==403:
            return
        if response.status!=200:
            raise OSError()
        access = json.loads(response.read())['access']
        if access['allowed']:
            return access['member']


def clean(s,n):
    if not isinstance(s,str) or not 0<len(s.strip())<=n or not s.isprintable():
        raise ValueError()
    return s.strip()


def handle(data, who):
    op = data['op']
    now = int(time.time()*1000)
    with closing(sqlite3.connect(DB)) as db, db:
        db.row_factory = sqlite3.Row
        if op=='plans':
            rows = db.execute('SELECT name,rev,member,at,payload FROM plans ORDER BY id DESC LIMIT 100')
            return [dict(name=r[0],rev=r[1],member=r[2],at=r[3],values=json.loads(r[4])) for r in rows]
        if op=='events':
            return [dict(r) for r in db.execute('SELECT member,at,kind,msg FROM events ORDER BY id DESC LIMIT 500')]
        rev = None
        if op=='share':
            name = clean(data['name'],40)
            values = data['values']
            if not isinstance(values,dict) or set(values)!=FIELDS or not all(isinstance(v,str) and len(v)<=64 and v.isprintable() for v in values.values()):
                raise ValueError()
            if not re.fullmatch(r'[1-6]{3}\+[123]{3}\+[1-6]{3}\+[123]{3}',values['task-input']):
                raise ValueError()
            db.execute('BEGIN IMMEDIATE')
            rev = db.execute('SELECT coalesce(max(rev),0)+1 FROM plans WHERE name=?',(name,)).fetchone()[0]
            db.execute('INSERT INTO plans(name,rev,member,at,payload) VALUES(?,?,?,?,?)',
                       (name,rev,who,now,json.dumps(values)))
            kind,msg = '方案','分享 '+name+' v'+str(rev)
        elif op=='event':
            kind,msg = data['kind'],clean(data['msg'],180)
            if kind not in ('视觉','运行','任务'):
                raise ValueError()
        else:
            raise ValueError()
        db.execute('INSERT INTO events(member,at,kind,msg) VALUES(?,?,?,?)',(who,now,kind,msg))
        db.execute('DELETE FROM events WHERE id <= (SELECT max(id)-500 FROM events)')
        return {'rev':rev}


class Handler(BaseHTTPRequestHandler):
    def reply(self, code, message, data=None):
        raw = json.dumps(dict(code=code,message=message,data=data)).encode()
        self.send_response(code)
        if self.headers.get('Origin') in ORIGINS:
            self.send_header('Access-Control-Allow-Origin',self.headers['Origin'])
            self.send_header('Access-Control-Allow-Headers','Content-Type, X-Camera-Key, X-Client-ID')
            self.send_header('Access-Control-Allow-Methods','POST, OPTIONS')
            self.send_header('Access-Control-Max-Age','600')
        self.send_header('Content-Type','application/json')
        self.send_header('Cache-Control','no-store')
        self.send_header('Content-Length',str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def do_OPTIONS(self):
        self.reply(200,'ok')

    def do_POST(self):
        if self.headers.get('Origin') not in ORIGINS:
            return self.reply(403,'来源无效')
        try:
            size = int(self.headers.get('Content-Length','0'))
            if not 0<size<=8192:
                raise ValueError()
            data = json.loads(self.rfile.read(size))
            who = member(self.headers.get('X-Camera-Key',''),self.headers.get('X-Client-ID',''))
            if not who:
                return self.reply(403,'请使用团队账号重新登录')
            self.reply(200,'success',handle(data,who))
        except (TypeError,KeyError,ValueError,RecursionError):
            self.reply(400,'请检查方案名称和参数')
        except (sqlite3.Error,OSError,http.client.HTTPException):
            self.reply(503,'无法连接团队服务，请检查 Nano 公网连接')


if __name__=='__main__':
    init()
    ThreadingHTTPServer(('127.0.0.1',18571),Handler).serve_forever()
