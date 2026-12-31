"""Run with python deploy/test_camera_fanout.py. Loopback only, no hardware."""
import http.client
import struct
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import camera_fanout as relay

active = {'a','b','c'}
sources = 0
delay_check = threading.Event()


class Origin(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self,*args):
        pass

    def do_POST(self):
        global sources
        user = self.headers.get('X-Client-ID')
        if user not in active or self.headers.get('X-Camera-Key') != user:
            return self.send_error(403)
        if self.path == '/camera/check/front' and user == 'a' and delay_check.is_set():
            delay_check.clear()
            time.sleep(1.8)
        self.send_response(200)
        if self.path == "/camera/check/front":
            self.send_header("Content-Length","12")
        else:
            self.send_header("Connection","close")
        self.end_headers()
        if self.path == '/camera/check/front':
            self.wfile.write(b'{"ok": true}')
            return
        sources += 1
        try:
            for n in range(500):
                self.wfile.write(struct.pack('>II',4,n))
                time.sleep(.025)
        except OSError:
            pass


def serve(handler):
    server = ThreadingHTTPServer(('127.0.0.1',0),handler)
    threading.Thread(target=server.serve_forever,daemon=True).start()
    return server


def watch(user):
    conn = http.client.HTTPConnection(*proxy.server_address,timeout=5)
    headers = {'X-Client-ID':user,'X-Camera-Key':user}
    if user == 'c':
        headers['X-Preview-Fps']='5'
    conn.request('POST','/camera/stream/front',b'',headers)
    return conn.getresponse()


def frame(r):
    size,n = struct.unpack('>II',r.read(8))
    assert size == 4
    return n


if __name__ == '__main__':
    origin = serve(Origin)
    relay.ORIGIN = origin.server_address
    proxy = serve(relay.Handler)
    a,b,c = map(watch,'abc')
    assert watch('z').status == 403
    assert all(r.status==200 for r in (a,b,c))
    start = frame(c)
    assert frame(c)-start >= 3
    assert sources == 1
    active.remove('b')
    t = time.monotonic()
    b.read()
    assert time.monotonic()-t < 2.5
    assert frame(a) < frame(a) and sources == 1
    a.close()
    c.close()
    time.sleep(.8)
    assert not relay.channels
    with watch('a') as r:
        assert frame(r)>=0 and sources == 2
        delay_check.set()
        begin=time.monotonic()
        while time.monotonic()-begin < 2.3:
            frame(r)
        assert not delay_check.is_set() and sources == 2
    print('PASS: shared source, slow viewer, denied viewer, revocation, cleanup, reconnect')
