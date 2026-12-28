"""Loopback-only JPEG fanout. Each browser remains authorized by the Nano."""
import http.client
import contextlib
import json
import re
import struct
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

ORIGIN = ('127.0.0.1', 18090)
clock = time.monotonic
channels = {}
guard = threading.Lock()
slots = threading.BoundedSemaphore(48)


@contextlib.contextmanager
def request(path, headers):
    conn = http.client.HTTPConnection(*ORIGIN, timeout=4)
    try:
        conn.request('POST', path, b'', dict(headers, Host='127.0.0.1:8090', Connection='close'))
        with conn.getresponse() as response:
            yield response
    finally:
        conn.close()


def allowed(headers):
    try:
        with request('/camera/check/front', headers) as response:
            return response.status == 200 and json.loads(response.read(64)) == {'ok': True}
    except (OSError, ValueError, http.client.HTTPException):
        return False


class Channel:
    def __init__(self, path):
        self.path = path
        self.cv = threading.Condition()
        self.latest = None
        self.closed = False
        self.users = 0

    def pump(self, headers):
        try:
            with request(self.path, headers) as src:
                if src.status != 200:
                    return
                while True:
                    head = src.read(4)
                    if len(head) != 4:
                        break
                    size, = struct.unpack('>I', head)
                    if not 0 < size <= 4194304:
                        break
                    data = src.read(size)
                    if len(data) != size:
                        break
                    with self.cv:
                        if not self.users:
                            break
                        self.latest = head + data
                        self.cv.notify_all()
        except (OSError, ValueError, http.client.HTTPException):
            pass
        finally:
            with guard, self.cv:
                self.closed = True
                self.latest = None
                channels.pop(self.path, None)
                self.cv.notify_all()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_POST(self):
        if not re.fullmatch('/camera/(stream|overlay)/(front|down|obstacle)', self.path):
            return self.send_error(404)
        if not slots.acquire(False):
            return self.send_error(503)
        try:
            self.serve_feed()
        except OSError:
            pass
        finally:
            slots.release()

    def serve_feed(self):
        headers = {k:self.headers.get(k, '') for k in ('X-Camera-Key', 'X-Client-ID')}
        if not headers['X-Camera-Key'] or not allowed(headers):
            return self.send_error(403)
        self.connection.settimeout(4)
        self.send_response(200)
        self.send_header('Content-Type', 'application/octet-stream')
        self.send_header('Cache-Control', 'no-store, no-transform')
        self.send_header('X-Accel-Buffering', 'no')
        self.end_headers()
        stop = threading.Event()
        expires = clock() + 2

        def validate():
            nonlocal expires
            while not stop.wait(.9):
                if not allowed(headers):
                    stop.set()
                    return
                expires = clock() + 2

        threading.Thread(target=validate, daemon=True).start()
        with guard:
            ch = channels.get(self.path)
            if ch is None:
                ch = channels[self.path] = Channel(self.path)
            with ch.cv:
                ch.users += 1
                if ch.users == 1 and ch.latest is None and not hasattr(ch, 'worker'):
                    ch.worker = threading.Thread(target=ch.pump, args=(headers,), daemon=True)
                    ch.worker.start()
                prev = ch.latest
        try:
            while not stop.is_set() and clock() < expires:
                with ch.cv:
                    ch.cv.wait_for(lambda: ch.closed or ch.latest is not prev, timeout=.25)
                    if ch.closed or stop.is_set() or clock() >= expires:
                        return
                    if ch.latest is prev:
                        continue
                    prev = ch.latest
                self.wfile.write(prev)
                if self.headers.get('X-Preview-Fps') == '5':
                    stop.wait(.2)
        finally:
            stop.set()
            with ch.cv:
                ch.users -= 1


if __name__ == '__main__':
    ThreadingHTTPServer(('127.0.0.1', 18572), Handler).serve_forever()
