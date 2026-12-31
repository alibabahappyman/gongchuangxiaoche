"""Loopback-only JPEG and H.264 fanout. Each browser remains authorized by the Nano."""
import http.client
from concurrent.futures import Future
from collections import deque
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
def request(path, headers, feedback=False):
    conn = http.client.HTTPConnection(*ORIGIN, timeout=4)
    ack = None
    try:
        if feedback:
            headers = dict(headers, **{'X-Relay-Window':'ack-v1'})
        conn.request('POST', path, b'', dict(headers, Host='127.0.0.1:8090', Connection='close'))
        # HTTPConnection releases its socket on Connection: close. Retain
        # the write side for frame receipts on the private tunnel only.
        if feedback:
            ack = conn.sock.dup()
        with conn.getresponse() as response:
            response.ack = ack if response.getheader('X-Relay-Window') == 'ack-v1' else None
            yield response
    finally:
        if ack:
            ack.close()
        conn.close()


checking = {}


def allowed(headers):
    # Coalesce simultaneous requests only. Never cache a permission after a check.
    key = (headers['X-Camera-Key'], headers['X-Client-ID'])
    with guard:
        pending = checking.get(key)
        if pending is None:
            checking[key] = Future()
    if pending is not None:
        return pending.result()
    result = None
    try:
        with request('/camera/check/front', headers) as response:
            if response.status in (401, 403):
                result = False
            elif response.status == 200:
                result = json.loads(response.read(64)) == {'ok': True}
    except (OSError, ValueError, http.client.HTTPException):
        pass
    finally:
        with guard:
            checking.pop(key).set_result(result)
    return result


class Channel:
    def __init__(self, path, avc=False):
        self.avc = avc
        self.key = (path,avc)
        self.path = path
        self.cv = threading.Condition()
        self.buffer = deque(maxlen=12) if avc else None
        self.latest = None
        self.closed = False
        self.users = 0

    def pump(self, headers):
        try:
            with request(self.path, headers, feedback=self.path != '/camera/stream/match') as src:
                if src.status != 200 or (self.avc and src.getheader('X-Preview-Codec')!='avc1-annexb'):
                    return
                while True:
                    head = src.read(4)
                    if len(head) != 4:
                        break
                    size, = struct.unpack('>I', head)
                    if not 0 < size <= 4194304:
                        break
                    stamp = src.read(8) if src.getheader('X-Frame-Time') == 'ms' else bytes(8)
                    if len(stamp) != 8:
                        break
                    data = src.read(size)
                    if len(data) != size:
                        break
                    with self.cv:
                        if not self.users:
                            break
                        if src.ack:
                            src.ack.sendall(b'+')
                        self.latest = (head, stamp, data)
                        if self.avc:
                            self.buffer.append(self.latest)
                        self.cv.notify_all()
        except (OSError, ValueError, http.client.HTTPException):
            pass
        finally:
            with guard, self.cv:
                self.closed = True
                self.latest = None
                channels.pop(self.key, None)
                self.cv.notify_all()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_POST(self):
        if not re.fullmatch('/camera/((stream|overlay)/(front|down|obstacle)|stream/match)', self.path):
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
        access = allowed(headers) if headers['X-Camera-Key'] else False
        if not access:
            return self.send_error(503 if access is None else 403)
        self.connection.settimeout(4)
        timed = self.headers.get('X-Frame-Time') == 'ms' and self.path != '/camera/stream/match'
        avc = (self.headers.get('X-Preview-Codec')=='avc1-annexb' and timed
               and self.headers.get('X-Preview-Fps')!='5')
        self.send_response(200)
        if avc:
            self.send_header('X-Preview-Codec','avc1-annexb')
        if timed:
            self.send_header('X-Frame-Time','ms')
        self.send_header('Content-Type', 'application/octet-stream')
        self.send_header('Cache-Control', 'no-store, no-transform')
        self.send_header('X-Accel-Buffering', 'no')
        self.end_headers()
        stop = threading.Event()
        expires = clock() + 2

        def validate():
            nonlocal expires
            while not stop.wait(.9):
                access = allowed(headers)
                if access is None:
                    # Pause at original expiry. One bounded retry without extending access.
                    access = allowed(headers)
                if not access:
                    stop.set()
                    return
                with ch.cv:
                    expires = clock() + 2
                    ch.cv.notify_all()

        with guard:
            ch = channels.get((self.path,avc))
            if ch is None:
                ch = channels[(self.path,avc)] = Channel(self.path,avc)
            with ch.cv:
                ch.users += 1
                if ch.users == 1 and ch.latest is None and not hasattr(ch, 'worker'):
                    upstream = headers.copy()
                    if avc:
                        upstream['X-Preview-Codec'] = 'avc1-annexb'
                    ch.worker = threading.Thread(target=ch.pump, args=(upstream,), daemon=True)
                    ch.worker.start()
                prev = ch.latest
        try:
            threading.Thread(target=validate, daemon=True).start()
            while not stop.is_set():
                with ch.cv:
                    ch.cv.wait_for(lambda: ch.closed or ch.latest is not prev, timeout=.25)
                    # Stop sending at expiry. Keep the socket while the bounded
                    # recheck is in flight, then resume with only the latest frame.
                    while clock() >= expires and not ch.closed and not stop.is_set():
                        ch.cv.wait(.25)
                    if ch.closed or stop.is_set():
                        return
                    if ch.latest is prev:
                        continue
                    # SSH delivers bursts. Preserve contiguous AVC references for each
                    # viewer within a bounded GOP, skipping to live on real overrun.
                    if ch.avc:
                        prev = next((ch.buffer[i+1] for i, item in enumerate(ch.buffer)
                                     if item is prev and i+1 < len(ch.buffer)), ch.latest)
                    else:
                        prev = ch.latest
                head, stamp, data = prev
                self.wfile.write(head + (stamp if timed else b'') + data)
                if self.headers.get('X-Preview-Fps') == '5':
                    stop.wait(.2)
        finally:
            stop.set()
            with ch.cv:
                ch.users -= 1


if __name__ == '__main__':
    ThreadingHTTPServer(('127.0.0.1', 18572), Handler).serve_forever()
