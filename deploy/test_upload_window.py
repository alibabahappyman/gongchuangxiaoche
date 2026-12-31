"""Loopback integration tests, no hardware or real account data."""
import sys
import threading
import time
import struct
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch, Mock
import http.client

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import nano_cameras as nano
import camera_fanout as relay


class WindowTests(unittest.TestCase):
    def test_backoff_and_recovery(self):
        w = nano.UploadWindow()
        for delay in [.6]*8 + [.06]*30:
            w.pending.append(0)
            w.acknowledged(delay)
            if delay == .6:
                self.assertGreater(w.interval, .15)
        self.assertLess(w.interval, .06)

    def test_real_handlers(self):
        cam = SimpleNamespace(active=True, cv=threading.Condition(), jpeg={}, subscribe=Mock())
        done = threading.Event()

        def publish():
            n = 0
            while not done.wait(.01):
                with cam.cv:
                    n += 1
                    cam.jpeg[0] = struct.pack('>I', n)
                    cam.cv.notify_all()

        class Quiet(nano.Handler):
            def log_message(self, *args):
                pass

        origin = nano.Server(('127.0.0.1', 0), Quiet)
        proxy = relay.ThreadingHTTPServer(('127.0.0.1', 0), relay.Handler)
        headers = {'X-Camera-Key':'test', 'X-Client-ID':'browser'}
        path = '/camera/stream/front'
        with patch.multiple(nano, team=nano.Team(b'test', b''), accounts=None,
                            args=SimpleNamespace(embed_local=True), cams={'front':cam}, create=True), \
                patch.object(relay, 'ORIGIN', origin.server_address):
            for fn in [origin.serve_forever, proxy.serve_forever, publish]:
                threading.Thread(target=fn, daemon=True).start()
            try:
                with relay.request(path, headers, feedback=True) as src:
                    def read_one(r):
                        size, stamp, n = struct.unpack('>IQI', r.read(16))
                        self.assertEqual(size, 4)
                        self.assertGreater(stamp, 0)
                        return n
                    third = [read_one(src) for _ in range(3)][-1]
                    time.sleep(.35)
                    src.ack.sendall(b'+')
                    self.assertGreater(read_one(src)-third, 15)
                conn = http.client.HTTPConnection(*proxy.server_address, timeout=3)
                conn.request('POST', path, b'', dict(headers, **{'X-Frame-Time':'ms'}))
                with conn.getresponse() as response:
                    self.assertEqual(response.getheader('X-Frame-Time'), 'ms')
                    frames = [read_one(response) for _ in range(12)]
                    self.assertEqual(frames, sorted(set(frames)))
                conn.close()
            finally:
                done.set()
                with cam.cv:
                    cam.active = False
                    cam.cv.notify_all()
                for server in [proxy, origin]:
                    server.shutdown()
                    server.server_close()
