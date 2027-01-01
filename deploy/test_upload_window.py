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
    def test_recovery_after_stalled_window(self):
        w = nano.UploadWindow()
        for delay in [.1]*6 + [3.3]*3 + [.1]*5:
            w.pending.append(0)
            w.acknowledged(delay)
        self.assertLess(w.interval, .1)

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


class BudgetTests(unittest.TestCase):
    def test_isolated_stall_and_short_spike(self):
        b = nano.RelayBudget()
        for t in range(5):
            for cam in ('front','down','obstacle'):
                b.pace(cam, cam, 3000, .6 if cam=='front' or t==2 else .22, t)
        self.assertEqual(b.rate,2100000)

    def test_priority_expiry_and_mixed_codecs(self):
        budget = nano.RelayBudget()
        def pace(feed, t=1):
            return budget.pace(feed, feed.split('.')[0], 10000, .1, t)
        for name in ('down','obstacle','front'):
            pace(name)
        budget.select('viewer','front',False,1)
        budget.select('controller','down',True,1)
        self.assertAlmostEqual(pace('down')*2, pace('front'))
        self.assertEqual(pace('front'), pace('obstacle'))
        pace('down.jpeg')
        self.assertEqual(pace('down'), pace('front'))
        budget.remove('down.jpeg')
        budget.select('controller','obstacle',True,2)
        self.assertAlmostEqual(pace('obstacle',2)*2, pace('down',2))
        self.assertEqual(pace('obstacle',8), pace('down',8))

    def test_rate_and_cleanup(self):
        b = nano.RelayBudget()
        for t in range(10):
            b.pace('a','down',10000,.5,t)
        self.assertEqual(b.rate,750000)
        for t in range(10,40):
            b.pace('a','down',10000,.08,t)
        self.assertEqual(b.rate,3400000)
        b.remove('a')
        self.assertFalse(b.feeds)
        self.assertEqual(b.rate,2100000)

    def test_pacing_uses_payload_and_skips_direct(self):
        with patch.object(nano, 'relay_budget', nano.RelayBudget()):
            direct = nano.UploadWindow()
            direct.sent(100000)
            self.assertFalse(nano.relay_budget.feeds)
            w = nano.UploadWindow(camera='front')
            w.sent(100000)
            self.assertGreater(w.next_send-w.pending[0],.3)
            w.close()
            self.assertFalse(nano.relay_budget.feeds)
