"""Test the Nano and ECS HTTP path with a stand-in for the Jetson hardware."""
import http.client
import struct
import sys
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import nano_cameras as nano
import hd_encoder
import camera_fanout as relay


class Fake:
    instances = 0

    def __init__(self, image, max_width):
        Fake.width = max_width
        Fake.instances += 1
        self.seq = 0

    def encode(self, image):
        self.seq += 1
        return b'video'

    def encode_relay(self, image, rtt, now):
        return self.encode(image)

    def close(self):
        pass


class Preview(unittest.TestCase):
    def test_shared_stream(self):
        for profile, width in [('fast',320), ('normal',640), ('hd',1280)]:
            with self.subTest(profile=profile):
                self.check_stream(profile, width)
                self.doCleanups()

    def check_stream(self, profile, width):
        class Quiet(nano.Handler):
            def log_message(self, *args):
                pass

        cam = SimpleNamespace(active=True, cv=threading.Condition(), latest=object(), rev=1,
                              profile=profile, jpeg={0:b'jpeg'}, subscribe=lambda *args: None)
        stop = threading.Event()

        def feed():
            while not stop.wait(.02):
                with cam.cv:
                    cam.latest = object()
                    cam.cv.notify_all()

        origin = nano.Server(('127.0.0.1',0),Quiet)
        proxy = relay.ThreadingHTTPServer(('127.0.0.1',0),relay.Handler)
        Fake.instances = 0
        with patch.multiple(nano,team=nano.Team(b'test', b''),accounts=None,
                            args=SimpleNamespace(embed_local=True),cams={'front':cam},create=True), \
             patch.object(relay,'ORIGIN',origin.server_address), \
             patch.object(hd_encoder,'Encoder',Fake):
            for fn in (feed,origin.serve_forever,proxy.serve_forever):
                threading.Thread(target=fn,daemon=True).start()
            def watch(client, codec, token='test'):
                conn = http.client.HTTPConnection(*proxy.server_address,timeout=3)
                self.addCleanup(conn.close)
                conn.request('POST','/camera/stream/front',b'',{'X-Frame-Time':'ms',
                             'X-Camera-Key':token,'X-Client-ID':client,'X-Preview-Codec':codec})
                response=conn.getresponse()
                self.addCleanup(response.close)
                return response

            try:
                codec='avc1-annexb'
                self.assertEqual(watch('x',codec,'bad').status,403)
                a,b=watch('a',codec),watch('b',codec)
                jpg=watch('c','')
                self.assertIsNone(jpg.getheader('X-Preview-Codec'))
                self.assertEqual(jpg.read(16)[12:],b'jpeg')
                for src in (a,b):
                    self.assertEqual(src.getheader('X-Preview-Codec'),codec)
                    last=0
                    for _ in range(9):
                        size,stamp,n,data=struct.unpack('>IQI5s',src.read(21))
                        self.assertEqual((size,data),(9,b'video'))
                        self.assertGreater(stamp,0)
                        self.assertGreater(n,last)
                        last=n
                self.assertEqual(Fake.instances,1)
                self.assertEqual(Fake.width,width)
            finally:
                stop.set()
                with cam.cv:
                    cam.active=False
                    cam.cv.notify_all()
                for server in (origin,proxy):
                    server.shutdown()
                    server.server_close()
