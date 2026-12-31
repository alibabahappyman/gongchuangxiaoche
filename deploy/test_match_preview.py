"""Offline tests for the authenticated match preview. No devices or sockets."""
import io
import sys
import unittest
import struct
from pathlib import Path
from unittest.mock import Mock, patch, MagicMock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import nano_cameras as nano


class MatchPreview(unittest.TestCase):
    def setUp(self):
        self.h = Mock()
        self.h.headers = {}
        self.h.wfile = io.BytesIO()
        self.conn = MagicMock()
        self.src = self.conn.return_value.getresponse.return_value.__enter__.return_value
        self.src.status = 200
        self.src.get_content_type.return_value = 'multipart/x-mixed-replace'
        for ctx in (patch('http.client.HTTPConnection', self.conn),
                    patch.object(nano, 'vision_mode', return_value='match'),
                    patch.object(nano, 'team', Mock(), create=True),
                    patch.object(nano.Path, 'exists', return_value=False)):
            ctx.start()
            self.addCleanup(ctx.stop)

    def test_frames(self):
        jpeg = b'\xff\xd8test\xff\xd9'
        part = b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: 8\r\n\r\n'+jpeg+b'\r\n'
        src = io.BytesIO(part*2+part[:-6])
        self.src.read.side_effect = src.read
        self.src.readline.side_effect = src.readline
        nano.Handler.match_stream(self.h, b'test')
        self.assertEqual(self.h.wfile.getvalue(), (struct.pack('>I',8)+jpeg)*2)
        self.conn.return_value.close.assert_called_once()

    def test_denied(self):
        self.h.path = '/camera/stream/match'
        self.h.identify.return_value = None
        nano.Handler.do_POST(self.h)
        self.assertEqual(self.h.reply.call_args[0][1],403)
        self.conn.assert_not_called()

    def test_debug(self):
        nano.vision_mode.return_value = 'debug'
        nano.Handler.match_stream(self.h,b'test')
        self.h.reply.assert_called_once_with({},409)
        self.conn.assert_not_called()


if __name__ == '__main__':
    unittest.main()
