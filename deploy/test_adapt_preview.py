import sys
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import nano_cameras as nano


class Adaptation(unittest.TestCase):
    def setUp(self):
        with patch("cameras.spawn"):
            self.cams = {n: nano.Camera(n, "", False) for n in ("front", "down", "obstacle")}
        for c in self.cams.values():
            c.active = True
            c.profile = "hd"

    def test_any_order(self):
        for n in self.cams:
            self.setUp()
            c = self.cams[n]
            self.assertTrue(nano.adapt_preview(self.cams, c, c.rev))
            self.assertEqual([x.profile for x in self.cams.values()], ["fast", "hd", "hd"])
            self.assertTrue(self.cams["front"].adapted)

    def test_recognition_and_bounded_retry(self):
        self.cams["front"].mode = "qr"
        c = self.cams["down"]
        for expected in ("normal", "fast"):
            self.assertTrue(nano.adapt_preview(self.cams, c, c.rev))
            self.assertEqual(c.profile, expected)
        self.assertFalse(nano.adapt_preview(self.cams, c, c.rev))
        c.mode = "fine"
        c.profile = "hd"
        self.assertFalse(nano.adapt_preview(self.cams, c, c.rev))
        self.assertEqual(self.cams["front"].profile, "hd")

    def test_single_and_stale(self):
        c = self.cams["down"]
        nano.adapt_preview(self.cams, c, c.rev-1)
        self.assertEqual(self.cams["front"].profile, "hd")
        self.assertFalse(nano.adapt_preview({"down": c}, c, c.rev))
