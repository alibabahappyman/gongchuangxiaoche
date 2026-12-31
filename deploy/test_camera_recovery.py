import unittest
from unittest.mock import patch
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import nano_cameras as nano
import camera_fanout as relay


class ControlAndCapture(unittest.TestCase):
    @patch("camera_team.time.monotonic")
    def test_grace_and_handoff(self, clock):
        t = nano.Team(b"key", b"view")
        clock.return_value = 0
        t.control("claim", "admin", "a")
        clock.return_value = 19
        self.assertTrue(t.control("status", "admin", "a")["mine"])
        t.control("takeover", "admin", "b")
        ticket = t.control("status", "admin", "a")["ticket"]
        t.control("approve", "admin", "a", ticket)
        clock.return_value = 38
        state = t.control("status", "admin", "a")
        self.assertFalse(state["mine"])
        self.assertTrue(state["occupied"])
        clock.return_value = 39
        self.assertFalse(t.control("status", "admin", "b")["occupied"])

    @patch("camera_team.time.monotonic")
    def test_online_and_close(self, clock):
        t = nano.Team(b"key", b"view")
        accounts = nano.Accounts(None)
        clock.return_value = 0
        token = accounts.issue(t, "admin", "a").encode()
        t.control("claim", "admin", "a")
        for i in range(1, 20):
            clock.return_value = i * 10
            self.assertTrue(t.control("status", "admin", "a")["mine"])
        accounts.logout(t, token, "a")
        self.assertTrue(t.control("claim", "admin", "b")["mine"])
        t.control("release", "admin", "b")
        self.assertFalse(t.control("status", "admin", "a")["occupied"])

    @patch("cameras.spawn")
    def test_usb(self, spawn):
        cam = nano.Camera("down", "/dev/cam_down", False)
        cam.active = True
        cam.profile = "hd"
        cam.latest = object()
        with patch.object(cam, "device_id", return_value=(1, 2)):
            cam.recover_usb(cam.rev)
        self.assertTrue(cam.active and not cam.recovering)
        self.assertEqual(cam.profile, "hd")
        self.assertIsNone(cam.latest)
        with patch.object(cam, "device_id", return_value=None), patch.object(cam.cv, "wait", side_effect=lambda *args:cam.configure("close", {})):
            cam.recover_usb(cam.rev)
        self.assertTrue(cam.closing)

    def test_unavailable(self):
        with patch.object(relay, "request", side_effect=TimeoutError):
            self.assertIsNone(relay.allowed({"X-Camera-Key":"test","X-Client-ID":"a"}))
            self.assertFalse(relay.checking)
