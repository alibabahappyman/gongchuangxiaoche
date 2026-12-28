"""No camera, network, serial or live config required."""
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'nano_web_vision'))
from calibration import ring_action
from recognize import Task
from vision_modules import ring, ring_settings as cfg, yolo_ring


class Bench:
    profile = 'fast'

    def configure(self, action, opts):
        self.task = Task(opts['mode'], opts['target'])


class RingTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name)
        self.cam = Bench()
        self.params = dict(cfg.DEFAULT, stable=2, tolerance=4)
        self.frame = np.zeros((480,640,3),np.uint8)

    def run_op(self, op, edit=True):
        return ring_action(self.cam, edit, dict(op=op, params=self.params, base=cfg.DEFAULT), self.path)

    def frame_with(self, digits, shift=0):
        boxes = [dict(digit=d,x=100*d+shift,y=152,w=40,h=40,conf=.91) for d in digits]
        with patch.object(ring,'_USE_YOLO_DIGIT',True), patch.object(yolo_ring,'detect',return_value=boxes) as detect:
            result = self.cam.task.run(self.frame)[1]
            detect.assert_called_once_with(self.frame,self.params['conf'],self.params['nms'])
            return result

    def test_coarse(self):
        self.run_op('coarse7')
        self.frame_with([2,2])
        self.frame_with([2])
        self.assertIn('稳定 1/2',self.frame_with([2],6))
        self.assertIn('020601522',self.frame_with([2],6))
        self.assertFalse((self.path/'ring7.json').exists())

    def test_fine(self):
        self.run_op('fine7')
        for i in range(35):
            self.frame_with([2])
        self.assertFalse(self.cam.task.done)
        self.frame_with([1,2,3])
        self.frame_with([1,2,2,3])
        self.assertIn('稳定 1/2',self.frame_with([3,1,2]))
        self.assertIn('020001522',self.frame_with([1,2,3]))

    def test_timeout(self):
        self.run_op('fine7')
        self.cam.task.t._digit_attempts = 89
        self.assertIn('000000000',self.frame_with([]))

    def test_save(self):
        with self.assertRaises(ValueError):
            self.run_op('save',False)
        self.params['conf'] = 1.5
        with self.assertRaises(ValueError):
            self.run_op('save')
        self.params['conf'] = .65
        saved = self.run_op('save')
        self.assertEqual(saved['history'][0]['params'],cfg.DEFAULT)
        with self.assertRaises(ValueError):
            self.run_op('save')
        with patch.object(cfg,'__file__',str(self.path/'vision_modules/ring_settings.py')):
            (self.path/'config').mkdir()
            (self.path/'ring7.json').rename(self.path/'config/ring7.json')
            self.assertEqual(ring.RingTracker().digit_settings,self.params)
            (self.path/'config/ring7.json').write_text('bad')
            self.assertEqual(ring.RingTracker().digit_settings,cfg.DEFAULT)

    def test_threshold(self):
        out = np.array([[[100],[110],[40],[40],[.1],[.6],[.1]]],dtype=np.float32)
        self.assertEqual(yolo_ring._postprocess(out,1,0,0,.65,.45),[])
        self.assertEqual(yolo_ring._postprocess(out,1,0,0)[0]['digit'],2)


if __name__ == '__main__':
    unittest.main()
