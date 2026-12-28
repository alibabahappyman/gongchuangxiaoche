import sys, tempfile, threading, unittest
from pathlib import Path
from unittest.mock import patch
import cv2
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'nano_web_vision'))
from calibration import circle_action
from vision_modules import align, align_settings as cfg


class DiscTest(unittest.TestCase):
    def test_disc(self):
        self.cv = threading.Condition()
        self.rev, self.active, self.closing = 1, True, False
        self.latest = np.zeros((480,640,3),np.uint8)
        cv2.circle(self.latest,(320,240),170,(255,255,255),-1,cv2.LINE_AA)
        with tempfile.TemporaryDirectory() as d, patch.object(cfg,'active',cfg.DEFAULT.copy()):
            def call(edit=False, **opts):
                return circle_action(self,'test',edit,dict(tool='disc',**opts),Path(d))
            result = call()
            x,y,r = result['circles'][0]
            self.assertLess(max(abs(x-320),abs(y-240),abs(r-170)),6)
            tracker = align.AlignTracker()
            with patch.object(align.time,'monotonic',side_effect=[0,.13,.26,.39,.52]):
                packets = [tracker.update(self.latest) for i in range(5)]
            self.assertEqual(packets,[None]*4+[result['packet']])
            self.latest = np.zeros_like(self.latest)
            self.assertFalse(call()['circles'])
            self.assertEqual(call(frame=result['frame'])['packet'],result['packet'])
            args=dict(op='save',base=cfg.DEFAULT,params=dict(cfg.DEFAULT,low=150))
            with self.assertRaises(ValueError):
                call(**args)
            call(True,**args)
            self.assertEqual(cfg.read(Path(d)/'align.json'),args['params'])
            with self.assertRaises(ValueError):
                call(True,**args)
            self.assertFalse((Path(d)/'material_circles.json').exists())


if __name__ == '__main__':
    unittest.main()
