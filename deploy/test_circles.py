"""Synthetic tests for material-circle calibration and saved competition settings."""
import json
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'nano_web_vision'))
from calibration import circle_action
from vision_modules import circle_settings as cfg, material


class Camera:
    def __init__(self):
        self.cv = threading.Condition()
        self.latest = np.full((480,640,3),255,np.uint8)
        cv2.circle(self.latest,(320,240),24,(0,0,255),-1)
        self.rev = 10
        self.active = True
        self.closing = False


class CircleCalibrationTests(unittest.TestCase):
    def test_preview_freeze_and_atomic_task_save(self):
        with tempfile.TemporaryDirectory() as d:
            folder=Path(d)
            cam=Camera()
            first=circle_action(cam,'client',True,{'op':'view','task':'material',
                'params':{'low':18,'high':30,'votes':20}},folder)
            self.assertTrue(first['image'])
            self.assertEqual(first['saved'],cfg.DEFAULT['material'])
            self.assertTrue(any(c[2] in range(21,28) for c in first['circles']))
            self.assertTrue(any(h[3]=='red' for h in first['hits']))
            ref=first['frame']
            cam.rev += 1
            frozen=circle_action(cam,'client',True,{'op':'view','task':'material','frame':ref,
                'params':first['saved']},folder)
            self.assertEqual(ref,frozen['frame'])
            changed={**first['saved'],'low':21,'high':27,'votes':26}
            result=circle_action(cam,'client',True,{'op':'save','task':'material',
                'params':changed,'base':first['saved']},folder)
            self.assertEqual(changed,result['saved'])
            self.assertEqual(changed,cfg.read(folder/'material_circles.json')['material'])
            self.assertEqual(cfg.DEFAULT['turn'],cfg.read(folder/'material_circles.json')['turn'])
            self.assertEqual(1,len(list((folder/'material-circles-history').glob('*.json'))))

    def test_competition_scenes(self):
        from vision_modules import stacking, claw
        cam=Camera()
        tasks={
            'turn': (26,38,lambda: claw.detect_zone_material(cam.latest,claw.select_roi(1),'red')),
            'find': (18,30,lambda: stacking.StackFindTracker().update(cam.latest,'red')),
            'stack': (20,27,lambda: stacking.StackingTracker().update(cam.latest))
        }
        with tempfile.TemporaryDirectory() as d, patch.object(cfg,'active',cfg.DEFAULT.copy()), patch.object(material,'find_material_circles',return_value=[]) as detect:
            folder=Path(d)
            def received():
                args,kwargs=detect.call_args
                return args[1:] or tuple(kwargs[k] for k in ('min_r','max_r','votes'))
            for task,(lo,hi,run) in tasks.items():
                view=circle_action(cam,'test',True,dict(op='view',task=task),folder)
                self.assertEqual(view['saved'],dict(low=lo,high=hi,votes=30))
                run()
                self.assertEqual(received(),(lo,hi,30))
                change=dict(low=lo+1,high=hi-1,votes=24)
                circle_action(cam,'test',True,dict(op='save',task=task,base=view['saved'],params=change),folder)
                cfg.active=cfg.read(folder/'material_circles.json')
                run()
                self.assertEqual(received(),(lo+1,hi-1,24))

    def test_same_color_prefers_base(self):
        cam=Camera()
        with patch.object(material,'find_material_circles',return_value=[(321,241,15),(320,240,24)]):
            self.assertEqual([h['r'] for h in material.detect_materials(cam.latest)],[24])

    def test_validation_rejects_inverted_range(self):
        with self.assertRaises(ValueError):
            cfg.validate({'low':30,'high':20,'votes':30})


if __name__=='__main__':
    unittest.main()
