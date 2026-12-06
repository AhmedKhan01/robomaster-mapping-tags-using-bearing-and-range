"""Calibrated preview/stationary paths with a fake SDK; no real robot."""
import contextlib
import csv
import io
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import cv2
import numpy as np
from test_collector_stationary import FakeChassis,FakeCamera,FakeSensor,FakeWriter
from test_calibrated_vision import K,DIST
import collect_robot_calibrated


class TestCalibratedCollector(unittest.TestCase):
    def exercise(self, mode):
        chassis=FakeChassis()
        ep=SimpleNamespace(chassis=chassis,camera=FakeCamera(),sensor=FakeSensor(),
                           initialize=lambda **kw:None,close=lambda:None)
        sdk=SimpleNamespace(robot=SimpleNamespace(Robot=lambda:ep),camera=SimpleNamespace(STREAM_720P='720p'))
        with tempfile.TemporaryDirectory() as tmp:
            out=Path(tmp)/'run'
            path=Path(tmp)/'camera.npz'
            np.savez(path,K=K,dist=DIST,image_size=[1280,720],family='tag36h11')
            argv=['collect_robot_calibrated.py','--calibration',str(path),'--out',str(out),*mode]
            with patch.dict(sys.modules,{'robomaster':sdk}),patch.object(sys,'argv',argv), \
                    patch.object(cv2,'imshow'),patch.object(cv2,'waitKey',return_value=-1), \
                    patch.object(cv2,'destroyAllWindows'),patch.object(cv2,'VideoWriter',FakeWriter), \
                    contextlib.redirect_stdout(io.StringIO()):
                collect_robot_calibrated.main()
            used=json.loads((out/'camera_calibration_used.json').read_text())
            np.testing.assert_array_equal(used['K'],K)
            self.assertFalse((out/'metadata.json').exists())
            self.assertTrue(all(c['x']==c['y']==c['z']==0 for c in chassis.commands))
            if '--stationary' in mode:
                with (out/'frames.csv').open() as f: rows=list(csv.DictReader(f))
                self.assertEqual(len(rows),1)
                self.assertEqual(rows[0]['location'],'halfway')
            else:
                self.assertFalse((out/'frames.csv').exists())

    def test_calibrated_preview_no_motion(self):
        self.exercise(['--preview-only','--preview-seconds','0.001'])

    def test_calibrated_stationary_no_motion(self):
        self.exercise(['--stationary','--stationary-location','halfway','--frames','1'])


if __name__=='__main__': unittest.main()
