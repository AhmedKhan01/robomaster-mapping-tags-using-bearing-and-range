"""Exercise collector control flow with a fake SDK; not physical validation."""
import contextlib
import csv
import io
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import cv2
import numpy as np
import collect_robot_apriltag


class FakeChassis:
    def __init__(self): self.commands=[]
    def sub_position(self, **kw): kw['callback']((0,0,0)); return True
    def sub_attitude(self, **kw): kw['callback']((0,0,0)); return True
    def drive_speed(self, **kw): self.commands.append(kw)
    def unsub_position(self): pass
    def unsub_attitude(self): pass


class FakeCamera:
    def __init__(self):
        self.frame=np.full((720,1280,3),255,np.uint8)
        dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        for tag,left in [(1,100),(2,500),(3,950)]:
            self.frame[250:410,left:left+160]=cv2.aruco.generateImageMarker(dictionary,tag,160)[:,:,None]
    def start_video_stream(self, **kw): return True
    def read_cv2_image(self, **kw): return self.frame.copy()
    def stop_video_stream(self): pass


class FakeSensor:
    def sub_distance(self, **kw): kw['callback']([2400,0,0,0]); return True
    def unsub_distance(self): pass


class FakeWriter:
    def __init__(self,*args): pass
    def isOpened(self): return True
    def write(self,image): pass
    def release(self): pass


class TestStationaryModes(unittest.TestCase):
    def exercise(self, mode):
        chassis=FakeChassis()
        ep=SimpleNamespace(chassis=chassis,camera=FakeCamera(),sensor=FakeSensor(),
                           initialize=lambda **kw:None,close=lambda:None)
        sdk=SimpleNamespace(robot=SimpleNamespace(Robot=lambda:ep),camera=SimpleNamespace(STREAM_720P='720p'))
        with tempfile.TemporaryDirectory() as tmp:
            out=Path(tmp)/'run'
            argv=['collect_robot_apriltag.py','--out',str(out),*mode]
            with patch.dict(sys.modules,{'robomaster':sdk}), patch.object(sys,'argv',argv), \
                    patch.object(cv2,'imshow'),patch.object(cv2,'waitKey',return_value=-1), \
                    patch.object(cv2,'destroyAllWindows'),patch.object(cv2,'VideoWriter',FakeWriter), \
                    contextlib.redirect_stdout(io.StringIO()):
                collect_robot_apriltag.main()
            self.assertFalse((out/'metadata.json').exists())
            self.assertTrue(all(c['x']==c['y']==c['z']==0 for c in chassis.commands))
            if '--stationary' in mode:
                with (out/'frames.csv').open() as f: rows=list(csv.DictReader(f))
                self.assertEqual(len(rows),1)
                self.assertEqual(rows[0]['location'],'halfway')
            else:
                self.assertFalse((out/'frames.csv').exists())

    def test_preview_never_drives(self):
        self.exercise(['--preview-only','--preview-seconds','0.001'])

    def test_stationary_never_drives(self):
        self.exercise(['--stationary','--stationary-location','halfway','--frames','1'])


if __name__=='__main__': unittest.main()
