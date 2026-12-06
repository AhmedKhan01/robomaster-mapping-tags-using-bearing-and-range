import csv
import math
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace
import unittest
import cv2
import numpy as np
from camera_recording import CameraRecording
from range_calibration_video import summarize


class FakeCamera:
    def __init__(self,shape=(720,1280,3)):
        self.shape=shape
        self.started=0
        self.stopped=0
    def start_video_stream(self,**kw): self.started+=1; return True
    def stop_video_stream(self): self.stopped+=1
    def read_cv2_image(self,**kw):
        time.sleep(.005)
        return np.full(self.shape,120,np.uint8)


class TestVideoRecording(unittest.TestCase):
    def test_writes_playable_video_and_timestamps(self):
        camera=FakeCamera()
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'camera.avi'
            recording=CameraRecording(SimpleNamespace(camera=camera),path)
            recording.start()
            recording.stop()
            recording.check()
            self.assertEqual(camera.started,1)
            self.assertEqual(camera.stopped,1)
            cap=cv2.VideoCapture(str(path))
            ret,frame=cap.read(); cap.release()
            self.assertTrue(ret)
            self.assertEqual(frame.shape[:2],(720,1280))
            with path.with_suffix('.frames.csv').open() as f:rows=list(csv.DictReader(f))
            self.assertEqual(len(rows),recording.frames)
            self.assertGreaterEqual(recording.frames,1)
            self.assertTrue(all(float(r['elapsed_recording_s'])>=0 for r in rows))

    def test_wrong_size_camera_stops_and_reports_failure(self):
        camera=FakeCamera(shape=(360,640,3))
        with tempfile.TemporaryDirectory() as tmp:
            recording=CameraRecording(SimpleNamespace(camera=camera),Path(tmp)/'camera.avi')
            with self.assertRaises(RuntimeError):recording.start()
            self.assertEqual(camera.stopped,1)

    def test_range_math_preserved(self):
        groups=[(d,[d-.09+.073+e for e in [-.003,0,.003]*25]) for d in [1.8,2.2,2.6]]
        answer=summarize(groups,.09)
        self.assertTrue(math.isclose(answer['range_bias_m'],.073,abs_tol=1e-12))
        self.assertTrue(math.isclose(answer['sigma_r_m'],.003,abs_tol=1e-12))


if __name__=='__main__':unittest.main()
