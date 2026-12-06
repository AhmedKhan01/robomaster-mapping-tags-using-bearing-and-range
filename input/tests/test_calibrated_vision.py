import math
from pathlib import Path
import tempfile
import unittest
import cv2
import numpy as np
from apriltag_calibrated import load_calibration,calibrated_bearing,detect_observations,new_detector


# Numerical test fixture copied from the user's printed NPZ contents.
# Test fixtures are not replacement experimental calibration files.
K=np.array([[658.93360091,0,627.28892335],[0,657.70778051,351.5544525],[0,0,1.]])
DIST=np.array([.08968451,-.08823893,.0019596,.01713297,0.])


class TestCalibratedVision(unittest.TestCase):
    def test_npz_load(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'camera.npz'
            np.savez(path,K=K,dist=DIST,image_size=[1280,720],family='tag36h11',rms_px=1.1108984481424167)
            cal=load_calibration(path)
            np.testing.assert_array_equal(cal['K'],K)
            self.assertEqual(cal['image_size'],(1280,720))
            self.assertEqual(len(cal['info']['sha256']),64)

    def test_wrong_size_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'camera.npz'
            np.savez(path,K=K,dist=DIST,image_size=[640,360])
            with self.assertRaises(ValueError): load_calibration(path)

    def test_distorted_perspective_projection(self):
        square=np.array([[-.07,-.07,0],[.07,-.07,0],[.07,.07,0],[-.07,.07,0]],np.float64)
        rvec=np.array([.2,.4,.05])
        for x in [-.7,0.,.6]:
            translation=np.array([x,.12,1.5])
            corners,_=cv2.projectPoints(square,rvec,translation,K,DIST)
            actual=calibrated_bearing(corners,dict(K=K,dist=DIST))
            self.assertAlmostEqual(actual,-math.atan2(x,1.5),delta=1e-7)

    def test_no_intrinsic_change_on_preview_resize(self):
        cal=dict(K=K,dist=DIST,image_size=(1280,720))
        with self.assertRaises(ValueError):
            detect_observations(np.zeros((540,960,3),np.uint8),new_detector(),cal)


if __name__=='__main__': unittest.main()
