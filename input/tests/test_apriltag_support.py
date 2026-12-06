import math
import unittest
import cv2
import numpy as np
from apriltag_support import marker_center, bearing, new_detector, detect_observations


class TestAprilTagSupport(unittest.TestCase):
    def test_projective_center(self):
        square = np.float32([[0,0],[1,0],[1,1],[0,1]])
        quadrilateral = np.float32([[100,100],[550,180],[400,600],[150,400]])
        H = cv2.getPerspectiveTransform(square,quadrilateral)
        expected = cv2.perspectiveTransform(np.float32([[[.5,.5]]]),H)[0,0]
        np.testing.assert_allclose(marker_center(quadrilateral),expected,atol=1e-4)
        self.assertGreater(np.linalg.norm(expected-quadrilateral.mean(axis=0)),1.)

    def test_sign_and_resolution(self):
        self.assertEqual(bearing(640),0.)
        self.assertGreater(bearing(400),0.)
        self.assertLess(bearing(900),0.)
        with self.assertRaises(ValueError):
            detect_observations(np.zeros((360,640,3),np.uint8),new_detector())

    def test_generated_three_tags(self):
        frame=np.full((720,1280,3),255,np.uint8)
        dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        for tag,left in [(1,100),(2,500),(3,950)]:
            marker=cv2.aruco.generateImageMarker(dictionary,tag,160)
            frame[250:410,left:left+160]=marker[:,:,None]
        observations=detect_observations(frame,new_detector())
        self.assertEqual(set(observations),{'1','2','3'})
        self.assertGreater(observations['1']['beta'],0.)
        self.assertLess(observations['3']['beta'],0.)

    def test_duplicate_id_rejected(self):
        frame=np.full((720,1280,3),255,np.uint8)
        dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        marker=cv2.aruco.generateImageMarker(dictionary,3,160)
        for left in [100,700]:
            frame[250:410,left:left+160]=marker[:,:,None]
        self.assertNotIn('3',detect_observations(frame,new_detector()))


if __name__=='__main__':
    unittest.main()
