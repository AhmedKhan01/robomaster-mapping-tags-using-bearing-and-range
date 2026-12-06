"""AprilTag 36h11 pixel centres and horizontal bearings, not camera ranges.

Projective-centre construction follows the user's Assignment 3 tag_observer.py.
The 905/640 defaults are the course values, not intrinsics found in that archive.
"""
import math
import numpy as np


def marker_center(corners):
    points = np.asarray(corners, dtype=float).reshape(4, 2)
    if not np.isfinite(points).all():
        raise ValueError('Nonfinite corners')
    p = np.column_stack((points, np.ones(4)))
    centre = np.cross(np.cross(p[0], p[2]), np.cross(p[1], p[3]))
    if abs(centre[2]) < 1e-9:
        raise ValueError('Degenerate marker geometry')
    u, v = centre[:2]/centre[2]
    return float(u), float(v)


def bearing(u, alpha=905., u0=640.):
    if not all(math.isfinite(v) for v in (u, alpha, u0)) or alpha <= 0:
        raise ValueError('Finite coordinates and positive focal length required')
    return math.atan2(u0-u, alpha)


def new_detector():
    import cv2
    if not hasattr(cv2, 'aruco') or not hasattr(cv2.aruco, 'ArucoDetector'):
        raise RuntimeError('Need OpenCV with cv2.aruco.ArucoDetector, e.g. your working 4.11 installation')
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    return cv2.aruco.ArucoDetector(dictionary, params)


def detect_observations(frame, detector, alpha=905., u0=640.):
    import cv2
    if frame.shape[:2] != (720, 1280):
        raise ValueError('Expected the calibrated 1280 x 720 image')
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
    corners, ids, _ = detector.detectMarkers(gray)
    observations = {}
    ambiguous = set()
    if ids is not None:
        for c, tag in zip(corners, ids.flatten()):
            key = str(int(tag))
            if key in observations or key in ambiguous:
                observations.pop(key, None)
                ambiguous.add(key)
                continue
            try:
                u, v = marker_center(c)
            except ValueError:
                continue
            if 0 <= u < 1280 and 0 <= v < 720:
                observations[key] = dict(u=u, v=v, beta=bearing(u, alpha, u0),
                                         corners=np.asarray(c).reshape(4, 2))
    return observations
