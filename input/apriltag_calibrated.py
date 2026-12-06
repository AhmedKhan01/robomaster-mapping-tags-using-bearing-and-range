"""Bearings from original distorted pixels and a user-supplied camera NPZ.

Matches Phase 4: undistort the four corners, then intersect the diagonals
in normalized image coordinates. No tag size or image-derived range is used.
"""
import hashlib
import math
from pathlib import Path
import numpy as np
from apriltag_support import marker_center, new_detector


def load_calibration(path):
    path = Path(path)
    with np.load(path, allow_pickle=False) as data:
        K = np.asarray(data['K'], dtype=np.float64)
        dist = np.asarray(data['dist'], dtype=np.float64).reshape(-1)
        size_raw = np.asarray(data['image_size'], dtype=float).reshape(-1)
        family = str(data['family'].item()) if 'family' in data else None
        rms = float(data['rms_px'].item()) if 'rms_px' in data else None
    if K.shape != (3,3) or not np.isfinite(K).all():
        raise ValueError('Calibration K must be a finite 3x3 matrix')
    if K[0,0] <= 0 or K[1,1] <= 0 or not np.allclose(K[2],[0,0,1]):
        raise ValueError('Invalid camera intrinsic matrix')
    if dist.size not in (4,5,8,12,14) or not np.isfinite(dist).all():
        raise ValueError('Invalid OpenCV distortion vector')
    if size_raw.shape != (2,) or not np.array_equal(size_raw,[1280,720]):
        raise ValueError('Calibration must match the required 1280x720 stream')
    if family is not None and family.lower().replace('april','') != 'tag36h11':
        raise ValueError('Calibration tag family differs from AprilTag 36h11')
    info = dict(source_file=str(path.resolve()),sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                K=K.tolist(),dist=dist.tolist(),image_size=[1280,720],rms_px=rms,
                method='undistort original pixel corners, then projective centre in normalized coordinates',
                bearing_convention='atan2(-normalized_x, 1); positive left')
    return dict(K=K,dist=dist,image_size=(1280,720),info=info)


def calibrated_bearing(corners, calibration):
    import cv2
    points = np.asarray(corners, dtype=np.float64).reshape(4,1,2)
    if not np.isfinite(points).all():
        raise ValueError('Nonfinite marker corners')
    undistorted = cv2.undistortPoints(points, calibration['K'], calibration['dist']).reshape(4,2)
    xn, yn = marker_center(undistorted)
    return math.atan2(-xn,1.)


def detect_observations(frame, detector, calibration):
    import cv2
    if tuple(frame.shape[1::-1]) != calibration['image_size']:
        raise ValueError('Image dimensions do not match camera calibration')
    gray=cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY) if frame.ndim==3 else frame
    corners, ids, _ = detector.detectMarkers(gray)
    observations, ambiguous = {},set()
    if ids is not None:
        for c, tag in zip(corners, ids.flatten()):
            key=str(int(tag))
            if key in observations or key in ambiguous:
                observations.pop(key,None); ambiguous.add(key); continue
            try:
                # Original distorted pixels are used only for drawing labels.
                u,v=marker_center(c)
                beta=calibrated_bearing(c,calibration)
            except ValueError:
                continue
            if 0<=u<1280 and 0<=v<720:
                observations[key]=dict(u=u,v=v,beta=beta,corners=np.asarray(c).reshape(4,2))
    return observations
