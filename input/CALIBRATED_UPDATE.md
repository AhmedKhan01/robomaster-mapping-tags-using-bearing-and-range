# Phase 5 original-camera-calibration update

This adds a collector that uses your original camera_phase4.npz, as printed in
the current conversation. It does not manufacture or replace that file.

Confirmed values: image 1280 x 720; fx=658.93360091, fy=657.70778051,
cx=627.28892335, cy=351.55445250 pixels. Distortion coefficients are
[0.08968451, -0.08823893, 0.00195960, 0.01713297, 0].
Reported reprojection RMS is 1.1108984481424167 px from 56 views. This RMS is not
the relative-bearing measurement noise; measure that separately at halfway.

## Install

Prerequisite: install the earlier AprilTag update, which you have already tested
with ten passing tests. Save Phase5_Calibrated_Camera_Update.zip in Downloads.
In your existing Ubuntu project terminal:

```bash
WIN_HOME=$(cmd.exe /c 'echo %USERPROFILE%' 2>/dev/null | tr -d '\r')
unzip "$(wslpath "$WIN_HOME")/Downloads/Phase5_Calibrated_Camera_Update.zip" -d ~/SCE672_Phase5_Run/phase5_solution
cd ~/SCE672_Phase5_Run/phase5_solution
source .venv/bin/activate
python -m unittest discover -s tests -v
```

Expected total: 16 tests, OK. All new Python files have distinct names; the old
uncalibrated collectors remain present. Use collect_robot_calibrated.py for new
measurements. This update requires the earlier apriltag_support.py and its tests.

## Preview without driving

```bash
python collect_robot_calibrated.py --calibration camera_phase4.npz --preview-only --out checks/calibrated01
```

The startup message must show fx=658.93360091 and cx=627.28892335, allowing for
last-place rounding. The bearing can differ in magnitude or sign from the
earlier course-default preview, because both the optical centre and focal length
have changed and lens distortion is now corrected. Do not align the robot from
the old preview reading. The new preview still measures from original 1280 x 720
frames and displays at 960 x 540 only after computing bearings.

The raw image is not globally rectified. Four detected pixel corners are
undistorted with cv2.undistortPoints using K and dist. Their projective centre
is found in normalized image coordinates. beta=atan2(-x_normalized,1), positive
left. This follows the archived Phase 4 recorder's geometry. There is no second
distortion correction, no division by fx after normalized undistortion, no PnP
range and no use of tag_side_m to estimate distance. Tag side/ID in the calibration
file describe its calibration target; they do not restrict runtime detection to
Tag 3. The camera calibration applies to all three tags.

Every acquisition output folder includes camera_calibration_used.json with K,
distortion, image size, source path and SHA-256. Moving-trial metadata also records
that calibration and fx as alpha_px, so the estimator's minimum bearing-noise
floor uses the loaded focal length. A wrong-size NPZ or wrong-size stream causes
an error before collecting valid observations. Never silently resize a 360p or
540p measurement frame to pretend it matches calibration.

## Bearing calibration when the full physical setup is ready

Manually park at halfway, with all three tag centres on the fixed square board.
They must all be visible in each accepted image. Start/halfway role mapping
defaults to --ids 1 2 3. Collect new samples; old uncalibrated angles cannot be
converted reliably from beta alone when distortion is present.

```bash
python collect_robot_calibrated.py --calibration camera_phase4.npz --stationary --stationary-location halfway --out calibration/calibrated_bearing01 --frames 250
python calibrate.py bearing calibration/calibrated_bearing01/frames.csv --alpha 658.93360091 > calibration/calibrated_bearing_noise.json
```

The pixel floor is now sqrt(2)/658.93360091, approximately 0.0021462 rad, under
the same floor convention prescribed in the handout. It was about 0.0015627 rad
for fx=905. Do not reuse the former empirical noise or the handout example's
0.002 rad automatically. Range and travel calibration requirements are unchanged.

## Moving-trial command after all measured parameters are ready

DX must be your actual signed ToF-ahead-of-camera offset, and SIGMA_S must come
from the new travel calibration; these are not supplied by camera.npz.

```bash
SIGMA_REL=$(python -c "import json; print(json.load(open('calibration/calibrated_bearing_noise.json'))['sigma_rel_rad'])")
python collect_robot_calibrated.py --calibration camera_phase4.npz --out trials/calibrated_trial01 --dx "$DX" --sigma-s "$SIGMA_S" --sigma-rel "$SIGMA_REL" --frames 200
python phase5.py trials/calibrated_trial01/metadata.json trials/calibrated_trial01/frames.csv --out results/calibrated_trial01
```

The existing estimator, scalar K11-K24 update and distance scoring stay the same.
Do not substitute the old Phase 4 pose EKF for Phase 5's [D,s,y2,y3] estimator.

## Physical setup and calibration transfer

Keep 720p, camera mounting, focus and any zoom/cropping consistent with calibration.
The handout's stated FOV of 35.27 degrees each side was computed using fx=905.
Do not quote it as a measured FOV for this camera calibration. In particular,
raw lens distortion means the actual visible-angle bounds cannot be read exactly
from atan((edge-cx)/fx) alone. Retain the conservative prescribed starting-distance
and lateral-placement bounds and verify recognition of all three complete printed
tags at both stops on the actual setup. AprilTag recognition distance is not
guaranteed by DJI's built-in marker-detector specification.

Tests cover NPZ loading/provenance, mismatch rejection, a known 3D marker
projection with distortion and perspective, preview-size rejection, and mock
calibrated preview/stationary paths. The full suite, including earlier vision and
EKF tests, has 16 tests. Mock tests check no nonzero drive commands in those
stationary modes; physical calibrated operation still needs local verification.
