# Phase 5 update for your printed AprilTags

Reviewed source: robomaster-assignment3.zip, including the nested original evidence
ZIP. Its observer uses AprilTag 36h11, projective tag-centre calculation, and
pixel/normalized centering error. Its driver uses 720p images and ToF channel 0.
There is no camera intrinsics NPZ/YAML file in either ZIP. The Phase 4 ZIP could
not be made available; upload it again to review its calibration and code.

## What this update supplies

* collect_robot_apriltag.py: separate Phase 5 collector using OpenCV AprilTag
  detection, a 960 x 540 preview and native 1280 x 720 measurement coordinates.
* apriltag_support.py: AprilTag 36h11 detector, projective centre and bearing.
* Two test files covering geometry/detection and mock stationary collector paths.

The existing Phase 5 estimator, noise-calibration utilities and evaluation script
stay applicable. The CSV column names match the existing estimator. The original
collect_robot.py remains the DJI-marker collector; use the new script for your
black-and-white AprilTags. No ROS installation is needed for this update.

The old Assignment 3 EKF estimated different quantities. Its endpoint corrections
and noise figures are not imported into this Phase 5 estimator. Its driver can
move the arm on startup; this new collector has no arm commands. Do not launch
the old ROS driver/planner alongside the new standalone SDK connection.

The automatic 3 m recognition setting in the brief concerns DJI's built-in
marker detector. This collector detects AprilTags on the PC, so that setting is
not used. Actual AprilTag visibility/range depends on print size, optics and
lighting. Demonstrate simultaneous recognition at both required stops and retain
the prescribed layout constraints; do not assume DJI's marker-range guarantee
applies to these prints. Range still comes exclusively from the ToF sensor.

## Install in the project you already extracted

Save Phase5_AprilTag_Update.zip in Windows Downloads. In your current Ubuntu
terminal, with the project .venv active:

```bash
WIN_HOME=$(cmd.exe /c 'echo %USERPROFILE%' 2>/dev/null | tr -d '\r')
unzip "$(wslpath "$WIN_HOME")/Downloads/Phase5_AprilTag_Update.zip" -d ~/SCE672_Phase5_Run/phase5_solution
cd ~/SCE672_Phase5_Run/phase5_solution
source .venv/bin/activate
python -m unittest discover -s tests -v
```

These are new filenames. The update does not replace the earlier collector or
estimator. If you have already extracted this update, inspect existing versions
before choosing unzip's overwrite option.

## Next hardware step: preview only

Press q in any earlier preview and let that SDK connection close. Place Tags 1,
2 and 3 in view. Tag 1 must be the centre tag, Tag 2 left, Tag 3 right, unless you
explicitly map their physical roles with --ids. Do not assume printed tag number
3 becomes the geometric reference just because it was used in Assignment 3.

```bash
python collect_robot_apriltag.py --preview-only --out checks/apriltag01
```

Preview runs for 30 seconds or until q. It reports detected IDs, missing IDs and
the latest ToF range in metres. It does not require all three tags, does not drive,
and does not create a trial or bearing-calibration file. It saves diagnostic
sensor logs and a camera recording. An explicit zero-speed stop is sent on exit.
The output directory must be new; use apriltag02 for a repeat.

Camera beta = atan2(u0-u, alpha). Defaults alpha=905 px and u0=640 px are the
COURSE values, not a calibration extracted from Assignment 3. The old observer's
normalized pixel error is not an angle. Use --alpha and --u0 when verified Phase 4
intrinsics are available. Keep the camera mounting fixed through calibration and
trials. Lens distortion is not corrected by this update; review Phase 4 before
claiming calibrated bearing accuracy, especially at the image edges.

## Bearing calibration after the physical setup is ready

Physically park the robot at halfway. Keep all tags stationary and fully visible.

```bash
python collect_robot_apriltag.py --stationary --stationary-location halfway --out calibration/apriltag_bearing01 --frames 250
python calibrate.py bearing calibration/apriltag_bearing01/frames.csv > calibration/apriltag_bearing_noise.json
python -m json.tool calibration/apriltag_bearing_noise.json
```

Each row comes from one newly read image containing all three requested tag IDs.
Logging is limited to at most 10 samples/s by default; it does not establish
statistical independence. Duplicate copies of a tag ID in one frame invalidate
that ID for the frame. A marker is not reused from a cached previous image.
At the default rate allow about 25 seconds for 250 valid observations.

For separate range characterization, use this same new collector in --stationary
mode at each of the three tape-measured board distances. The range_log.csv format
is unchanged. Keep --stationary-location start for the earlier range CSV-building
commands, which select rows labelled start. Recalibrate travel separately using
travel_calibration.py; do not transfer old endpoint noise or ToF-drop scale.

## Moving trial after the required calibrations

Use your measured signed camera-to-ToF offset and measured noise values. The
following assumes DX and SIGMA_S have already been entered from measurements:

```bash
SIGMA_REL=$(python -c "import json; print(json.load(open('calibration/apriltag_bearing_noise.json'))['sigma_rel_rad'])")
python collect_robot_apriltag.py --out trials/apriltag_trial01 --dx "$DX" --sigma-s "$SIGMA_S" --sigma-rel "$SIGMA_REL" --frames 200
python phase5.py trials/apriltag_trial01/metadata.json trials/apriltag_trial01/frames.csv --out results/apriltag_trial01
```

The collector waits for Enter before its straight drive. Camera-corrected Dr must
be 1.6..2.6 m. ToF readings around 0.60 m from the earlier desk test are not a valid
Phase 5 starting layout. For the example D=2.4 m, place the camera at that start,
use a wide board square to the path, and place side-tag centres no farther out
than 0.6 m. All three must remain identifiable at both stops. Do not use the
command target in place of the logged odometry travel.

## Validation and limits

Vision tests cover perspective-correct centre calculation, angle sign, image
resolution, generated three-tag recognition and duplicate-ID rejection. Mock SDK
tests cover preview/stationary output paths and absence of nonzero chassis
commands. A provided screenshot was also decoded as AprilTag 36h11 ID 3.

The integrated script has not been run on the physical EP Core here. Its driving
path still needs your local verification. No experimental measurements, trial
results, old ROS data or tape truth have been fabricated or imported. No Phase 4
contents have been read because that upload was unavailable.
