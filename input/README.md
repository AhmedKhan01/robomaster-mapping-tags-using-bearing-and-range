# SCE672 Phase 5: three tags using bearing and range

Implementation and step-by-step solution for the brief revised 30 November 2026.
The example is calculated from the assignment, not collected on a robot.
The estimator and mathematical tests run without a RoboMaster. Robot collection
is an integration scaffold: its APIs were checked against DJI's SDK, but it has
not been run on your EP Core. Physical measurements, five real trials, a real
report photograph, repository upload and the course YouTube upload remain lab work.

## 1. What you are solving

Find the map positions of three fixed tag centres and their three pairwise
distances. Collect camera bearings before and after a straight drive. A separate
ToF sensor provides the initial metric range and odometry measures the drive.
Use the precise scalar EKF in the handout. The state is [D, s, y2, y3], not the
robot pose from Phase 4. You may reuse your Phase 4 camera calibration and Ubuntu
SDK setup; the estimator and its state are different.

## 2. Arrange the experiment

1. Use a flat, matt board, square to the intended drive. Mount all three official
   red markers, 17 by 19.5 cm, unscaled, flat on the same board with their centres
   at the same height. Tag 1 is in the middle; Tags 2 and 3 are on opposite sides.
2. Use D between 1.6 and 2.6 m. Place each side-tag centre no farther out than D/4.
   The assignment's example is D=2.400 m, y2=+0.600 m, y3=-0.450 m. These are layout
   examples, not measurements to enter into your estimator.
3. For that example, use a board about 1.4 m wide or larger, centred on Tag 1, so it
   contains every complete marker. The outside marker edges span 1.220 m. A 1.0 m
   board would satisfy the ToF minimum in the brief but would not contain these
   three complete markers at the suggested centre separations. Centring the board
   on Tag 1 requires at least 2*(0.600+0.085)=1.370 m width, before adding a margin.
4. Mark the starting camera position and straight path on the floor. Face Tag 1
   and centre it accurately before the drive. Keep the camera fixed to the chassis.
5. Use even indoor lighting; avoid a bright window behind the board. Verify all
   three complete markers are visible and identified from both stops.
6. The 20 degree ToF cone has width 2 D tan(10 degrees). At 2.4 m this is 0.846 m.
   Aim it at the board, not one small marker. Its lower edge can hit the floor
   around h/tan(10 degrees)=5.67h ahead. Check the returned distance against a tape.
7. At h=0.20 m, the lower edge reaches the floor around 1.13 m, before a board
   2.4 m away. Reposition the sensor/board or use an appropriate mounting height
   and verify the return. Do not assume the board dominates just because it is ahead.

The supplied guide and schematic are illustrative; replace the schematic with a
labelled photograph of your own setup in the final report.

## 3. Define the coordinate frame and offsets

Origin: camera optical centre at the start. Positive x: from that camera towards
Tag 1. Positive y: left. Positions: T1=(D,0), T2=(D,y2), T3=(D,y3). At the second
stop the camera is (s,0), so its depth to the tag line is D-s.

Measure dx, the signed forward distance from camera to ToF sensor. If the sensor
is ahead of the camera, dx is positive. If raw range r has a calibrated additive
bias b (mean sensor reading minus truth), use:

    Dr = r - b + dx

Example: r=2.320 m, dx=+0.080 m, b=0 gives Dr=2.400 m. Command Dr/2=1.200 m.
Document this reference convention; do not silently mix sensor and camera ranges.
With straight translation and no turn, the camera, sensor and chassis centre all
translate by the same s. There is no camera-offset correction to add to s.
With turning this equality of endpoint displacements fails because of lever arms.

The simple offset formula assumes a forward-aligned range beam and a board
perpendicular to the path, with marker faces effectively on the measured plane.
Include standoffs or sensor angular offsets in the geometry if your hardware has them.

## 4. Convert detector coordinates to bearings

Use the 1280 by 720 stream throughout, with alpha=905 px and u0=640 px if using
the stated course calibration. If your own Phase 4 intrinsics differ, use yours
consistently at their matching image size. Handle distortion consistently with
calibration. Do not rectify an image then combine its new pixel coordinates with
the old intrinsics; do not apply distortion correction twice.

For the native detector's normalized horizontal coordinate xd:

    u = 1280*xd
    beta = atan2(u0-u, alpha)

Left is positive. For xd=0.40, u=512 and beta=atan(128/905)=about +0.1405 rad,
or +8.05 degrees. Use radians inside the filter. The bearing is a horizontal
angle; camera distance from apparent marker size is not used.

For each *new* detection event that contains all three tags simultaneously:

    z2 = wrap(beta2-beta1)
    z3 = wrap(beta3-beta1)
    wrap(a) = atan2(sin(a), cos(a))

Subtract angles, not pixel columns. If robot heading is theta, beta_i equals
the world direction to tag i minus theta, so subtraction cancels theta. It
does not remove sideways drift or a drive direction that misses Tag 1.
Align the robot before driving; subtraction is not a substitute for alignment.

DJI API reference:
https://robomaster-dev.readthedocs.io/en/latest/python_sdk/robomaster.html
The native marker callback is a list of (x,y,w,h,marker). Numbered tags appear as
strings such as '1', '2', '3' in the Python SDK, not necessarily raw protocol IDs.
Check actual callback values; use --ids if your tags differ. Confirm normalized
coordinates and the ToF channel/units on your robot before moving it.

### Important detector-distance integration limitation

The assignment requires the native detector's identification distance to be 3 m.
The public Python SDK Vision interface checked for this package does not expose
a documented marker-distance setter. The RoboMaster programming environment
documents vision_ctrl.set_marker_detection_distance(3), but that is a different
interface: do NOT call it as ep.vision.set_marker_detection_distance(3).
The text SDK also documents AI attribute marker_dist, but it must not be mixed
blindly into a binary-SDK connection.

Use the course-supported method to configure the maximum recognition distance,
and confirm it remains effective during your actual Python session. The collector
does not set or verify that property. Test with --stationary at the intended
start before a drive; if recognition works only near 1 m, resolve the setting
in the supported firmware/programming environment first. If that interface cannot
coexist with your Python session, adapt acquisition to the course's supported
detector pipeline while preserving the CSV format. The estimator is independent
of the detector and SDK.

## 5. Calibrate before the five scored trials

Keep scored tag-to-tag tape measurements away from these calibration procedures.

### Bearing calibration

Park at halfway and collect at least 200 new simultaneous three-tag observations.
For Tag 2 form z2 each time and compute its sample standard deviation (ddof=1).
Do the same for Tag 3. Use the larger, with the specified pixel floor:

    sigma_rel = max(std(z2), std(z3), sqrt(2)/alpha)
    R = sigma_rel**2

At alpha=905, the floor is 0.0015626 rad, about 0.08953 degrees. This is already
the noise of the angle DIFFERENCE; do not multiply it by sqrt(2) again. If
sigma_beta is the independent error in each single-tag bearing, sigma_rel is
approximately sqrt(2)*sigma_beta. Stationary heading flicker largely cancels.
Repeated reads of an unchanged cached callback are not 200 new observations.

Run stationary collection on the robot, at halfway:

    python collect_robot.py --stationary --out calibration_halfway --dx 0.080 --frames 250
    python calibrate.py bearing calibration_halfway/frames.csv

The value 0.080 is an example offset: replace with yours. The collector labels
stationary bursts 'start' because it does not know the physical parking position;
the bearing calibration utility ignores this label. Physically park at halfway.

### Range calibration

At three separately tape-measured sensor-to-board distances spanning your range,
record at least 50 readings each. Record sensor-face distances, not camera ranges,
so the camera offset is not accidentally fitted as a sensor bias. Create a CSV:

    tape_m,range_m
    1.8,1.87
    ... at least 50 readings at 1.8 m, then 50 at two other distances ...

Use the actual distances you chose, not the illustrative row above.
At each distance calculate mean reading minus tape. A consistent offset can be
corrected additively. A proportional bias needs a scale calibration; one constant
bias will not remove it across the whole range. If using a scale correction,
adapt the range preprocessing explicitly and propagate its uncertainty.

    python calibrate.py range range_calibration.csv --bias 0.000

--bias is a predetermined additive correction. The utility reports the largest
absolute residual as the conservative sigma_r requested by N6. Validate any fitted
correction using separate calibration data and account for tape resolution.
Otherwise use the brief's sigma_r=0.05*r, with the raw range r in metres. Treat
this as the assignment's uncertainty convention, not a claim that a manufacturer's
5% accuracy bound is rigorously a Gaussian one-standard-deviation specification.
Include mounting-offset uncertainty if material, e.g. sqrt(sigma_r^2+sigma_dx^2)
for independent terms. Average repeated readings if desired, but do not divide
the bias/scale part of sigma_r by sqrt(number of readings).

### Travel calibration

Run at least three straight drives of approximately your intended half distance.
For each, tape actual travel and record odometry travel from the SAME reference
point. Fill templates/travel_calibration.csv and run:

    python calibrate.py travel templates/travel_calibration.csv

Use sigma_s = sqrt(mean((tape_travel-odometry_travel)**2)). RMS retains bias;
the standard deviation after subtracting the mean would hide it. The example
sigma_s=0.0252 m in the handout is assumed for its worked example, not your calibration.

## 6. Collect one experimental trial

1. Reset the camera to the marked origin, facing Tag 1; leave the board/tags fixed.
2. Begin recording a view of the entire robot and board as well as the camera view.
3. Collect a start burst: beta1, beta2, beta3 from each new simultaneous detection.
   Record raw ToF readings and the final initial range statistic used.
4. Convert the initial range to camera distance Dr. Command forward travel Dr/2.
5. Track displacement with odometry. Do not substitute the command for actual
   recorded travel so. Log position, heading and timestamps throughout the drive.
6. Stop and settle. Collect the second burst with all three tags visible.
7. Preserve raw logs. Inspect heading and lateral drift; repeat a run that clearly
   violates straight motion. Reset physically for the next trial.

The collector uses native position and attitude subscriptions separately. A
position callback's third entry must not be assumed to be yaw: the SDK source
describes it as z position, while some generated documentation is inconsistent.
Yaw comes from sub_attitude. The collector computes s as the magnitude of the
endpoint odometry displacement, valid for this straight-drive model; it does not
sum noisy increments or treat a power-on-axis y value as map-frame lateral drift.
Check lateral drift against the physical marked line, or transform odometry into
the initial heading frame with a verified SDK axis convention.

Example trial invocation, ONLY after separate calibration:

    python collect_robot.py --out trials/trial01 --dx 0.080 --sigma-s 0.0252 --sigma-rel 0.0020

Replace ALL three numerical values with your own measurements. Add --sigma-r if
you have calibrated range uncertainty; otherwise it defaults to 5% of raw range.
Use --conn sta or --conn rndis if that matches your existing connection setup.
Select --tof-index 0 through 3 after checking which sensor faces the board.

The program first collects at the start, prints Dr and its half-distance target,
and waits for Enter locally before motion. q in the preview or Ctrl+C stops it;
commands have a short watchdog, and stale odometry/attitude triggers a stop.
The program uses low forward speed and records the actual settled endpoint.
It refuses an existing output folder so trial data cannot be silently overwritten.
The AVI is a demonstration capture at nominal 20 fps; frame polling is not a
timing-grade recorder. Use logged timestamps for measurement timing and an
external camera for the required physical movement video.

Install the native SDK and OpenCV in your existing working Ubuntu/Phase 4
environment. Do not replace that environment just to run this package. The
offline estimator does not require robomaster or OpenCV.

## 7. Implement and run the EKF

Let x=[D,s,y2,y3]^T. Set D=Dr and s=so. Use the first halfway relative bearings:

    y2 = (Dr-so)*tan(z2_half)
    y3 = (Dr-so)*tan(z3_half)
    P = diag(sigma_r^2, sigma_s^2, 0.300^2, 0.300^2)

The side-tag values are deliberately loose guesses, following K9. The range and
odometry enter ONCE through this prior. After all data have been collected, the
state is static: xbar=x, Pbar=P, with no Q.

For each relative bearing z of tag i at one of the two stops:

    a = D                 at start
    a = D-s               at halfway
    q = a*a + yi*yi
    h = atan2(yi, a)
    e = wrap(z-h)

Jacobian order is [D,s,y2,y3]:

    H_D = -yi/q
    H_s = 0 at start, +yi/q at halfway
    H_i = a/q
    other side-tag entry = 0

Then follow exactly K18-K24:

    g = Pbar @ H.T
    S = H @ g + R
    d2 = e*e/S
    if d2 > 3.84: reject, log, keep x=xbar and P=Pbar
    otherwise:
        K = g/S
        x = xbar + K*e
        P = Pbar - outer(g,g)/S

Every division is by one scalar. No matrix inverse. Check symmetry, nonincreasing
diagonals and positive semidefiniteness. The code rejects invalid nonpositive depths
rather than silently clipping them. It records state, standard deviations and d2
after every observation, including a rejected one.

For real data, process each acquired observation once. Do NOT loop an experimental
file repeatedly to claim additional independent evidence. Repetition in the
worked-example unit test is solely to reproduce the handout's benchmark table.

Input format for frames.csv:

    time_s,location,beta1_rad,beta2_rad,beta3_rad
    0.0,start,...,...,...
    10.0,halfway,...,...,...

Metadata fields are shown in examples/worked_metadata.json. For an actual run,
use your actual raw range, signed offset/bias, odometry and measured noise values.
The frames can come from your own Phase 4 pipeline if you prefer; the detector
and robot SDK are independent of phase5.py.

    python phase5.py trials/trial01/metadata.json trials/trial01/frames.csv --out results/trial01

Outputs: results.json, history.csv and map.png. The result includes initial Dr/so,
final state/covariance, all three distances and standard deviations, D-Dr, s-so,
accepted/rejected counts and both accepted-only and all-reading mean d2.

## 8. Reproduce the supplied numerical example

First install only the offline requirements, preferably in a virtual environment:

    python3 -m venv .venv
    source .venv/bin/activate
    python -m pip install -r requirements.txt
    python -m unittest discover -s tests -v
    python phase5.py examples/worked_metadata.json examples/worked_frames.csv --out worked_output

For robot acquisition reuse the SDK environment instead, and install the two
offline requirements there if absent. The fresh virtual environment above does
not contain the RoboMaster SDK or OpenCV.

Example truth: D=2.400, y2=+0.600, y3=-0.450 m. A 5% high reading gives Dr=2.520 m
and so=1.260 m. Actual remaining depth is 2.400-1.260=1.140 m, not 1.200 m.
Use sigma_r=0.126 m, sigma_s=0.0252 m, sigma_rel=0.002 rad.

Exact bearings used to avoid accumulating rounding error:

| Stop | Tag 2 relative bearing (rad) | Tag 3 relative bearing (rad) |
|---|---:|---:|
| Start | 0.24497866312686414 | -0.18534794999569476 |
| Second stop | 0.4844779290370232 | -0.3759609538713057 |

The second-stop angles are for s=1.260 m, which is half the biased measurement.
They differ from the earlier layout table's ideal s=1.200 m angles.

Initial state: [2.520, 1.260, 0.663157895, -0.497368421].
Initial P diagonal: [0.015876, 0.00063504, 0.09, 0.09]. R=0.000004.

First update, start reading of Tag 2:

    a = 2.520
    q = 6.790178393
    h = 0.257323715 rad
    e = -0.012345052 rad
    H = [-0.09766428, 0, 0.37112427, 0]
    g = [-0.00155052, 0, 0.03340118, 0]
    S = 0.012551420386
    d2 = 0.0121420764 < 3.84, accept
    K = [-0.12353328, 0, 2.66114776, 0]
    x_new = [2.521525025, 1.260, 0.630305888, -0.497368421]
    sigma_y2_new = 0.0333843 m

The first update mainly changes y2 because its prior uncertainty is large.
The residual after substituting the new state is +0.000028132 rad.
Process start Tag 2, start Tag 3, halfway Tag 2, halfway Tag 3 in that order.

| Example passes | D (m) | s (m) | sigma_D (m) | d12 (m) | d13 (m) | d23 (m) | sigma23 (m) |
|---|---:|---:|---:|---:|---:|---:|---:|
| 1 | 2.409949 | 1.270025 | 0.050599 | 0.602389 | 0.450129 | 1.052518 | 0.026432 |
| 10 | 2.423528 | 1.272653 | 0.044162 | 0.605907 | 0.454300 | 1.060208 | 0.019733 |
| 100 | 2.424300 | 1.272786 | 0.043726 | 0.606078 | 0.454545 | 1.060623 | 0.019171 |

The tests check the full-precision values behind the handout's rounded table,
the first scalar update, a numerical derivative check, and rejection behaviour.
The noise-free example has small accepted residuals and is not a noise calibration.

## 9. Distances and uncertainty

    d12 = abs(y2)
    d13 = abs(y3)
    d23 = abs(y2-y3)

    sigma12 = sqrt(P[2,2])
    sigma13 = sqrt(P[3,3])
    sigma23 = sqrt(P[2,2]+P[3,3]-2*P[2,3])

Keep the cross-covariance term. In this layout the tags are on opposite sides,
so a common positive scale error pushes y2 positive and y3 more negative: their
cross-covariance can be negative, increasing separation uncertainty.

For each side tag, use the covariance block indexed by [D,yi]. Let lambda1,lambda2
be its eigenvalues. Draw the ellipse along the corresponding eigenvectors, with
semi-axis lengths 2.448*sqrt(lambda1) and 2.448*sqrt(lambda2). These are 95% joint
2D contours under the local Gaussian approximation. Scalar approximate 95%
intervals instead use distance +/- 1.96*sigma, away from the abs() cusp at zero.

Tag 1 has y1 fixed to zero by definition, so its covariance is [[P_DD,0],[0,0]].
Its joint contour degenerates to a horizontal line segment. Do not invent lateral
variance to make a visible ellipse. A 2.448-scaled segment follows K29 but is not
the same as a scalar 95% confidence interval on D. The plotted uncertainty also
does not include unmodelled board tilt or lateral drift.

## 10. Why two viewpoints improve scale

For one side tag under the model:

    tan(z_start) = yi/D
    tan(z_half) = yi/(D-s)
    k = tan(z_half)/tan(z_start) = D/(D-s)
    D/s = k/(k-1)

If odometry were exact, D = k*s/(k-1). For the worked example k=2.1052631579,
so D/s=1.9047619048; multiplying by s=1.26 recovers D=2.4 m. This is an intuitive
check, not the required estimator. It becomes noisy when side bearings are small.

Multiplying D,s,y2,y3 by a common factor changes no bearing. The bearings constrain
ratios; range and odometry supply metric scale. The filter reconciles their priors
according to uncertainty. Even many bearing frames cannot eliminate scale bias.
The first-order EKF also depends somewhat on nonlinear linearization/order, which
is why reproducing the provided benchmark before hardware use is required.

Naive halfway-only mapping of the biased example gives y2=1.26*tan(z2)=0.663158,
y3=-0.497368, d23=1.160526 m. This is 0.110526 m, or 10.526%, above truth 1.050 m.
After one four-reading pass, d23=1.052518 m; this is an illustrative calculation,
not an expected guaranteed experimental accuracy.

## 11. Five-trial scoring

Repeat the entire start-drive-stop experiment at least five times under the same
conditions. Do not turn one log into five nominal trials. Tape the three centre
distances independently and record them only in the evaluation CSV.

For pair p and trial j:

    error_jp = estimate_jp - tape_p
    mean_signed_error_p = mean(error_jp)
    MAE_p = mean(abs(error_jp))
    error_range_p = [min(error_jp), max(error_jp)]

Report both the min/max interval and, if desired, its span. MAE alone hides a
common sign. A common sign across trials suggests systematic error; inspect
range/odometry scale first, but alignment and board geometry can also cause bias.
Do not claim the sign uniquely proves a particular faulty sensor.

For each trial include raw r, offset/bias, Dr, command target, actual odometry so,
estimated D and s, all tag coordinates, distances, standard deviations, signed
errors, D-Dr, s-so, gate rejection count and mean accepted d2. Report calibration
values separately and state that they were determined before scoring.

    python evaluate.py templates/tape_truth.csv results/trial01/results.json results/trial02/results.json results/trial03/results.json results/trial04/results.json results/trial05/results.json --out evaluation

The utility requires at least five result files and rejects the marked worked
example. It cannot verify physical independence: preserve raw logs as evidence.

## 12. Reliability and limitations to discuss

* **Range surface and bias:** the sensor sees the board, floor or background within
  a cone, not a uniquely identified marker. Averages reduce flicker, not scale bias.
* **Odometry:** wheel slip and floor texture affect scale. A straight drive is
  assumed, so sideways drift changes the second viewpoint and biases the map.
* **Board alignment:** a tilted tag line makes each tag's depth different. The
  model forces one common depth and cannot correct this with extra frames.
* **Heading:** subtracting Tag 1 cancels a common camera yaw at a fixed stop. A
  heading error during travel changes the path and is not removed by subtraction.
* **Optics:** wrong focal length, wrong image resolution, principal-point error
  and uncorrected distortion create systematic bearing errors.
* **Visibility:** partial tags, mistaken IDs and changing lighting cause losses
  or outliers. Use full simultaneous observations and log rejected readings.
* **Shared Tag 1 noise:** z2 and z3 share beta1. With independent individual-tag
  errors, Cov(z2,z3)=Var(beta1), so their errors are correlated. The assignment
  prescribes scalar updates with one R, which this implementation follows. State
  this approximation when discussing covariance. Do not silently replace the
  required estimator with a different correlated-measurement filter.
* **Time correlation:** adjacent frames may not be independent. Do not replay or
  duplicate frames. Inspect calibration logs; if you thin observations, use a
  defensible interval and record it.
* **Innovation check:** K28 requests mean d2 of accepted readings near one. That
  is a rough diagnostic: gating truncates the distribution (the ideal large-sample
  accepted-only mean is about 0.76 for a scalar Gaussian with this gate), fitting
  and shared errors also affect it. Report the requested statistic and rejection
  count, plus the all-reading mean. Do not tune noise against the scored tape
  distances just to force either statistic towards a target.

## 13. Report and video deliverables

Report title: Mapping Three Tags Using Bearing and Range.
Student: Mohammad Ahmed Khan. Student ID: 202531150.
Use these details if still current. Write the report after actual trials, with:

1. Objective and the camera-based map coordinate frame.
2. Labelled setup photograph/sketch with board, camera, ToF, dx, tag line and path.
3. Hardware/software, camera resolution, intrinsics and verified detector setting.
4. Separate bearing, range and travel calibration procedure/results.
5. Range reading, half-distance command and odometry logs.
6. State, initialization, measurement equations, Jacobians, gate and covariance.
7. Five measured trial result tables and estimated-position plots with uncertainty.
8. Signed error, MAE and error range for each pair; consistency diagnostics.
9. Discussion of scale, offsets, alignment, visibility and model limitations.
10. Real GitHub repository link and course YouTube video link.

The video should show all tags being detected at the start, the non-camera
range measurement and target, the physical straight drive, all three detections
at the second stop, and the resulting map/distances. Include an external view
because the forward camera alone does not clearly prove the robot's motion.

Do not submit the worked example as experimental evidence. No real trial results,
GitHub repository or YouTube upload have been created by this package.

## Sources

* Supplied course handout: SCE672 Project Phase 5 - Three Tags, Bearing and Range,
  revised 30 November 2026, pp. 1-6. This defines K1-K30 and the grading method.
* DJI RoboMaster Python API: https://robomaster-dev.readthedocs.io/en/latest/python_sdk/robomaster.html
* DJI SDK implementation: https://github.com/dji-sdk/RoboMaster-SDK/tree/master/src/robomaster
* DJI programming guide (different interface for marker-distance setting):
  https://dl.djicdn.com/downloads/ROBOMASTER_EP/20200515/RoboMaster%20EP%20Programming%20Guide%20V1.0.pdf

All quantitative example outputs in this package are derived from the supplied
handout's example parameters. Calibration and experimental tables must be filled
from your own measurements.
