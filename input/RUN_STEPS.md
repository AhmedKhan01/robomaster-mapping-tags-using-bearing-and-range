# Run Phase 5 in order

Use Ubuntu and your existing working RoboMaster/Phase 4 Python environment.
The mathematical estimator is tested; hardware acquisition and calibration
scripts need verification on your robot. All distances entered below are metres.

## 1. Extract and open

Download SCE672_Phase5_Step_by_Step_Code.zip into Ubuntu Downloads, then:

```bash
cd ~/Downloads
unzip SCE672_Phase5_Step_by_Step_Code.zip -d SCE672_Phase5_Run
cd SCE672_Phase5_Run/phase5_solution
```

Activate your existing Phase 4 environment if it uses one. The next command must
work before proceeding. Do not create an empty new venv and expect the SDK there.

```bash
python -c "import robomaster, cv2, numpy; print('SDK, OpenCV and NumPy available')"
python -m pip install -r requirements.txt
```

## 2. Check the worked example, without robot motion

```bash
python -m unittest discover -s tests -v
python phase5.py examples/worked_metadata.json examples/worked_frames.csv --out worked_output
```

Expected d12=0.602389, d13=0.450129, d23=1.052518 m. Outputs are not real trials.

## 3. Measure camera-to-ToF offset

Measure the sensor's forward offset from the camera, positive if ahead. Connect
Ubuntu to the robot as you did in Phase 4. Default connection is AP. Change
--conn to sta or rndis on hardware commands if that matches your working setup.

```bash
read -r -p "Sensor ahead of camera, metres (signed): " DX
```

This shell variable lasts in this terminal. Re-enter it in a new terminal.
Use a forward-facing ToF channel; --tof-index defaults to 0 and can be 0..3.
Use official numbered red markers. Change --ids if actual callback labels differ.
Before trials, verify the 3 m detector configuration with the course-supported
method. The Python Vision API used here has no documented setter for it; see README.

## 4. Calibrate bearings at the physical halfway position

Manually park at halfway. This mode will not command a drive. All three tags must
be identified. Check raw ranges against the tape and resolve a floor/background
return before using them in a trial.

```bash
python collect_robot.py --stationary --out calibration/bearing --dx "$DX" --frames 250
python calibrate.py bearing calibration/bearing/frames.csv > calibration/bearing_noise.json
python -m json.tool calibration/bearing_noise.json
```

If the collector fails, resolve it before running the next command. Never use an
empty/incomplete noise JSON. The stationary file's location label is ignored by
the calibration utility; the robot must physically be at halfway.

## 5. Calibrate travel with three independent drives

For the suggested D=2.4 m layout, use 1.2 m calibration travel. Adjust --distance
if your intended drive differs. Each drive waits for Enter, then asks for actual
tape-measured travel of the same marked robot reference point. It does not
automatically reverse: reset manually between runs. Ctrl+C stops movement.

```bash
python travel_calibration.py --distance 1.2 --runs 3 --out calibration/travel.csv
python calibrate.py travel calibration/travel.csv > calibration/travel_noise.json
python -m json.tool calibration/travel_noise.json
```

Do not use a zero noise value, and do not use example errors as calibration data.
Scripts refuse existing acquisition output folders/files; choose a new name for
a genuine repeat rather than overwriting your earlier run.

## 5b. Characterize range at three separate distances

Use three sensor-face-to-board distances spanning your intended range. At each
position make sure all tags are identifiable, then run its stationary command.
This logs native range samples as well as bearings; it does not command a drive.

```bash
python collect_robot.py --stationary --out calibration/range1 --dx "$DX" --frames 100
```

Reposition to the second distance, then:

```bash
python collect_robot.py --stationary --out calibration/range2 --dx "$DX" --frames 100
```

Reposition to the third distance, then:

```bash
python collect_robot.py --stationary --out calibration/range3 --dx "$DX" --frames 100
```

Keep the three tape distances in order. Enter SENSOR-to-board distance, not
camera-to-board distance, when prompted below:

```bash
python - <<'PY'
import csv
import math
from pathlib import Path
rows = []
for n in [1, 2, 3]:
    tape = float(input(f'Actual sensor-face-to-board distance for range{n}, metres: '))
    if not math.isfinite(tape) or tape <= 0:
        raise ValueError('Need a positive finite tape distance')
    with Path(f'calibration/range{n}/range_log.csv').open(newline='') as f:
        samples = [float(r['range_m']) for r in csv.DictReader(f) if r['phase']=='start']
    if len(samples) < 50:
        raise ValueError(f'range{n} has fewer than 50 readings; repeat that calibration')
    rows.extend({'tape_m':tape, 'range_m':r} for r in samples)
with Path('calibration/range.csv').open('w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=['tape_m','range_m'])
    w.writeheader()
    w.writerows(rows)
PY

python calibrate.py range calibration/range.csv > calibration/range_characterization.json
python -m json.tool calibration/range_characterization.json
```

This reports measured biases for discussion. The trial commands below apply no
bias correction and use the brief's permitted 5% range uncertainty convention.
If a reading is clearly the floor/background, correct the mounting/return before
any trials. Return to the original fixed setup after these separate calibrations.

## 6. Load your measured noise values

```bash
SIGMA_REL=$(python -c "import json; print(json.load(open('calibration/bearing_noise.json'))['sigma_rel_rad'])")
SIGMA_S=$(python -c "import json; print(json.load(open('calibration/travel_noise.json'))['sigma_s_m'])")
```

Without a range-bias correction, the trial collector uses sigma_r=0.05*r, as
allowed by the brief. Still perform its separate range characterization: collect
50 readings at each of three board distances and record their biases. For an
explicit calibrated correction, use the range procedure and --bias/--sigma-r
options explained in README. A correction must never be fitted to scored tag pairs.

## 7. Collect trial 1

Return to the marked start, square to the board and facing Tag 1. Ensure the ToF
reading is the board distance. The script collects start observations, displays
the range/target, then waits for Enter before driving. It records actual travel
and collects the second observation burst. q in the preview or Ctrl+C stops it.

```bash
python collect_robot.py --out trials/trial01 --dx "$DX" --sigma-s "$SIGMA_S" --sigma-rel "$SIGMA_REL" --frames 200
```

Inspect raw data/geometry before accepting the trial. If the script fails, repeat
under a new folder name; do not treat its partial files as a complete experiment.

## 8. Estimate trial 1

```bash
python phase5.py trials/trial01/metadata.json trials/trial01/frames.csv --out results/trial01
python -m json.tool results/trial01/results.json
```

The map is results/trial01/map.png. The per-update log is history.csv in the same
folder. Results include positions, distances, uncertainty and innovation statistics.

## 9. Repeat the physical experiment four more times

For each pair of commands below, first manually return the robot to the marked
start and verify alignment. Keep the board and tags fixed. Run one pair at a time.

```bash
python collect_robot.py --out trials/trial02 --dx "$DX" --sigma-s "$SIGMA_S" --sigma-rel "$SIGMA_REL" --frames 200
python phase5.py trials/trial02/metadata.json trials/trial02/frames.csv --out results/trial02
```

Reset physically, then:

```bash
python collect_robot.py --out trials/trial03 --dx "$DX" --sigma-s "$SIGMA_S" --sigma-rel "$SIGMA_REL" --frames 200
python phase5.py trials/trial03/metadata.json trials/trial03/frames.csv --out results/trial03
```

Reset physically, then:

```bash
python collect_robot.py --out trials/trial04 --dx "$DX" --sigma-s "$SIGMA_S" --sigma-rel "$SIGMA_REL" --frames 200
python phase5.py trials/trial04/metadata.json trials/trial04/frames.csv --out results/trial04
```

Reset physically, then:

```bash
python collect_robot.py --out trials/trial05 --dx "$DX" --sigma-s "$SIGMA_S" --sigma-rel "$SIGMA_REL" --frames 200
python phase5.py trials/trial05/metadata.json trials/trial05/frames.csv --out results/trial05
```

## 10. Enter the evaluation tape measurements and score

Only after estimation, fill templates/tape_truth.csv using independent tape
measurements of the tag CENTRES. The interactive command avoids example truth.

```bash
python - <<'PY'
import csv
import math
from pathlib import Path
path = Path('templates/tape_truth.csv')
rows = []
for pair in ['12', '13', '23']:
    while True:
        try:
            value = float(input(f'Tape distance for pair {pair}, metres: '))
            if not math.isfinite(value) or value <= 0:
                raise ValueError
            break
        except ValueError:
            print('Enter a positive finite distance in metres.')
    rows.append({'pair': pair, 'tape_distance_m': value})
with path.open('w', newline='') as f:
    writer = csv.DictWriter(f, fieldnames=['pair', 'tape_distance_m'])
    writer.writeheader()
    writer.writerows(rows)
PY

python evaluate.py templates/tape_truth.csv \
  results/trial01/results.json \
  results/trial02/results.json \
  results/trial03/results.json \
  results/trial04/results.json \
  results/trial05/results.json \
  --out evaluation
```

Final score tables: evaluation/trial_errors.csv and evaluation/summary.csv.
Keep raw logs and camera recordings. An external video is needed to clearly show
the robot's physical movement. See README for the report and submission checklist.
