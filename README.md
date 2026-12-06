# SCE672 Phase 5: Robot Mapping

**Mohammad Ahmed Khan · Student ID: 202531150**

I used a RoboMaster robot, calibrated camera bearings and range/odometry measurements to estimate the positions of three AprilTags. This repository contains my five experimental trials, calibration files, EKF code, results and report.

## Report and results

- [Report (PDF)](output/SCE672_Phase5_Report_Draft.pdf)
- [Editable report (Word)](output/SCE672_Phase5_Report_Draft.docx)
- [Distance errors by trial](output/trial_errors.csv)
- [Summary](output/summary.csv)

The independent tape distances were 0.580 m, 0.450 m and 1.030 m for Tags 1–2, 1–3 and 2–3. Across five trials, the mean absolute errors were 28.52 mm, 35.04 mm and 63.56 mm, respectively. All three distances were consistently underestimated. Trials 2 and 3 each rejected the 200 halfway measurements of Tag 3; I retained these trials in the evaluation.

## Files

| Folder | Contents |
| --- | --- |
| `input/` | Experimental code, camera calibration, range/travel/bearing calibration and five recorded trial logs |
| `input/trials/` | Metadata, frames, range, attitude and odometry logs |
| `input/results/` | Original saved EKF results and update histories |
| `analysis/` | Offline replay, plotting and test scripts |
| `output/` | Report, recomputed results and evaluation tables |
| `figures/` | Setup image and result plots |
| `evaluation/` | Original evaluation tables |

Camera AVI recordings are kept separately and are not included in this repository.

## Reproduce the analysis

These offline commands do not connect to or move the robot. I used Python 3.8 for robot collection.

```bash
python -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements_review.txt
python analysis/audit_project.py
python analysis/plot_results.py
python analysis/run_tests.py
```

To replay one trial directly:

```bash
python input/phase5.py input/trials/phase5_trial01/metadata.json input/trials/phase5_trial01/frames.csv --out replay/phase5_trial01
```

## Interpretation

The saved maps reproduce from the recorded logs, but this does not establish physical accuracy. The separate boards leave the ToF return surface uncertain, and the additive range correction did not transfer consistently. Frame correlation, geometry assumptions and systematic errors also limit the covariance interpretation. I discuss these limitations in the report.
