# Camera recording during range and travel calibration

These new filenames add optional recording without replacing the earlier scripts.
They use the SAME robot.Robot instance that performs calibration, and never open
a competing SDK connection. Close earlier preview programs before running them.
No additional packages are needed beyond your working SDK/OpenCV environment.

The forward camera records original 1280 x 720 colour frames to MJPEG AVI. Each
clip has a .frames.csv sidecar with the actual host receipt times. Nominal playback
is 20 fps; acquisition can vary, so use timestamps, not frame/fps, for exact timing.
No frames are invented to fill gaps. The scripts do not display a preview window;
the terminal prints when recording starts and where the clip is saved.

## Install

Download Phase5_Video_Recording_Update.zip into Windows Downloads. In your existing
project terminal:

```bash
WIN_HOME=$(cmd.exe /c 'echo %USERPROFILE%' 2>/dev/null | tr -d '\r')
unzip "$(wslpath "$WIN_HOME")/Downloads/Phase5_Video_Recording_Update.zip" -d ~/SCE672_Phase5_Run/phase5_solution
cd ~/SCE672_Phase5_Run/phase5_solution
source .venv/bin/activate
```

Optional focused tests (no physical SDK connection):

```bash
python -m unittest discover -s tests -p test_video_recording.py -v
```

## Range calibration, with recording

Use a NEW output folder. If you already completed a valid earlier calibration,
retain it; a new recording run should not overwrite the earlier observations.

```bash
python range_calibration_video.py --dx 0.090 --samples 75 --record-video --out calibration/range_video01
```

For each of the three prompted camera-to-plane positions (about 1.8, 2.2, 2.6 m),
enter the actual tape measurement. The script connects, starts camera recording,
then collects the fresh ToF samples. Recording ends before it disconnects and
prompts for the next manual repositioning. This range script sends no chassis or
arm movement commands.

Outputs include:

    calibration/range_video01/position01_camera.avi
    calibration/range_video01/position02_camera.avi
    calibration/range_video01/position03_camera.avi
    calibration/range_video01/position01_camera.frames.csv
    calibration/range_video01/raw_range.csv
    calibration/range_video01/range_noise.json

## Travel calibration, with recording

Manually reset to a suitable start before each of the three drives. For the
planned 2.4 m initial camera gap, calibration travel is about 1.2 m. Tape the
displacement of the SAME marked robot reference point, not a tag separation.

```bash
python travel_calibration_video.py --distance 1.2 --runs 3 --record-video --out calibration/travel_video01.csv
python calibrate.py travel calibration/travel_video01.csv > calibration/travel_noise_video01.json
```

For each drive, recording starts BEFORE the prompt to press Enter. The robot
moves only after you press Enter. Recording continues through the drive and
settling period, then ends before you enter the tape measurement. Ctrl+C stops
the drive; cleanup sends zero speed and attempts to finalize the current clip.
Recording errors during the drive cause an exception and a stop command, rather
than silently declaring a successful recorded run.

Outputs include:

    calibration/travel_video01_videos/drive01_camera.avi
    calibration/travel_video01_videos/drive02_camera.avi
    calibration/travel_video01_videos/drive03_camera.avi
    calibration/travel_video01_videos/drive01_camera.frames.csv
    calibration/travel_video01_videos/drive01_events.json
    calibration/travel_video01.csv

Both the calibration CSV and video directories must be new, preserving earlier
measurements. Keep the present separate boards fixed, per your setup constraint;
the range correction is an effective correction for that setup and does not
prove that every return originated at the tag plane.

The calibrated Phase 5 trial collector already records camera.avi automatically.
This update adds recording to the two separate calibration procedures as well.
These are forward-camera recordings, not an external view of the chassis. The
final demonstration benefits from a phone/external view showing physical travel.

## Validation

Tests write and decode an actual AVI using synthetic frames, check matching frame
timestamps, reject a wrong-size stream, and verify range correction math. They
do not test recording against the physical robot. Do not interpret their synthetic
images or calibration values as experimental evidence. The real robot provides
all actual video and measurement data when you run the commands above.
