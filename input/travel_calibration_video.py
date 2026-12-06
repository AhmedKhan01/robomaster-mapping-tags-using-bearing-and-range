"""Three separate straight drives for N7. Hardware integration is untested.

Tape measurements are actual translation of the SAME marked robot reference
point before/after each drive. They are not board distances or tag separations.
"""
import argparse
import csv
import math
import json
from pathlib import Path
import threading
import time


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--record-video',action='store_true')
    p.add_argument('--distance', type=float, default=1.2)
    p.add_argument('--runs', type=int, default=3)
    p.add_argument('--conn', choices=['ap','sta','rndis'], default='ap')
    p.add_argument('--out', default='calibration/travel_video01.csv')
    a = p.parse_args()
    if not math.isfinite(a.distance) or not .1 <= a.distance <= 1.5 or a.runs < 3:
        p.error('Choose distance 0.1 to 1.5 m and at least three drives')
    out = Path(a.out)
    if out.exists():
        p.error('Output already exists; choose a new --out to preserve earlier measurements')
    from robomaster import robot
    lock = threading.Lock()
    latest = dict(xy=None, t=0., yaw=None, yt=0.)

    def position_cb(data):
        with lock:
            latest['xy'] = (float(data[0]),float(data[1]))
            latest['t'] = time.monotonic()

    def attitude_cb(data):
        with lock:
            latest['yaw'] = float(data[0]); latest['yt'] = time.monotonic()

    def snapshot():
        with lock:
            if (latest['xy'] is None or latest['yaw'] is None or
                    time.monotonic()-min(latest['t'],latest['yt']) > .4):
                raise RuntimeError('Missing or stale odometry/heading; robot stopped')
            return latest['xy'], latest['yaw']

    ep = robot.Robot()
    rows = []
    connected = False
    recording = None
    video_dir = out.parent/(out.stem+'_videos')
    if a.record_video:
        video_dir.mkdir(parents=True,exist_ok=False)
    try:
        ep.initialize(conn_type=a.conn); connected = True
        if not ep.chassis.sub_position(cs=0, freq=20, callback=position_cb):
            raise RuntimeError('Position subscription failed')
        if not ep.chassis.sub_attitude(freq=20, callback=attitude_cb):
            raise RuntimeError('Attitude subscription failed')
        time.sleep(1)
        for n in range(1,a.runs+1):
            print(f'\nDrive {n}/{a.runs}: target {a.distance:.3f} m')
            print('Align along a clear straight line. Mark the start of one robot reference point.')
            if a.record_video:
                from camera_recording import CameraRecording
                recording=CameraRecording(ep,video_dir/f'drive{n:02d}_camera.avi').start()
            input('Press Enter to drive; Ctrl+C stops: ')
            start, yaw0 = snapshot()
            drive_start=time.monotonic()
            deadline = time.monotonic()+max(30,a.distance/.035+5)
            try:
                while True:
                    if recording is not None: recording.check()
                    current, yaw = snapshot()
                    if abs((yaw-yaw0+180)%360-180)>3:
                        raise RuntimeError('Heading drift over 3 degrees: repeat calibration after alignment')
                    travelled = math.hypot(current[0]-start[0],current[1]-start[1])
                    remaining = a.distance-travelled
                    if remaining <= .008:
                        break
                    if time.monotonic()>deadline:
                        raise RuntimeError('Drive timed out')
                    ep.chassis.drive_speed(x=min(.12,max(.035,.7*remaining)),y=0,z=0,timeout=.3)
                    time.sleep(.05)
            finally:
                ep.chassis.drive_speed(x=0,y=0,z=0,timeout=.3)
            time.sleep(1.5)
            stop, _ = snapshot()
            settled_at=time.monotonic()
            if recording is not None:
                recording.check()
                recording.stop()
                recording=None
                (video_dir/f'drive{n:02d}_events.json').write_text(json.dumps(dict(
                    drive_start_monotonic_s=drive_start,settled_endpoint_monotonic_s=settled_at,
                    timestamp_note='Receipt/host monotonic timestamps; not camera hardware acquisition time'),indent=2)+'\n')
            odom = math.hypot(stop[0]-start[0],stop[1]-start[1])
            print(f'Settled odometry travel: {odom:.6f} m')
            print('Tape the translation of that same reference point. Use metres.')
            while True:
                try:
                    tape = float(input('Actual taped travel (m): '))
                    if not math.isfinite(tape) or tape<=0:
                        raise ValueError
                    break
                except ValueError:
                    print('Enter a positive number in metres.')
            rows.append(dict(drive=n,odom_m=odom,tape_m=tape))
            out.parent.mkdir(parents=True,exist_ok=True)
            with out.open('w',newline='') as f:
                w=csv.DictWriter(f,fieldnames=['drive','odom_m','tape_m']);w.writeheader();w.writerows(rows)
            print('Drive saved. Recording stopped; reposition before the next drive.')
        sigma = math.sqrt(sum((r['tape_m']-r['odom_m'])**2 for r in rows)/len(rows))
        print(f'\nsigma_s = {sigma:.8f} m')
        print(f'Run: python calibrate.py travel {out}')
    finally:
        if connected:
            try: ep.chassis.drive_speed(x=0,y=0,z=0,timeout=.3)
            except Exception: pass
            if recording is not None:
                try: recording.stop()
                except Exception as exc: print('Recording cleanup:',exc)
            for fn in [ep.chassis.unsub_position,ep.chassis.unsub_attitude,ep.close]:
                try: fn()
                except Exception: pass


if __name__ == '__main__':
    main()
