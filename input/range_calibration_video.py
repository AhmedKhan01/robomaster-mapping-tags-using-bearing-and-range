"""Three-distance ToF characterization for Phase 5. No motion commands.

Measures an effective additive correction for the unchanged physical setup.
Tape distances are camera-to-tag-plane distances, NOT scored tag separations.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import statistics
import threading
import time


def summarize(groups, dx):
    if len(groups) < 3:
        raise ValueError('Need three independent tape-measured positions')
    summaries=[]
    errors=[]
    for camera_distance, samples in groups:
        if not samples or not all(math.isfinite(v) and .1<=v<=10 for v in samples):
            raise ValueError('Invalid or missing sensor samples')
        expected=camera_distance-dx
        error=[r-expected for r in samples]
        errors.extend(error)
        summaries.append(dict(camera_tape_m=camera_distance,sensor_expected_m=expected,
            readings=len(samples),mean_raw_m=statistics.mean(samples),
            bias_at_position_m=statistics.mean(error),
            min_raw_m=min(samples),max_raw_m=max(samples),
            flicker_sd_m=statistics.stdev(samples) if len(samples)>1 else 0.))
    if len(set(g[0] for g in groups))<3:
        raise ValueError('Use three distinct taped distances')
    bias=statistics.mean(errors)
    sigma=max(abs(e-bias) for e in errors)
    if sigma<=0:
        raise ValueError('Zero residual uncertainty: include physical measurement uncertainty')
    return dict(sensor_ahead_camera_m=dx,range_bias_m=bias,sigma_r_m=sigma,
                camera_distance_span_m=[min(g[0] for g in groups),max(g[0] for g in groups)],
                positions=summaries,
                correction='camera distance Dr = raw ToF r - range_bias_m + sensor_ahead_camera_m',
                uncertainty_rule='N6: largest absolute residual after additive correction, used as conservative sigma_r',
                setup_note='Separate fixed boards retained at user instruction. Correction is specific to this setup and cannot identify which surface produced the return.',
                limitations='Calibration-fit residuals are not independent validation. Check the return and transfer at a separate taped distance; no tag-to-tag scoring measurements are used.')


def acquire(samples, tof_index, video_path=None):
    from robomaster import robot
    ep=robot.Robot()
    lock=threading.Lock()
    ready=threading.Event()
    rows=[]
    active=False
    subscribed=False
    recording=None

    def callback(values):
        nonlocal active
        try:
            r=float(values[tof_index])/1000.
        except (ValueError,TypeError,IndexError):
            return
        if not math.isfinite(r) or not .1<=r<=10: return
        with lock:
            if active and len(rows)<samples:
                rows.append((time.monotonic(),r))
                if len(rows)>=samples:
                    active=False
                    ready.set()
    try:
        ep.initialize(conn_type='ap')
        subscribed=ep.sensor.sub_distance(freq=10,callback=callback)
        if not subscribed: raise RuntimeError('ToF subscription failed')
        if video_path is not None:
            from camera_recording import CameraRecording
            recording=CameraRecording(ep,video_path).start()
        time.sleep(1.)
        with lock: active=True
        if not ready.wait(timeout=max(15.,3*samples/10)):
            raise RuntimeError('Too few valid ToF readings; check the sensor connection and index')
        if recording is not None: recording.check()
        return rows
    finally:
        if recording is not None:
            try: recording.stop()
            except Exception as exc: print('Recording cleanup:',exc)
        if subscribed:
            try: ep.sensor.unsub_distance()
            except Exception: pass
        try: ep.close()
        except Exception: pass


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--record-video',action='store_true')
    p.add_argument('--dx',type=float,default=.09)
    p.add_argument('--samples',type=int,default=75)
    p.add_argument('--tof-index',type=int,choices=range(4),default=0)
    p.add_argument('--out',default='calibration/range_video01')
    a=p.parse_args()
    if not math.isfinite(a.dx) or a.samples<50: p.error('Need a finite offset and at least 50 samples per position')
    out=Path(a.out)
    out.mkdir(parents=True,exist_ok=False)
    groups=[]
    with (out/'raw_range.csv').open('x',newline='') as f:
        writer=csv.writer(f)
        writer.writerow(['position','camera_tape_m','sensor_expected_m','receipt_monotonic_s','raw_range_m'])
        for n,target in enumerate([1.8,2.2,2.6],1):
            print(f'\nPosition {n}/3: manually place the CAMERA about {target:.1f} m from the fixed tag plane.')
            print('The SDK connection is closed between positions. No chassis or arm commands are sent.')
            print('Use a tape; measure from the same camera reference point as before.')
            while True:
                try:
                    distance=float(input('Enter actual taped CAMERA-to-plane distance in metres, then press Enter: '))
                    if not math.isfinite(distance) or not .3<=distance<=4 or distance-a.dx<=.1:
                        raise ValueError
                    if any(abs(distance-d)<.05 for d,_ in groups):
                        raise ValueError
                    break
                except ValueError:
                    print('Enter a positive finite distance distinct from the previous positions.')
            print(f'Collecting {a.samples} fresh ToF samples; keep the robot still...')
            rows=acquire(a.samples,a.tof_index,
                out/f'position{n:02d}_camera.avi' if a.record_video else None)
            for stamp,r in rows:writer.writerow([n,distance,distance-a.dx,stamp,r])
            f.flush()
            values=[r for _,r in rows]
            groups.append((distance,values))
            print(f'Mean raw range={statistics.mean(values):.4f} m; expected sensor gap={distance-a.dx:.4f} m')
    result=summarize(groups,a.dx)
    (out/'range_noise.json').write_text(json.dumps(result,indent=2)+'\n')
    print('\n'+json.dumps(result,indent=2))
    print(f'\nSaved {out}/range_noise.json and raw_range.csv')
    print('Next, check this correction at a separate taped camera distance (suggested 2.4 m).')


if __name__=='__main__':
    main()
