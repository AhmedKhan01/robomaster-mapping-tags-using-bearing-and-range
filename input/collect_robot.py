"""EP Core collection scaffold using public RoboMaster SDK APIs.

Hardware integration is UNTESTED here. First run --stationary. Read README.md
for the 3 m marker setting limitation and the required ToF channel/unit check.
"""
import argparse
import csv
import json
import math
import threading
import time
from pathlib import Path

import numpy as np


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', required=True)
    p.add_argument('--conn', choices=['ap','sta','rndis'], default='ap')
    p.add_argument('--stationary', action='store_true', help='Log only; NEVER command a drive')
    p.add_argument('--frames', type=int, default=200)
    p.add_argument('--ids', nargs=3, default=['1','2','3'])
    p.add_argument('--tof-index', type=int, choices=range(4), default=0)
    p.add_argument('--dx', type=float, required=True, help='Sensor ahead of camera, metres (signed)')
    p.add_argument('--bias', type=float, default=0.)
    p.add_argument('--sigma-r', type=float, help='Metres; default 5 percent of raw ToF range')
    p.add_argument('--sigma-s', type=float, help='Metres, from separate three-drive calibration')
    p.add_argument('--sigma-rel', type=float, help='Radians, from separate stationary calibration')
    p.add_argument('--alpha', type=float, default=905.)
    p.add_argument('--u0', type=float, default=640.)
    a = p.parse_args()
    if not a.stationary and (a.sigma_s is None or a.sigma_rel is None):
        p.error('Trial mode requires measured --sigma-s and --sigma-rel')
    if a.frames < 1 or a.alpha <= 0 or len(set(a.ids)) != 3:
        p.error('Positive frame count/focal length and three distinct marker IDs required')
    for value in [a.sigma_r, a.sigma_s, a.sigma_rel]:
        if value is not None and (not math.isfinite(value) or value <= 0):
            p.error('Noise figures must be finite and positive')
    from robomaster import robot, camera, vision
    import cv2

    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=False)  # Refuse to overwrite an earlier trial.
    lock = threading.Lock()
    state = dict(odom=None, odom_t=0., yaw=None, yaw_t=0., markers=[], marker_t=0.,
                 phase='idle', rows=[], ranges=[], odoms=[], attitudes=[])
    t0 = time.monotonic()

    def marker_cb(items):
        now = time.monotonic()
        try:
            valid = {}
            for xd, yd, w, h, marker_id in items:
                if not (0 <= xd <= 1 and 0 <= yd <= 1):
                    continue
                marker_id = str(marker_id)
                if marker_id in valid:  # Ambiguous repeated ID: drop callback.
                    return
                valid[marker_id] = math.atan2(a.u0-1280*xd, a.alpha)
            with lock:
                state['markers'] = list(items); state['marker_t'] = now
                if state['phase'] in ['start','halfway'] and all(i in valid for i in a.ids):
                    state['rows'].append(dict(time_s=now-t0, location=state['phase'],
                        **{f'beta{k}_rad':valid[i] for k,i in enumerate(a.ids,1)}))
        except (ValueError, TypeError):
            return

    def tof_cb(values):
        now = time.monotonic()
        # Native DJI ToF values are millimetres; confirm on YOUR hardware first.
        value = float(values[a.tof_index])
        if math.isfinite(value) and 100 <= value <= 10000:
            with lock:
                state['ranges'].append(dict(time_s=now-t0, phase=state['phase'], range_m=value/1000))

    def position_cb(value):
        now = time.monotonic()
        with lock:
            state['odom'] = tuple(value); state['odom_t'] = now
            state['odoms'].append(dict(time_s=now-t0, x_m=value[0], y_m=value[1], z_m=value[2]))

    def attitude_cb(value):
        now = time.monotonic()
        with lock:
            state['yaw'] = float(value[0]); state['yaw_t'] = now
            state['attitudes'].append(dict(time_s=now-t0, yaw_deg=value[0], pitch_deg=value[1], roll_deg=value[2]))

    ep = robot.Robot()
    writer = None
    metadata = None
    initialized = False

    def tick():
        image = ep.camera.read_cv2_image(strategy='newest', timeout=2)
        if image is None or image.shape[:2] != (720,1280):
            raise RuntimeError('Need a live 1280 x 720 image; stream absent or wrong size')
        with lock:
            markers = list(state['markers']) if time.monotonic()-state['marker_t'] < .4 else []
            phase = state['phase']; count = sum(r['location']==phase for r in state['rows'])
        for xd,yd,w,h,mid in markers:
            u,v = int(1280*xd), int(720*yd)
            cv2.circle(image,(u,v),5,(0,255,0),2)
            cv2.putText(image,str(mid),(u+8,v),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,255,0),2)
        cv2.putText(image,f'{phase}  samples={count}  q=stop', (20,35),cv2.FONT_HERSHEY_SIMPLEX,.8,(0,255,255),2)
        cv2.imshow('Phase 5',image)
        if writer is not None: writer.write(image)
        if cv2.waitKey(1)&255 == ord('q'): raise KeyboardInterrupt

    def collect(phase):
        with lock:
            state['phase']=phase
        deadline = time.monotonic()+max(60, a.frames)
        while True:
            tick()
            with lock:
                n=sum(r['location']==phase for r in state['rows'])
            if n >= a.frames: break
            if time.monotonic() > deadline:
                raise RuntimeError('Too few simultaneous detections: check IDs, 3 m setting, board and lighting')
        with lock: state['phase']='idle'

    try:
        ep.initialize(conn_type=a.conn); initialized=True
        if not ep.chassis.sub_position(cs=0,freq=20,callback=position_cb):
            raise RuntimeError('Position subscription failed')
        if not ep.chassis.sub_attitude(freq=20,callback=attitude_cb):
            raise RuntimeError('Attitude subscription failed')
        if not ep.sensor.sub_distance(freq=20,callback=tof_cb):
            raise RuntimeError('ToF subscription failed')
        if not ep.vision.sub_detect_info(name=vision.MARKER,color='red',callback=marker_cb):
            raise RuntimeError('Marker subscription failed')
        ep.camera.start_video_stream(display=False,resolution=camera.STREAM_720P)
        writer=cv2.VideoWriter(str(out/'camera.avi'),cv2.VideoWriter_fourcc(*'MJPG'),20,(1280,720))
        if not writer.isOpened(): raise RuntimeError('Video writer failed')
        collect('start')
        if a.stationary:
            print('Stationary calibration saved; robot was not commanded to move.')
            return
        with lock:
            initial_ranges = [r['range_m'] for r in state['ranges'] if r['phase']=='start']
        if len(initial_ranges) < 50: raise RuntimeError('Need at least 50 initial ToF readings')
        raw = float(np.mean(initial_ranges))
        Dr = raw-a.bias+a.dx
        if not 1.6 <= Dr <= 2.6: raise RuntimeError('Corrected camera range outside assignment layout limits')
        print(f'Raw range={raw:.4f} m; camera distance={Dr:.4f} m; target travel={Dr/2:.4f} m')
        print('Confirm ToF channel/units and board return, marker range setting, offsets and clear path.')
        input('Press Enter to perform this straight drive; Ctrl+C cancels: ')
        tick()
        with lock:
            start = np.array(state['odom'][:2]) if state['odom'] else None
            yaw0 = state['yaw']
            state['phase']='drive'
        if start is None or yaw0 is None: raise RuntimeError('Missing odometry/heading')
        deadline=time.monotonic()+30
        while True:
            tick()
            with lock:
                now=time.monotonic()
                if now-state['odom_t']>.4 or now-state['yaw_t']>.4:
                    raise RuntimeError('Stale odometry/attitude; stopping')
                position=np.array(state['odom'][:2]); yaw=state['yaw']
            turn=abs((yaw-yaw0+180)%360-180)
            if turn>3: raise RuntimeError('Heading changed more than 3 degrees; realign and repeat')
            travelled=float(np.linalg.norm(position-start))
            remaining=Dr/2-travelled
            if remaining<=.008: break
            if time.monotonic()>deadline: raise RuntimeError('Drive timeout')
            ep.chassis.drive_speed(x=min(.12,max(.035,.7*remaining)),y=0,z=0,timeout=.3)
        ep.chassis.drive_speed(x=0,y=0,z=0,timeout=.3)
        end_settle=time.monotonic()+1.5
        while time.monotonic()<end_settle: tick()
        with lock:
            stop=np.array(state['odom'][:2]); state['phase']='idle'
        so=float(np.linalg.norm(stop-start))
        # Magnitude of straight displacement, not command target or accumulated jitter.
        metadata=dict(range_raw_m=raw,range_bias_m=a.bias,sensor_ahead_camera_m=a.dx,
            odom_travel_m=so,sigma_r_m=a.sigma_r if a.sigma_r else .05*raw,
            sigma_s_m=a.sigma_s,sigma_rel_rad=a.sigma_rel,alpha_px=a.alpha,
            command_target_m=Dr/2, odom_start_xy_m=start.tolist(),odom_stop_xy_m=stop.tolist(),
            complete=False,data_label='ROBOT TRIAL - inspect logs before inclusion')
        collect('halfway')
        metadata['complete']=True
        print('Collected both stops. Inspect drift and raw logs, then run phase5.py.')
    finally:
        if initialized:
            try: ep.chassis.drive_speed(x=0,y=0,z=0,timeout=.3)
            except Exception: pass
            for fn in [lambda:ep.vision.unsub_detect_info(name=vision.MARKER),
                       ep.sensor.unsub_distance,ep.chassis.unsub_position,ep.chassis.unsub_attitude,
                       ep.camera.stop_video_stream]:
                try: fn()
                except Exception: pass
            ep.close()
        if writer is not None: writer.release()
        cv2.destroyAllWindows()
        with lock:
            for filename,key in [('frames.csv','rows'),('range_log.csv','ranges'),
                                 ('odometry.csv','odoms'),('attitude.csv','attitudes')]:
                rows=list(state[key])
                if rows:
                    with (out/filename).open('w',newline='') as f:
                        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
        if metadata:
            (out/'metadata.json').write_text(json.dumps(metadata,indent=2)+'\n')


if __name__=='__main__':
    main()
