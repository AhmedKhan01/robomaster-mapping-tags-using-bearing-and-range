"""Offline audit of the preserved Phase 5 upload. Never imports the robot SDK.

Run from any directory: python analysis/audit_project.py
Input files are preserved; derived tables/figures are written separately.
"""
import csv
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import sys
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
INPUT=ROOT/'input'
OUT=ROOT/'output'
FIG=ROOT/'figures'
OUT.mkdir(exist_ok=True);FIG.mkdir(exist_ok=True)
spec=importlib.util.spec_from_file_location('recorded_phase5',INPUT/'phase5.py')
ekf=importlib.util.module_from_spec(spec);spec.loader.exec_module(ekf)

TRUTH={'12':.580,'13':.450,'23':1.030}
END_GAPS=[1.180,1.190,1.190,1.180,1.185]
START_GAP=2.400


def rows(path):
    with path.open(newline='') as f:return list(csv.DictReader(f))


def write_csv(name,data):
    with (OUT/name).open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(data[0]));writer.writeheader();writer.writerows(data)


def run():
    trials=[];errors=[];groups=[];bearings=[];consistency=[];full=[]
    npz=INPUT/'camera_phase4.npz'
    camera_hash=hashlib.sha256(npz.read_bytes()).hexdigest()
    with np.load(npz,allow_pickle=False) as cal:
        K=cal['K'];dist=cal['dist'];image_size=cal['image_size'];rms=float(cal['rms_px'])
    frozen=[]
    for n in range(1,6):
        name=f'phase5_trial{n:02d}'
        folder=INPUT/'trials'/name
        meta=json.loads((folder/'metadata.json').read_text())
        recorded=json.loads((INPUT/'results'/name/'results.json').read_text())
        assert meta['complete'] is True
        assert meta['camera_calibration']['sha256']==camera_hash
        frozen.append([meta[k] for k in ['range_bias_m','sensor_ahead_camera_m','sigma_r_m','sigma_s_m','sigma_rel_rad']])
        data=rows(folder/'frames.csv')
        assert len(data)==400 and len({r['time_s'] for r in data})==400
        assert sum(r['location']=='start' for r in data)==200
        assert sum(r['location']=='halfway' for r in data)==200
        assert all(float(a['time_s'])<float(b['time_s']) for a,b in zip(data,data[1:]))
        readings,half=ekf.read_frames(folder/'frames.csv')
        Dr=meta['range_raw_m']-meta['range_bias_m']+meta['sensor_ahead_camera_m']
        so=meta['odom_travel_m']
        sigma=max(meta['sigma_rel_rad'],np.sqrt(2)/meta['alpha_px'])
        x,P=ekf.initialise(Dr,so,meta['sigma_r_m'],meta['sigma_s_m'],*half)
        diagnostics=[]
        history=rows(INPUT/'results'/name/'history.csv')
        assert len(history)==800
        for idx,(z,tag,location) in enumerate(readings):
            x,P,d=ekf.scalar_update(x,P,z,tag,location,sigma*sigma)
            diagnostics.append(d)
            saved=history[idx]
            assert (saved['accepted']=='True')==d['accepted']
            np.testing.assert_allclose(x,[float(saved[k]) for k in ['D_m','s_m','y2_m','y3_m']],atol=1e-10,rtol=0)
        answer=ekf.result(x,P,Dr,so,diagnostics)
        np.testing.assert_allclose(x,recorded['state_m'],atol=1e-10,rtol=0)
        np.testing.assert_allclose(P,recorded['covariance_m2'],atol=1e-12,rtol=0)
        dx=meta['odom_stop_xy_m'][0]-meta['odom_start_xy_m'][0]
        dy=meta['odom_stop_xy_m'][1]-meta['odom_start_xy_m'][1]
        np.testing.assert_allclose(math.hypot(dx,dy),so,atol=1e-12,rtol=0)
        raw=rows(folder/'range_log.csv')
        start_raw=[float(r['range_m']) for r in raw if r['phase']=='start']
        np.testing.assert_allclose(np.mean(start_raw),meta['range_raw_m'],atol=1e-12,rtol=0)
        start=[r for r in data if r['location']=='start'];half_frames=[r for r in data if r['location']=='halfway']
        ts=float(start[-1]['time_s']);te=float(half_frames[0]['time_s'])
        attitude=rows(folder/'attitude.csv')
        moving_yaw=[float(r['yaw_deg']) for r in attitude if ts<=float(r['time_s'])<=te]
        beta1_start=np.mean([float(r['beta1_rad']) for r in start])
        t=dict(trial=n,raw_range_m=meta['range_raw_m'],corrected_Dr_m=Dr,command_target_m=meta['command_target_m'],
               odom_so_m=so,D_est_m=float(x[0]),s_est_m=float(x[1]),y2_est_m=float(x[2]),y3_est_m=float(x[3]),
               D_minus_Dr_m=float(x[0]-Dr),s_minus_so_m=float(x[1]-so),
               camera_start_tape_m=START_GAP,camera_end_tape_m=END_GAPS[n-1],
               tape_gap_reduction_m=START_GAP-END_GAPS[n-1],
               remaining_est_m=float(x[0]-x[1]),sigma_D_m=float(np.sqrt(P[0,0])),sigma_s_m=float(np.sqrt(P[1,1])),
               accepted=answer['accepted'],rejected=answer['rejected'],mean_accepted_d2=answer['mean_accepted_d2'],
               mean_all_d2=answer['mean_all_d2'],start_tag1_bearing_deg=float(np.degrees(beta1_start)),
               yaw_span_between_bursts_deg=max(moving_yaw)-min(moving_yaw))
        trials.append(t)
        for pair in ['12','13','23']:
            value=answer['distances_m'][pair];sd=answer['distance_std_m'][pair];error=value-TRUTH[pair]
            errors.append(dict(trial=n,pair=pair,tape_distance_m=TRUTH[pair],estimate_m=value,std_m=sd,
                               signed_error_m=error,absolute_error_m=abs(error),
                               ci95_lower_m=value-1.96*sd,ci95_upper_m=value+1.96*sd,
                               tape_inside_ci95=abs(error)<=1.96*sd))
        for location in ['start','halfway']:
            rr=[r for r in data if r['location']==location]
            b=np.array([[float(r[f'beta{i}_rad']) for i in [1,2,3]] for r in rr])
            zz=ekf.wrap(b[:,1:]-b[:,[0]])
            bearings.append(dict(trial=n,location=location,frames=len(rr),
                beta1_mean_rad=float(b[:,0].mean()),z2_mean_rad=float(zz[:,0].mean()),z3_mean_rad=float(zz[:,1].mean()),
                z2_sd_rad=float(zz[:,0].std(ddof=1)),z3_sd_rad=float(zz[:,1].std(ddof=1)),
                first_time_s=float(rr[0]['time_s']),last_time_s=float(rr[-1]['time_s'])))
            for tag in ['2','3']:
                hh=[r for r in history if r['location']==location and r['tag']==tag]
                groups.append(dict(trial=n,location=location,tag=tag,accepted=sum(r['accepted']=='True' for r in hh),
                    rejected=sum(r['accepted']=='False' for r in hh),
                    mean_d2=float(np.mean([float(r['d2']) for r in hh])),
                    mean_innovation_deg=float(np.degrees(np.mean([float(r['e_rad']) for r in hh])))))
        for a in ['D','s']:
            val=float(x[0 if a=='D' else 1]);sd=float(np.sqrt(P[0 if a=='D' else 1,0 if a=='D' else 1]))
            truth=START_GAP if a=='D' else START_GAP-END_GAPS[n-1]
            consistency.append(dict(trial=n,quantity=a,tape_reference_m=truth,estimate_m=val,std_m=sd,error_m=val-truth))
        full.append(dict(trial=n,metadata=meta,recomputed=answer))
    np.testing.assert_allclose(frozen,np.tile(frozen[0],(5,1)),atol=0,rtol=0)
    summary=[]
    for pair in ['12','13','23']:
        rr=[r for r in errors if r['pair']==pair];e=np.array([r['signed_error_m'] for r in rr])
        summary.append(dict(pair=pair,tape_distance_m=TRUTH[pair],mean_estimate_m=float(np.mean([r['estimate_m'] for r in rr])),
             mean_signed_error_m=float(e.mean()),mean_absolute_error_m=float(abs(e).mean()),
             min_signed_error_m=float(e.min()),max_signed_error_m=float(e.max()),error_span_m=float(np.ptp(e)),
             mean_percentage_error=float(100*e.mean()/TRUTH[pair]),
             trial_sample_sd_m=float(np.std([r['estimate_m'] for r in rr],ddof=1)),
             ci95_coverage_count=sum(r['tape_inside_ci95'] for r in rr),trials=5))
    bearing_rows=rows(INPUT/'calibration/calibrated_bearing01/frames.csv')
    b=np.array([[float(r[f'beta{i}_rad']) for i in [1,2,3]] for r in bearing_rows]);z=ekf.wrap(b[:,1:]-b[:,[0]])
    measured=max(float(z[:,0].std(ddof=1)),float(z[:,1].std(ddof=1)),np.sqrt(2)/K[0,0])
    np.testing.assert_allclose(measured,frozen[0][4],atol=1e-12,rtol=0)
    travel=rows(INPUT/'calibration/travel_cal01.csv')
    sigma_s=math.sqrt(np.mean([(float(r['tape_m'])-float(r['odom_m']))**2 for r in travel]))
    np.testing.assert_allclose(sigma_s,frozen[0][3],atol=1e-12,rtol=0)
    calibration_range=[]
    for folder in ['range01','range_video01']:
        rr=rows(INPUT/f'calibration/{folder}/raw_range.csv')
        e=np.array([float(r['raw_range_m'])-float(r['sensor_expected_m']) for r in rr])
        bias=float(e.mean());sr=float(np.max(np.abs(e-bias)))
        saved=json.loads((INPUT/f'calibration/{folder}/range_noise.json').read_text())
        np.testing.assert_allclose([bias,sr],[saved['range_bias_m'],saved['sigma_r_m']],atol=1e-12,rtol=0)
        calibration_range.append(dict(run=folder,samples=len(rr),range_bias_m=bias,sigma_r_m=sr,
                                      used_in_trials=folder=='range_video01'))
    write_csv('trial_table.csv',trials);write_csv('trial_errors.csv',errors);write_csv('summary.csv',summary)
    write_csv('bearing_bursts.csv',bearings);write_csv('gate_by_tag_and_stop.csv',groups)
    write_csv('range_calibration_comparison.csv',calibration_range);write_csv('tape_motion_checks.csv',consistency)
    (OUT/'tape_truth.json').write_text(json.dumps(dict(tag_pair_distances_m=TRUTH,source='User tape measurements supplied after all five trials',
        initial_camera_distance_m=START_GAP,final_camera_gaps_m=END_GAPS,reference_note='Gap reduction assumes the same plane and straight travel; no independent 2D trajectory available'),indent=2)+'\n')
    manifest={str(p.relative_to(INPUT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(INPUT.rglob('*'))
              if p.is_file() and '__pycache__' not in p.parts}
    (OUT/'input_sha256.json').write_text(json.dumps(manifest,indent=2)+'\n')
    audit=dict(trials=5,frames_per_trial=400,bearing_updates_per_trial=800,results_reproduced=True,
        state_absolute_tolerance_m=1e-10,covariance_absolute_tolerance_m2=1e-12,
        calibration_identical_across_trials=True,camera_npz_sha256=camera_hash,
        bearing_calibration_reproduced=True,range_calibrations_reproduced=True,travel_rms_reproduced=True,
        pairwise_truth_used_by_estimator=False,
        missing_upload_items=['camera.avi recordings (intentionally excluded)','GitHub Phase 5 repository URL','Course YouTube video URL'],
        empty_file_not_used='calibration/travel_noise_video01.json',
        source_note='Collector differs from generated version only in wording of its KeyboardInterrupt message',
        scalar_ci95_coverage=[r['ci95_coverage_count'] for r in summary],
        camera=dict(K=K.tolist(),dist=dist.reshape(-1).tolist(),image_size=image_size.tolist(),rms_px=rms))
    (OUT/'audit.json').write_text(json.dumps(audit,indent=2)+'\n')
    (OUT/'recomputed_full_results.json').write_text(json.dumps(full,indent=2)+'\n')
    print(json.dumps(audit,indent=2));print(json.dumps(summary,indent=2))
    return trials,errors,summary,groups,bearings,full


if __name__=='__main__':run()
