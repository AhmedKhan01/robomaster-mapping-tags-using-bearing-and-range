"""Separate calibration only. Never use scored tag-to-tag tape distances here."""
import argparse
import csv
import json
import numpy as np
from phase5 import wrap


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('kind', choices=['bearing','range','travel']); p.add_argument('csv')
    p.add_argument('--alpha', type=float, default=905.)
    p.add_argument('--bias', type=float, default=0., help='Predetermined constant range bias to remove, metres')
    a = p.parse_args()
    with open(a.csv, newline='') as f:
        rows = list(csv.DictReader(f))
    if a.kind == 'bearing':
        if len(rows) < 200: p.error('At least 200 simultaneous three-tag detections required')
        b = np.array([[float(r[f'beta{i}_rad']) for i in [1,2,3]] for r in rows])
        z = wrap(b[:,1:] - b[:,[0]])
        sd = np.std(z, axis=0, ddof=1)
        ans = dict(sigma_rel_tag2_rad=float(sd[0]), sigma_rel_tag3_rad=float(sd[1]),
                   sigma_rel_rad=float(max(*sd, np.sqrt(2)/a.alpha)), frames=len(rows))
    elif a.kind == 'travel':
        if len(rows) < 3: p.error('At least three separate drives required')
        e = np.array([float(r['tape_m'])-float(r['odom_m']) for r in rows])
        ans = dict(sigma_s_m=float(np.sqrt(np.mean(e*e))), signed_errors_m=e.tolist())
        if ans['sigma_s_m'] <= 0: p.error('Zero RMS is not credible: include tape resolution/collect more data')
    else:
        distances = sorted(set(float(r['tape_m']) for r in rows))
        if len(distances) < 3: p.error('Need at least three board distances, 50 readings each')
        groups = []
        residuals = []
        for d in distances:
            measured = np.array([float(r['range_m']) for r in rows if float(r['tape_m']) == d])
            if len(measured) < 50: p.error('Need at least 50 samples per board distance')
            residuals.extend(measured-d-a.bias)
            groups.append(dict(tape_m=d, mean_m=float(measured.mean()), bias_m=float(measured.mean()-d),
                               flicker_std_m=float(measured.std(ddof=1))))
        # N6 asks for the largest residual error, used conservatively as sigma_r.
        ans = dict(groups=groups, correction_bias_m=a.bias,
                   sigma_r_m=float(np.max(np.abs(residuals))),
                   note='N6 conservative maximum residual; validate bias correction on separate data')
    print(json.dumps(ans, indent=2))


if __name__ == '__main__':
    main()
