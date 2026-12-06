"""Phase 5 scalar EKF. Units: metres and radians. No robot SDK needed."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np


def wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))


def model(x, tag, location):
    if tag not in (2, 3) or location not in ("start", "halfway"):
        raise ValueError("Expected tag 2/3 and location start/halfway")
    halfway = int(location == "halfway")
    a = x[0] - halfway * x[1]
    if a <= 0:
        raise ValueError("Nonpositive tag-line depth: inspect range, odometry and units")
    y = x[tag]
    q = a*a + y*y
    H = np.zeros(4)
    H[0] = -y/q
    H[1] = halfway*y/q
    H[tag] = a/q
    return float(np.arctan2(y, a)), H


def scalar_update(x, P, z, tag, location, R, gate=3.84):
    """K11-K24, with no Q or motion. Returns fresh arrays and diagnostics.

    Range and odometry appear ONLY in the prior, never as repeated updates.
    """
    if not np.isfinite(z) or not np.isfinite(R) or R <= 0:
        raise ValueError("Finite bearing and positive relative-bearing variance required")
    xbar, Pbar = np.array(x, dtype=float, copy=True), np.array(P, dtype=float, copy=True)
    h, H = model(xbar, tag, location)
    e = float(wrap(z-h))
    g = Pbar @ H
    S = float(H @ g + R)
    if S <= 0:
        raise ArithmeticError("Innovation variance must be positive")
    d2 = e*e/S
    accepted = d2 <= gate
    K = g/S
    if accepted:
        xnew = xbar + K*e
        Pnew = Pbar - np.outer(g, g)/S
        Pnew = (Pnew + Pnew.T)/2  # Round-off only; same K23 equation.
        if xnew[1] <= 0 or xnew[0] <= xnew[1]:
            raise ValueError("Unphysical state after correction; do not clip it silently")
        if np.any(np.diag(Pnew) > np.diag(Pbar) + 1e-12):
            raise ArithmeticError("A covariance diagonal increased")
        if not np.allclose(Pnew, Pnew.T, atol=1e-12, rtol=0):
            raise ArithmeticError("Covariance lost symmetry")
        if np.linalg.eigvalsh(Pnew).min() < -1e-10:
            raise ArithmeticError("Covariance is not positive semidefinite")
    else:
        xnew, Pnew = xbar, Pbar
    return xnew, Pnew, dict(h=h, e=e, S=S, d2=d2, accepted=bool(accepted),
                            H=H.tolist(), g=g.tolist(), K=K.tolist())


def initialise(Dr, so, sigma_r, sigma_s, half_z2, half_z3):
    values = np.array([Dr, so, sigma_r, sigma_s, half_z2, half_z3])
    if not np.all(np.isfinite(values)) or not (Dr > so > 0 and sigma_r > 0 and sigma_s > 0):
        raise ValueError("Require finite inputs, Dr > so > 0, and positive uncertainties")
    x = np.array([Dr, so, (Dr-so)*np.tan(half_z2), (Dr-so)*np.tan(half_z3)])
    P = np.diag([sigma_r**2, sigma_s**2, .300**2, .300**2])
    return x, P


def result(x, P, Dr, so, diagnostics):
    v23 = P[2, 2] + P[3, 3] - 2*P[2, 3]
    if v23 < -1e-12:
        raise ArithmeticError("Negative pair-distance variance")
    accepted = [d['d2'] for d in diagnostics if d['accepted']]
    return dict(state_order=["D", "s", "y2", "y3"], state_m=x.tolist(),
                covariance_m2=P.tolist(), std_m=np.sqrt(np.maximum(np.diag(P), 0)).tolist(),
                positions_m={"1": [float(x[0]), 0.], "2": [float(x[0]), float(x[2])],
                             "3": [float(x[0]), float(x[3])]},
                distances_m={"12": float(abs(x[2])), "13": float(abs(x[3])),
                             "23": float(abs(x[2]-x[3]))},
                distance_std_m={"12": float(np.sqrt(P[2, 2])), "13": float(np.sqrt(P[3, 3])),
                                 "23": float(np.sqrt(max(v23, 0)))},
                D_minus_Dr_m=float(x[0]-Dr), s_minus_so_m=float(x[1]-so),
                accepted=len(accepted), rejected=len(diagnostics)-len(accepted),
                mean_accepted_d2=float(np.mean(accepted)) if accepted else None,
                mean_all_d2=float(np.mean([d['d2'] for d in diagnostics])) if diagnostics else None)


def read_frames(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    readings, half = [], None
    for row in rows:
        location = row['location']
        b = [float(row[f'beta{i}_rad']) for i in (1, 2, 3)]
        if not np.all(np.isfinite(b)):
            raise ValueError("Missing/nonfinite bearing")
        z2, z3 = float(wrap(b[1]-b[0])), float(wrap(b[2]-b[0]))
        if location == 'halfway' and half is None:
            half = (z2, z3)
        readings.extend([(z2, 2, location), (z3, 3, location)])
    if half is None or not any(r[2] == 'start' for r in readings):
        raise ValueError("Both observation stops are required")
    return readings, half


def plot_map(x, P, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Ellipse
    fig, ax = plt.subplots(figsize=(8, 5))
    ax.plot([0, x[1]], [0, 0], 'k.--', label='Camera path')
    ax.axvline(x[0], color='0.75', linestyle=':')
    for tag, yi in [(1, 0), (2, x[2]), (3, x[3])]:
        C = np.array([[P[0, 0], 0], [0, 0]]) if tag == 1 else P[np.ix_([0, tag], [0, tag])]
        vals, vecs = np.linalg.eigh(C)
        vals = np.maximum(vals, 0)
        angle = np.degrees(np.arctan2(vecs[1, 1], vecs[0, 1]))
        ax.scatter(x[0], yi, s=35)
        ax.annotate(f'Tag {tag}', (x[0], yi), xytext=(8, 8), textcoords='offset points')
        if vals[0] <= 1e-16:
            v = 2.448*np.sqrt(vals[1])*vecs[:, 1]
            ax.plot([x[0]-v[0], x[0]+v[0]], [yi-v[1], yi+v[1]], linewidth=2)
        else:
            ax.add_patch(Ellipse((x[0], yi), 2*2.448*np.sqrt(vals[1]),
                                2*2.448*np.sqrt(vals[0]), angle=angle, fill=False))
    ax.set(xlabel='x forward from starting camera (m)', ylabel='y left (m)',
           title='Estimated map and 95% joint uncertainty contours')
    ax.axis('equal'); ax.grid(alpha=.25); ax.legend(loc='upper left')
    fig.tight_layout(); fig.savefig(path, dpi=180); plt.close(fig)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('metadata'); p.add_argument('frames'); p.add_argument('--out', required=True)
    a = p.parse_args()
    meta = json.loads(Path(a.metadata).read_text())
    if meta.get('complete') is False:
        raise ValueError('Collector marked this trial incomplete; repeat it')
    readings, half = read_frames(a.frames)
    Dr = meta['range_raw_m'] - meta.get('range_bias_m', 0.) + meta['sensor_ahead_camera_m']
    so = meta['odom_travel_m']
    sigma_rel = max(meta['sigma_rel_rad'], np.sqrt(2)/meta.get('alpha_px', 905.))
    x, P = initialise(Dr, so, meta['sigma_r_m'], meta['sigma_s_m'], *half)
    history, diagnostics = [], []
    for n, (z, tag, location) in enumerate(readings):
        x, P, d = scalar_update(x, P, z, tag, location, sigma_rel**2)
        diagnostics.append(d)
        history.append(dict(n=n, tag=tag, location=location, z_rad=z, e_rad=d['e'],
                            S_rad2=d['S'], d2=d['d2'], accepted=d['accepted'],
                            **dict(zip(['D_m','s_m','y2_m','y3_m'], x)),
                            **dict(zip(['sigma_D_m','sigma_s_m','sigma_y2_m','sigma_y3_m'],
                                       np.sqrt(np.maximum(np.diag(P), 0))))))
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    answer = result(x, P, Dr, so, diagnostics)
    answer.update(Dr_m=Dr, so_m=so, sigma_rel_used_rad=float(sigma_rel),
                  data_label=meta.get('data_label', 'user measurements'))
    (out/'results.json').write_text(json.dumps(answer, indent=2)+'\n')
    with (out/'history.csv').open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(history[0])); w.writeheader(); w.writerows(history)
    plot_map(x, P, out/'map.png')
    print(json.dumps(answer, indent=2))


if __name__ == '__main__':
    main()
