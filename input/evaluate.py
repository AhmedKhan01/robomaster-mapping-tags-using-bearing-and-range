"""Score completed trials AFTER estimation. Tape truth is never read by phase5.py."""
import argparse
import csv
import json
from pathlib import Path
import numpy as np


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('truth'); p.add_argument('results', nargs='+')
    p.add_argument('--out', default='evaluation')
    a = p.parse_args()
    if len(a.results) < 5:
        p.error('At least five independently collected trials are required')
    with open(a.truth, newline='') as f:
        truth = {r['pair']: float(r['tape_distance_m']) for r in csv.DictReader(f)}
    if set(truth) != {'12','13','23'} or any(not np.isfinite(v) or v <= 0 for v in truth.values()):
        p.error('Supply positive tape distances for 12, 13 and 23')
    records = []
    for trial, path in enumerate(a.results, 1):
        r = json.loads(Path(path).read_text())
        if 'EXAMPLE' in r.get('data_label', '').upper() or 'SYNTHETIC' in r.get('data_label','').upper():
            p.error('Worked examples/synthetic data must not be scored as robot trials')
        for pair, measured in truth.items():
            estimated = r['distances_m'][pair]
            records.append(dict(trial=trial, pair=pair, estimate_m=estimated, tape_m=measured,
                                signed_error_m=estimated-measured, absolute_error_m=abs(estimated-measured)))
    summary = []
    for pair in ['12','13','23']:
        e = np.array([r['signed_error_m'] for r in records if r['pair'] == pair])
        summary.append(dict(pair=pair, mean_signed_error_m=float(e.mean()),
                            mean_absolute_error_m=float(abs(e).mean()), min_signed_error_m=float(e.min()),
                            max_signed_error_m=float(e.max()), signed_error_span_m=float(np.ptp(e))))
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    for name, rows in [('trial_errors.csv', records), ('summary.csv', summary)]:
        with (out/name).open('w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
