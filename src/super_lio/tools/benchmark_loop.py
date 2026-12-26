#!/usr/bin/env python3
"""Run isolated SC-PGO variants. Reference data are opened only after all estimates are saved."""
import argparse
import csv
import json
import os
from pathlib import Path
import subprocess

import numpy as np
import yaml

from inject_loop_drift import inject
import score_hawkins as hawkins
import score_loops as loops


PACKAGE = Path(__file__).resolve().parents[1]
REPLAY = PACKAGE.parents[1] / 'devel/lib/super_lio/pgo_replay'


def gate_score(reference, trajectories, calibration):
    """Match the Xsens origin to the closest gate_01 sample at most 10 ms away."""
    rig = yaml.safe_load(calibration.read_text())
    h_from_x = np.linalg.solve(rig['imu']['T_L_S'], rig['ground_truth']['T_L_S'])
    times, gt, _ = reference
    for path, (t, p, q) in trajectories:
        right = np.clip(np.searchsorted(times, t), 1, len(times)-1)
        j = right - (t - times[right-1] <= times[right] - t)
        if np.max(np.abs(t - times[j])) > 10_000_000:
            raise ValueError('Gate timestamps differ by more than 10 ms')
        errors = hawkins.rigid_errors(p + loops.rotation(q) @ h_from_x[:3, 3], gt[j])
        yield dict(tum=str(path), poses=len(t), matched=len(t), ate_rmse_m=hawkins.rms(errors),
                   ate_p95_m=np.percentile(errors, 95.), ate_max_m=errors.max())


def score(folder, reference, calibration):
    truth = hawkins.read_poses(reference, reference=calibration is None)
    paths = [folder / name for name in ('lio.tum', 'online.tum', 'optimized.tum')]
    trajectories = [(path, hawkins.read_poses(path)) for path in paths]
    if not all(np.array_equal(t[0], trajectories[0][1][0]) for _, t in trajectories):
        raise ValueError('Pose timestamps differ between variants')
    rows = list(gate_score(truth, trajectories, calibration) if calibration else
                hawkins.compare(truth, trajectories))
    with (folder / 'scores.csv').open('w', newline='') as out:
        writer = csv.DictWriter(out, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    report = loops.score(reference, folder / 'attempts.csv', calibration)
    (folder / 'loops.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print(folder, 'ATE (LIO/online/optimized)', *[round(r['ate_rmse_m'], 6) for r in rows],
          'loops', report['accepted'], 'outside threshold', report['false_loops'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('frames', type=Path)
    parser.add_argument('reference', type=Path)
    parser.add_argument('output', type=Path, help='new directory')
    parser.add_argument('--config', type=Path, default=PACKAGE / 'config/loop.yaml')
    parser.add_argument('--gate-calibration', type=Path, help='calibration.yaml for M2DGR gate_01')
    parser.add_argument('--fixed', action='store_true', help='also run without directional attenuation')
    parser.add_argument('--drift', action='store_true', help='also add 0.005 m/s synthetic x drift')
    args = parser.parse_args()
    args.output.mkdir(parents=True)
    jobs = [('adaptive', args.frames, args.config)]
    if args.fixed:
        fixed = yaml.safe_load(args.config.read_text())
        fixed['registration']['adaptive'] = False
        config = args.output / 'fixed.yaml'
        config.write_text(yaml.safe_dump(fixed))
        jobs.append(('fixed', args.frames, config))
    if args.drift:
        cache = args.output / 'injected.lioframes'
        inject(args.frames, cache, .005)
        jobs.append(('drift', cache, args.config))
        if args.fixed:
            jobs.append(('drift_fixed', cache, config))
    for name, cache, config in jobs:
        subprocess.run([str(REPLAY), str(cache), str(config), str(args.output / name)],
                       env=dict(os.environ, OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1'), check=True)
    for name, _, _ in jobs:
        score(args.output / name, args.reference, args.gate_calibration)


if __name__ == '__main__':
    main()
