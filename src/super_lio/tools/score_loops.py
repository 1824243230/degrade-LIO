#!/usr/bin/env python3
"""Score accepted history-from-current IMU measurements offline, without fitting a trajectory.

All counts except attempts, accepted and uncovered refer to fully covered
measurements. The false-loop criterion is a translation error over 1 m OR
a rotation error over 10 degrees, independent of the 3 m proximity statistic.
"""

import argparse
from collections import Counter
import csv
from decimal import Decimal, InvalidOperation
import json
from pathlib import Path

import numpy as np

from score_hawkins import NS, interpolate, read_poses, rms


POSE_FIELDS = ("tx", "ty", "tz", "qx", "qy", "qz", "qw")
REQUIRED = {"history_stamp", "current_stamp", "reason", *POSE_FIELDS}


def read_attempts(path):
    reasons = Counter()
    accepted = []
    with path.open(newline="") as source:
        rows = csv.DictReader(source)
        if not REQUIRED.issubset(rows.fieldnames or []):
            raise ValueError(f"{path} requires {sorted(REQUIRED)}")
        for row in rows:
            if not row["reason"]:
                raise ValueError(f"{path}:{rows.line_num} missing reason")
            reasons[row["reason"]] += 1
            if row["reason"] != "accepted":
                continue
            times = tuple(int(Decimal(row[field]) * NS)
                          for field in ("history_stamp", "current_stamp"))
            pose = np.array([float(row[field]) for field in POSE_FIELDS])
            norm = np.linalg.norm(pose[3:])
            if (times[0] >= times[1] or not np.isfinite(pose).all() or abs(norm - 1.) > .01):
                raise ValueError(f"{path}:{rows.line_num} invalid accepted pose or timestamp order")
            pose[3:] /= norm
            accepted.append((times, pose))
    return reasons, accepted


def enu(points):
    """Rotate ECEF displacements to the local tangent frame at the first WGS84 fix."""
    x, y, z = points[0]
    a, b = 6378137., 6356752.314245
    p = np.hypot(x, y)
    theta = np.arctan2(z * a, p * b)
    lat = np.arctan2(z + (a*a / (b*b) - 1.) * b * np.sin(theta)**3,
                     p - (1. - b*b / (a*a)) * a * np.cos(theta)**3)
    lon = np.arctan2(y, x)
    sl, cl = np.sin(lon), np.cos(lon)
    sp, cp = np.sin(lat), np.cos(lat)
    basis = np.array([[-sl, cl, 0.], [-sp*cl, -sp*sl, cp], [cp*cl, cp*sl, sp]])
    return (points - points[0]) @ basis.T


def gate_reference(reference, calibration):
    import yaml
    rig = yaml.safe_load(calibration.read_text())

    def mounting(name):
        matrix = np.asarray(rig[name]["T_L_S"], dtype=float)
        if (matrix.shape != (4, 4) or not np.isfinite(matrix).all()
                or not np.allclose(matrix[-1], [0, 0, 0, 1])
                or not np.allclose(matrix[:3, :3].T @ matrix[:3, :3], np.eye(3), atol=1.e-5)
                or np.linalg.det(matrix[:3, :3]) < 0.):
            raise ValueError(f"Invalid {name} mounting transform in {calibration}")
        return matrix

    # X = Xsens reference, H = Handsfree. Interpolate at X, then compose
    # T_W_H = T_W_X T_X_H, so the lever arm rotates with each attitude.
    x_from_h = np.linalg.solve(mounting("ground_truth"), mounting("imu"))
    times, points, quat = reference
    is_ecef = rig["ground_truth"].get("positions") == "ECEF"
    if is_ecef:
        points = enu(points)  # gate_01 attitude is assumed local ENU.
    return (times, points, quat), x_from_h, is_ecef


def rotation(q):
    """Unit xyzw quaternion rows to rotation matrices."""
    x, y, z, w = q.T
    zeros = np.zeros(len(q))
    skew = np.stack([zeros, -z, y, z, zeros, -x, -y, x, zeros], axis=1).reshape(-1, 3, 3)
    return np.eye(3) + 2. * (w[:, None, None] * skew + skew @ skew)


def score(reference_path, attempts_path, gate_calibration=None):
    reference = read_poses(reference_path, reference=reference_path.suffix.lower() == ".csv")
    extrinsic, is_ecef = np.eye(4), False
    if gate_calibration:
        reference, extrinsic, is_ecef = gate_reference(reference, gate_calibration)
    reasons, accepted = read_attempts(attempts_path)
    times = reference[0]
    valid = [(pair, pose) for pair, pose in accepted
             if times[0] <= pair[0] and pair[1] <= times[-1]]
    coverage = ("no_accepted" if not accepted else "none" if not valid else
                "full" if len(valid) == len(accepted) else "partial")
    result = dict(attempts=sum(reasons.values()), reasons=dict(reasons), accepted=len(accepted),
                  scored=len(valid), uncovered=len(accepted) - len(valid), coverage=coverage,
                  gate_calibration=bool(gate_calibration), ecef_to_enu=is_ecef,
                  within_3m=None, false_loops=None, translation_over_1m=None,
                  rotation_over_10deg=None)
    for prefix, unit in (("translation", "m"), ("rotation", "deg")):
        for metric in ("rmse", "median", "max"):
            result[f"{prefix}_{metric}_{unit}"] = None
    if not valid:
        return result

    # Do not extrapolate reference poses beyond their coverage.
    pairs, transforms = zip(*valid)
    measured = np.asarray(transforms)
    p, q = interpolate(reference, np.asarray(pairs, dtype=np.int64).ravel())
    r = rotation(q)
    p += r @ extrinsic[:3, 3]
    r = r @ extrinsic[:3, :3]
    history_inv = r[0::2].transpose(0, 2, 1)
    chord = p[1::2] - p[0::2]
    expected_t = (history_inv @ chord[:, :, None])[:, :, 0]
    expected_r = history_inv @ r[1::2]
    diff = expected_r.transpose(0, 2, 1) @ rotation(measured[:, 3:])
    # atan2 of the skew and trace terms is stable near both zero and pi.
    skew = diff - diff.transpose(0, 2, 1)
    sine2 = np.linalg.norm(skew[:, [2, 0, 1], [1, 2, 0]], axis=1)
    angle = np.degrees(np.arctan2(sine2, diff.trace(axis1=1, axis2=2) - 1.))
    distance = np.linalg.norm(expected_t - measured[:, :3], axis=1)

    # The 3 m test reports center proximity only. A wide-baseline match can
    # still have an accurate measured transform.
    result["within_3m"] = int(np.count_nonzero(np.linalg.norm(chord, axis=1) <= 3.))
    result["translation_over_1m"] = int(np.count_nonzero(distance > 1.))
    result["rotation_over_10deg"] = int(np.count_nonzero(angle > 10.))
    result["false_loops"] = int(np.count_nonzero((distance > 1.) | (angle > 10.)))
    for prefix, unit, values in (("translation", "m", distance), ("rotation", "deg", angle)):
        for metric, operation in (("rmse", rms), ("median", np.median), ("max", np.max)):
            result[f"{prefix}_{metric}_{unit}"] = float(operation(values))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference", type=Path, required=True, help="Hawkins CSV or TUM poses")
    parser.add_argument("--attempts", type=Path, required=True, help="Loop measurement CSV")
    parser.add_argument("--gate-calibration", type=Path,
                        help="M2DGR calibration.yaml for Xsens reference to Handsfree IMU")
    args = parser.parse_args()
    try:
        result = score(args.reference, args.attempts, args.gate_calibration)
        print(json.dumps(result, indent=2, allow_nan=False))
    except (OSError, ValueError, TypeError, KeyError, InvalidOperation, OverflowError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
