#!/usr/bin/env python3
"""Compare full Hawkins RC2 TUM trajectories on common reference timestamps.

The CSV reports each trajectory's first and last timestamp relative to the
corresponding reference endpoint. Common interval bounds are seconds after
the reference start. Each run gets one rigid fit for its position errors.
Relative translation errors use each pair's starting IMU frame without a fit.
Relative rotation errors are shortest-arc angles in degrees for the same pairs.
Revisit pairs are chosen once from the shared reference, never from estimates.
"""

import argparse
import csv
from decimal import Decimal, InvalidOperation
import os
from pathlib import Path
import sys

import numpy as np


DEFAULT_REFERENCE = Path(os.environ.get("HAWKINS_REFERENCE") or
                         Path(__file__).resolve().parents[3] /
                         "SubT_MRS_Hawkins_Long_Corridor_RC" / "ground_truth_path.csv")
NS = 1_000_000_000
RPE_STEPS = {1: 5, 5: 25, 20: 99, 60: 297}  # 0.2017 s reference cadence
LAG = RPE_STEPS[20]


def read_poses(path, reference=False):
    if reference:
        with path.open() as f:
            if f.readline().strip() != "timestamp,p_w_b_x,p_w_b_y,p_w_b_z,q_w_b_x,q_w_b_y,q_w_b_z,q_w_b_w":
                raise ValueError(f"{path} has an unexpected reference header")
            rows = np.loadtxt(f, delimiter=",", dtype=str, ndmin=2)
    else:
        rows = np.loadtxt(path, dtype=str, ndmin=2)
    if rows.shape[1] != 8 or len(rows) < 2:
        raise ValueError(f"{path} must contain timestamp, xyz, quaternion xyzw")

    # Keep integer nanoseconds until taking differences at Unix epoch times.
    if reference:
        times = rows[:, 0].astype(np.int64)
    else:
        times = np.array([int(Decimal(s) * NS) for s in rows[:, 0]], dtype=np.int64)
    if times.min() <= 0 or (np.diff(times) <= 0).any():
        raise ValueError(f"{path} requires positive strictly increasing times")
    if reference:
        if len(times) != 1385 or np.any(np.abs(np.diff(times) - 201_700_000) > 1_000_000):
            raise ValueError(f"{path} is missing the full 1385-sample RC2 reference cadence")
    elif np.diff(times).max() > NS // 5:
        raise ValueError(f"{path} has a pose gap over 0.2 s")

    values = rows[:, 1:].astype(float)
    if not np.isfinite(values).all():
        raise ValueError(f"{path} has a non-finite pose")
    quat = values[:, 3:]
    lengths = np.linalg.norm(quat, axis=1, keepdims=True)
    if np.any(abs(lengths - 1) > 0.01):
        raise ValueError(f"{path} has an invalid quaternion")
    return times, values[:, :3], quat / lengths


def interpolate(poses, query):
    times, xyz, quat = poses
    right = np.searchsorted(times, query).clip(1, len(times) - 1)
    left = right - 1
    u = ((query - times[left]) / (times[right] - times[left]))[:, None]
    points = xyz[left] + u * (xyz[right] - xyz[left])

    # Shortest-arc SLERP. sinc handles coincident attitudes without a branch.
    a, b = quat[left], quat[right]
    cosine = (a * b).sum(axis=1, keepdims=True)
    b = np.where(cosine < 0, -b, b)
    angle = np.arccos(np.minimum(abs(cosine), 1.)) / np.pi
    q = (1 - u) * np.sinc((1 - u) * angle) * a + u * np.sinc(u * angle) * b
    return points, q / np.linalg.norm(q, axis=1, keepdims=True)


def rigid_errors(estimate, target):
    # Row-vector Kabsch fit with translation eliminated by centering.
    x = estimate - estimate.mean(axis=0)
    y = target - target.mean(axis=0)
    left, _, right = np.linalg.svd(x.T @ y)
    if np.linalg.det(left @ right) < 0:
        left[:, -1] *= -1
    return np.linalg.norm(x @ left @ right - y, axis=1)


def body_chords(points, quat, pairs=(slice(None, -LAG), slice(LAG, None))):
    # Translation of T_i^-1 T_j. The norm of the difference between the
    # estimated and reference chords equals the translation norm of the RPE.
    i, j = pairs
    delta = points[j] - points[i]
    v, w = quat[i, :3], quat[i, 3:]
    cross = 2 * np.cross(v, delta)
    return delta - w * cross + np.cross(v, cross)


def revisit_pairs(times_ns, points):
    """Mutual nearest reference positions within 1 m, at least 30 s apart."""
    points = np.asarray(points, dtype=float)
    nearest = np.full(len(points), -1, dtype=np.intp)
    for i, point in enumerate(points):
        delta = points - point
        d2 = np.einsum("ij,ij->i", delta, delta)
        d2[np.abs(times_ns - times_ns[i]) < 30 * NS] = np.inf
        j = np.argmin(d2)  # Earlier timestamp wins exact ties.
        if d2[j] <= 1.:
            nearest[i] = j
    # Count only the earlier endpoint of each reciprocal match.
    i = np.flatnonzero(nearest > np.arange(len(points)))
    i = i[nearest[nearest[i]] == i]
    return i, nearest[i]


def rms(values):
    return np.sqrt(np.mean(values * values))


def relative_quaternions(a, b):
    """Hamilton product conjugate(a) * b for rows of unit xyzw quaternions."""
    v = a[:, 3:] * b[:, :3] - b[:, 3:] * a[:, :3] - np.cross(a[:, :3], b[:, :3])
    w = (a * b).sum(axis=1)
    return np.column_stack((v, w))


def rotation_rmse_deg(reference, estimate, pairs):
    i, j = pairs
    expected = relative_quaternions(reference[i], reference[j])
    if not len(expected):
        return None
    actual = relative_quaternions(estimate[i], estimate[j])
    error = relative_quaternions(expected, actual)
    # abs(w) selects the shorter arc. atan2 retains precision near identity.
    half = np.arctan2(np.linalg.norm(error[:, :3], axis=1), np.abs(error[:, 3]))
    return rms(np.degrees(2. * half))


def compare(reference, trajectories):
    stamps, xyz, quat = reference
    for path, (times, _, _) in trajectories:
        # Allow stationary startup and four map-building scans. Require the
        # return traversal to reach the final reference timestamp.
        if times[0] > stamps[0] + 5 * NS or times[-1] < stamps[-1]:
            raise ValueError(f"{path} does not cover the run from 5 s through the end")
    start = max(poses[0][0] for _, poses in trajectories)
    stop = min(poses[0][-1] for _, poses in trajectories)
    keep = (stamps >= start) & (stamps <= stop)
    query = stamps[keep]
    elapsed = (query - stamps[0]) / NS
    if np.any(abs(elapsed[LAG:] - elapsed[:-LAG] - 20) > 0.05):
        raise ValueError("Unexpected duration of 99-step reference windows")
    points, rotations = xyz[keep], quat[keep]
    pairs = {f"rpe_{seconds}s": (slice(None, -lag), slice(lag, None))
             for seconds, lag in RPE_STEPS.items()}
    pairs["revisit_rpe"] = revisit_pairs(query, points)
    targets = {name: body_chords(points, rotations, indices) for name, indices in pairs.items()}
    target = targets["rpe_20s"]
    distance = np.linalg.norm(target, axis=1)

    for path, poses in trajectories:
        times = poses[0]
        measured, attitude = interpolate(poses, query)
        errors = rigid_errors(measured, points)
        metrics = dict(tum=str(path), poses=len(times), matched=len(query),
                       first_offset_s=(times[0] - stamps[0]) / NS,
                       last_offset_s=(times[-1] - stamps[-1]) / NS,
                       max_gap_s=np.diff(times).max() / NS,
                       common_start_s=elapsed[0], common_end_s=elapsed[-1],
                       ate_rmse_m=rms(errors), ate_p95_m=np.percentile(errors, 95),
                       ate_max_m=errors.max())
        # Project in the starting IMU frame. Rotating both vectors back to
        # the reference world frame leaves this dot product unchanged.
        residuals = {name: body_chords(measured, attitude, indices) - targets[name]
                     for name, indices in pairs.items()}
        residual = residuals["rpe_20s"]
        for begin, end in [(95, 125), (150, 185)]:
            mask = (elapsed[:-LAG] >= begin) & (elapsed[LAG:] <= end) & (distance >= 5)
            if not mask.any():
                raise ValueError(f"No 5 m reference chords in {begin} to {end} s")
            along = (residual[mask] * target[mask]).sum(axis=1) / distance[mask]
            metrics[f"axis_{begin}_{end}_rmse_m"] = rms(along)
        for name, delta in residuals.items():
            metrics[f"{name}_rmse_m"] = rms(np.linalg.norm(delta, axis=1)) if len(delta) else None
        metrics["revisit_pairs"] = len(residuals["revisit_rpe"])
        for name, indices in pairs.items():
            metrics[f"{name}_rot_rmse_deg"] = rotation_rmse_deg(rotations, attitude, indices)
        yield metrics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trajectory", nargs="+", type=Path, help="TUM IMU poses in seconds")
    parser.add_argument("--reference", type=Path, default=DEFAULT_REFERENCE,
                        help="Hawkins RC2 ground_truth_path.csv with times in ns (default from HAWKINS_REFERENCE)")
    args = parser.parse_args()
    try:
        with np.errstate(over="raise", invalid="raise", divide="raise"):
            reference = read_poses(args.reference, reference=True)
            trajectories = [(p, read_poses(p)) for p in args.trajectory]
            rows = list(compare(reference, trajectories))
    except (OSError, ValueError, InvalidOperation, ArithmeticError, np.linalg.LinAlgError) as e:
        parser.error(str(e))
    writer = csv.DictWriter(sys.stdout, fieldnames=rows[0].keys())
    writer.writeheader()
    writer.writerows(rows)


if __name__ == "__main__":
    main()
