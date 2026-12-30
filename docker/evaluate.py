"""KITTI relative pose error (translation, %) of an odometry estimate, as in Table II.

The estimate is a KITTI pose file. The ground truth is a KITTI pose file (one pose per scan) or a
TUM file; a TUM file is matched to the scan stamps (--stamps), averaging poses with equal stamps.
The error is the mean over all sub-sequences of all lengths, starting at every --step-th scan.
"""
import argparse
import json
import re
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def load_kitti(path):
    rows = np.loadtxt(path).reshape(-1, 3, 4)
    poses = np.tile(np.eye(4), (len(rows), 1, 1))
    poses[:, :3] = rows
    return poses


def tum_poses(data):
    poses = np.tile(np.eye(4), (len(data), 1, 1))
    poses[:, :3, :3] = Rotation.from_quat(data[:, 4:8]).as_matrix()
    poses[:, :3, 3] = data[:, 1:4]
    return poses


def load_tum(path, stamps, max_gap):
    """Ground truth at the scan stamps, and the indices of the scans that have one."""
    data = np.loadtxt(path)
    times, index = np.unique(data[:, 0], return_inverse=True)
    if len(times) < len(data):
        merged = np.zeros((len(times), 8))
        merged[:, 0] = times
        signs = np.sign(np.sum(data[:, 4:8] * data[np.unique(index, return_index=True)[1]][index, 4:8], axis=1))
        data = data.copy()
        data[:, 4:8] *= signs[:, None]
        for col in range(1, 8):
            merged[:, col] = np.bincount(index, weights=data[:, col]) / np.bincount(index)
        data = merged
    right = np.clip(np.searchsorted(times, stamps), 1, len(times) - 1)
    nearest = np.minimum(np.abs(times[right] - stamps), np.abs(times[right - 1] - stamps))
    keep = np.flatnonzero(nearest <= max_gap)
    query = np.clip(stamps[keep], times[0], times[-1])
    poses = np.tile(np.eye(4), (len(keep), 1, 1))
    poses[:, :3, :3] = Slerp(times, Rotation.from_quat(data[:, 4:8]))(query).as_matrix()
    for axis in range(3):
        poses[:, axis, 3] = np.interp(query, times, data[:, 1 + axis])
    return poses, keep


def rpe(gt, est, lengths, step):
    travelled = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(gt[:, :3, 3], axis=0), axis=1))]
    errors, rotations, used = [], [], []
    for first in range(0, len(gt), step):
        for length in lengths:
            # first pose strictly beyond the length, as in the KITTI development kit
            last = np.searchsorted(travelled, travelled[first] + length, side="right")
            if last >= len(gt):
                continue
            delta_gt = np.linalg.inv(gt[first]) @ gt[last]
            delta_est = np.linalg.inv(est[first]) @ est[last]
            error = np.linalg.inv(delta_est) @ delta_gt
            errors.append(100 * np.linalg.norm(error[:3, 3]) / length)
            cosine = np.clip((np.trace(error[:3, :3]) - 1) / 2, -1, 1)
            rotations.append(np.degrees(np.arccos(cosine)) / length)
            used.append(length)
    if not errors:
        return None
    per_length = {str(l): float(np.mean([e for e, u in zip(errors, used) if u == l])) for l in sorted(set(used))}
    return {"rpe_percent": float(np.mean(errors)), "rot_deg_per_m": float(np.mean(rotations)),
            "pairs": len(errors), "per_length": per_length}


def ate(gt, est):
    """RMSE after a rigid alignment (Umeyama without scale)."""
    p, q = est[:, :3, 3], gt[:, :3, 3]
    u, _, vt = np.linalg.svd((q - q.mean(0)).T @ (p - p.mean(0)))
    sign = np.diag([1, 1, np.sign(np.linalg.det(u @ vt))])
    rot = u @ sign @ vt
    residual = (p - p.mean(0)) @ rot.T - (q - q.mean(0))
    return float(np.sqrt(np.mean(np.sum(residual ** 2, axis=1))))


def scan_times(log):
    text = Path(log).read_text(errors="replace")
    return np.array([float(v) for v in re.findall(r"Time for odometry estimation \[ms\]:\s+([\d.]+)", text)])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("name")
    parser.add_argument("estimate")
    parser.add_argument("ground_truth")
    parser.add_argument("--stamps")
    parser.add_argument("--offset", type=float, default=0.0, help="seconds added to the stamps of the scans")
    parser.add_argument("--by-line", action="store_true", help="first pose with first pose, stamps ignored")
    parser.add_argument("--short", action="store_true", help="10..80 m instead of 100..800 m")
    parser.add_argument("--step", type=int, default=10)
    parser.add_argument("--max-gap", type=float, default=0.02)
    parser.add_argument("--paper", type=float)
    parser.add_argument("--log", help="runner output with the time of every scan")
    parser.add_argument("--json", help="append the result to this file")
    args = parser.parse_args()

    est = load_kitti(args.estimate)
    scans = len(est)
    if args.by_line:
        gt = tum_poses(np.loadtxt(args.ground_truth))
        gt = gt[:len(est)]
        est = est[:len(gt)]
    elif args.stamps:
        stamps = np.loadtxt(args.stamps) + args.offset
        if len(stamps) != len(est):
            raise SystemExit(f"{len(est)} poses but {len(stamps)} stamps")
        # a shifted stamp lies between two poses, so allow half a scan period more
        gt, keep = load_tum(args.ground_truth, stamps, args.max_gap + (0.05 if args.offset else 0.0))
        est = est[keep]
    else:
        gt = load_kitti(args.ground_truth)
        if len(gt) != len(est):
            raise SystemExit(f"{len(est)} poses but {len(gt)} ground-truth poses")
    lengths = np.arange(1, 9) * (10 if args.short else 100)
    result = {"name": args.name, "scans": scans, "matched": len(gt),
              "path_m": float(np.linalg.norm(np.diff(gt[:, :3, 3], axis=0), axis=1).sum())}
    result.update(rpe(gt, est, lengths, args.step) or {"rpe_percent": float("nan")})
    every = rpe(gt, est, lengths, 1)
    result["rpe_percent_step1"] = every["rpe_percent"] if every else float("nan")
    result["ate_rmse_m"] = ate(gt, est)
    if args.log:
        times = scan_times(args.log)
        if len(times):
            result["ms_mean"], result["ms_median"] = float(times.mean()), float(np.median(times))
            result["ms_p95"] = float(np.percentile(times, 95))
    verdict = ""
    if args.paper:
        tolerance = max(0.10, 0.15 * args.paper)
        difference = result["rpe_percent"] - args.paper
        result["paper"] = args.paper
        result["pass"] = bool(difference <= tolerance)
        verdict = f" paper={args.paper:.2f} tol={tolerance:.3f} {'PASS' if result['pass'] else 'FAIL'}"
        if difference < -tolerance:
            verdict += " (better than the paper by more than the tolerance)"
    print(f"[eval] {args.name}: RPE={result['rpe_percent']:.3f} %{verdict}")
    print("[eval] " + json.dumps(result))
    if args.json:
        with open(args.json, "a", encoding="utf-8") as out:
            out.write(json.dumps(result) + "\n")


if __name__ == "__main__":
    main()
