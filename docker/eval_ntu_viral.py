"""Trajectory error on an NTU VIRAL flight against the Leica tracker.

usage: eval_ntu_viral.py DATASET GROUND_TRUTH RESULT [RESULT ...]
A RESULT is a coVoxSLAM output folder (submap corrections are applied to the odometry of the scans
in each submap) or a TUM file with nanosecond stamps and LiDAR poses. The Leica follows a prism,
so its lever arm is applied; the alignment is rigid (Umeyama), without scale.
"""
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

BODY_PRISM = np.array([-0.293656, -0.012288, -0.273095])
BODY_LIDAR = np.array([-0.05, 0.0, 0.055])
FLIP = np.array([1.0, -1.0, -1.0])      # LiDAR frame of the converter is the body turned around x
LEVER = FLIP * (BODY_PRISM - BODY_LIDAR)


def correct(rows, folder):
    """Move every scan with the correction of the submap it was fused into."""
    rows = rows.copy()
    for record in (json.loads(line) for line in open(folder / "poses.jsonl")):
        inside = (rows[:, 0] >= record["start_stamp_ns"]) & (rows[:, 0] <= record["end_stamp_ns"])
        a, b = record["initial"], record["optimized"]
        turn = Rotation.from_euler("z", b["yaw"] - a["yaw"])
        shift = [np.array([p["x"], p["y"], p["z"]]) for p in (a, b)]
        rows[inside, 1:4] = turn.apply(rows[inside, 1:4] - shift[0]) + shift[1]
        rows[inside, 4:8] = (turn * Rotation.from_quat(rows[inside, 4:8])).as_quat()
    return rows


def ate(rows, truth_t, truth_p):
    prism = rows[:, 1:4] + Rotation.from_quat(rows[:, 4:8]).apply(LEVER)
    after = np.clip(np.searchsorted(rows[:, 0], truth_t), 1, len(rows) - 1)
    gap = rows[after, 0] - rows[after - 1, 0]
    keep = (truth_t >= rows[0, 0]) & (truth_t <= rows[-1, 0]) & (gap < 4e8)
    estimate = np.stack([np.interp(truth_t[keep], rows[:, 0], prism[:, k]) for k in range(3)], -1)
    target = truth_p[keep]
    a, b = estimate - estimate.mean(0), target - target.mean(0)
    u, _, vt = np.linalg.svd(a.T @ b)
    d = np.diag([1, 1, np.sign(np.linalg.det(vt.T @ u.T))])
    error = np.linalg.norm(a @ (vt.T @ d @ u.T).T - b, axis=1)
    return np.sqrt((error ** 2).mean()), int(keep.sum())


def main():
    data = Path(sys.argv[1])
    origin = int((data / "origin.txt").read_text())
    if sys.argv[2].endswith(".csv"):
        truth = np.loadtxt(sys.argv[2], delimiter=",", skiprows=1)
        truth_t, truth_p = truth[:, 2] - origin, truth[:, 3:6]
    else:
        truth = np.loadtxt(sys.argv[2])
        truth_t, truth_p = truth[:, 0] * 1e9 - origin, truth[:, 1:4]
    odometry = np.loadtxt(data / "frames.txt")[:, 1:]
    lio = np.array([[r["stamp_ns"], *r["translation_m"], *r["quaternion_xyzw"]]
                    for r in map(json.loads, open(data / "ground_truth.jsonl"))])
    results = {"LiDAR-inertial poses, no drift": lio, "odometry with drift": odometry}
    for name in sys.argv[3:]:
        path = Path(name)
        results[path.name if path.is_dir() else path.parent.name] = (
            correct(odometry, path) if path.is_dir() else np.loadtxt(path))
    for name, rows in results.items():
        error, count = ate(rows, truth_t, truth_p)
        print(f"[ate] {data.name} {name}: ATE RMSE {error:.3f} m ({count} Leica points, {len(rows)} poses)")


if __name__ == "__main__":
    main()
