"""Check a coVoxSLAM result on the synthetic hall against exact geometry and the true path.

usage: check_scene.py DATASET OUTPUT ; exit code 0 if checks A1, A3 and A4 hold.
"""
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

import covox_dataset as cd
from make_scene import signed_distance

EDGE = 8
OBSERVED, NEAR_SURFACE = 1, 2
TSDF = np.dtype([("distance", "<f4"), ("weight", "<f4"), ("samples", "<u4"), ("flags", "<u4")])
ESDF = np.dtype([("distance", "<f4"), ("parent", "<i4", 3), ("flags", "<u4")])


def read_field(path, voxel_type):
    """Voxel size, voxel indices (n, 3) and values of an exported field (src/io/export.cpp)."""
    raw = Path(path).read_bytes()
    size = np.frombuffer(raw, "<f4", 1, 16)[0]
    count = int(np.frombuffer(raw, "<u8", 1, 24)[0])
    tile = np.dtype([("key", "<i4", 3), ("voxels", voxel_type, EDGE ** 3)])
    tiles = np.frombuffer(raw, tile, count, 32)
    if 32 + count * tile.itemsize != len(raw):
        raise ValueError(f"unexpected size of {path}")
    z, y, x = np.meshgrid(*[np.arange(EDGE)] * 3, indexing="ij")
    local = np.stack([x.ravel(), y.ravel(), z.ravel()], -1)
    index = tiles["key"][:, None, :] * EDGE + local[None]
    return float(size), index.reshape(-1, 3), tiles["voxels"].reshape(-1)


def to_world(pose, points):
    c, s = np.cos(pose[3]), np.sin(pose[3])
    return points @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]) + pose[:3]


def yaw_of(q):
    m = cd.quat_to_matrix(q)
    return np.arctan2(m[1, 0], m[0, 0])


def main():
    data, out = Path(sys.argv[1]), Path(sys.argv[2])
    truth = [json.loads(line) for line in open(data / "ground_truth.jsonl")]
    odometry = [json.loads(line) for line in open(data / "odometry.jsonl")]
    index = {record["stamp_ns"]: i for i, record in enumerate(truth)}
    poses = [json.loads(line) for line in open(out / "poses.jsonl")]
    true_pose, before, after = [], [], []
    for record in poses:
        i = index[record["start_stamp_ns"]]
        initial = np.array([record["initial"][k] for k in ("x", "y", "z", "yaw")])
        turn = yaw_of(truth[i]["quaternion_xyzw"]) - yaw_of(odometry[i]["quaternion_xyzw"])
        shift = np.append(np.array(odometry[i]["translation_m"]), 0)
        # the odometry error is a yaw and a shift, so it moves the 4-DoF submap frame exactly
        origin = to_world(np.append(truth[i]["translation_m"], turn), (initial - shift)[None, :3])[0]
        true_pose.append(np.append(origin, initial[3] + turn))
        before.append(np.linalg.norm(initial[:3] - origin))
        after.append(np.linalg.norm([record["optimized"][k] for k in "xyz"] - origin))
    print("[check] submap position error (m), odometry : " + " ".join(f"{e:.3f}" for e in before))
    print("[check] submap position error (m), optimised: " + " ".join(f"{e:.3f}" for e in after))

    esdf_error, tsdf_error = [], []
    for n in range(len(poses)):
        size, voxel, tsdf = read_field(sorted((out / "submaps").glob("*.tsdf.bin"))[n], TSDF)
        _, voxel_e, esdf = read_field(sorted((out / "submaps").glob("*.esdf.bin"))[n], ESDF)
        seen = (tsdf["flags"] & OBSERVED > 0) & (tsdf["weight"] >= 1)
        near = seen & (tsdf["flags"] & NEAR_SURFACE > 0) & (np.abs(tsdf["distance"]) < 0.2)
        exact = signed_distance(to_world(true_pose[n], (voxel[near] + 0.5) * size))
        tsdf_error.append(np.abs(tsdf["distance"][near] - exact))
        sites = voxel[seen & (tsdf["distance"] <= 0) & (tsdf["distance"] >= -0.2)]
        rest = (esdf["flags"] & OBSERVED > 0) & (np.abs(esdf["distance"]) > 0)
        exact, _ = cKDTree(sites).query(voxel_e[rest], distance_upper_bound=2.0 / size)
        close = np.isfinite(exact)
        esdf_error.append(np.abs(np.abs(esdf["distance"][rest][close]) - exact[close] * size))
    esdf_error, tsdf_error = np.concatenate(esdf_error), np.concatenate(tsdf_error)
    mean_before, mean_after = np.mean(before), np.mean(after)
    p95 = np.percentile(esdf_error, 95)
    checks = [
        ("A1 ESDF against exact nearest site", np.median(esdf_error) <= 0.01 and p95 <= 0.20,
         f"median {np.median(esdf_error):.4f} m, 95 % {p95:.4f} m, max {esdf_error.max():.3f} m, "
         f"{len(esdf_error)} voxels"),
        ("A3 pose graph against the true path", mean_after <= 0.5 * mean_before,
         f"mean submap error {mean_before:.3f} m -> {mean_after:.3f} m"),
        ("A4 TSDF against the analytic scene", np.median(tsdf_error) <= 0.10,
         f"median {np.median(tsdf_error):.4f} m, {len(tsdf_error)} voxels")]
    for name, passed, detail in checks:
        print(f"[check] {name}: {'PASS' if passed else 'FAIL'} ({detail})")
    return 0 if all(passed for _, passed, _ in checks) else 1


if __name__ == "__main__":
    sys.exit(main())
