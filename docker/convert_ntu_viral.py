"""Convert an NTU VIRAL flight (horizontal Ouster OS1-16) to the coVoxSLAM input format.

usage: convert_ntu_viral.py RECORDING TRAJECTORY OUTPUT [--world-roll DEG]

RECORDING   ROS 2 sqlite bag (.db3) or ROS 1 bag (.bag) with /os1_cloud_node1/points
TRAJECTORY  body (IMU) poses in TUM format from a LiDAR-inertial odometry
The points are moved to the pose of the scan start with the trajectory, and sorted into a
regular grid of 16 rings by 1024 columns (nearest beam, closest return). The LiDAR hangs
upside down on this drone, so its frame is turned by 180 degrees around x to have z up.
The odometry is the trajectory plus the drift of covox_dataset.apply_drift.
"""
import argparse
import sqlite3
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

import covox_dataset as cd

TOPIC = "/os1_cloud_node1/points"
BODY_LIDAR = np.array([-0.05, 0.0, 0.055])   # sensor calibration of NTU VIRAL, identity rotation
RINGS = np.array([-16.31, -14.13, -12.0, -9.88, -7.80, -5.72, -3.64, -1.57,
                  0.51, 2.58, 4.65, 6.72, 8.80, 10.89, 12.98, 15.12])   # medians of the recorded beams
COLUMNS = 1024
PERIOD = 80_000_000                          # ns, below the jitter of the stamps: scans must not overlap
BLIND = 2.0                                  # m, propellers and frame of the drone
POINT = np.dtype({"names": ["x", "y", "z", "t"], "formats": ["<f4", "<f4", "<f4", "<u4"],
                  "offsets": [0, 4, 8, 20], "itemsize": 48})


def ros2_scans(path):
    base = sqlite3.connect(f"file:{path}?mode=ro", uri=True)
    topic = base.execute("select id from topics where name = ?", (TOPIC,)).fetchone()[0]
    for (raw,) in base.execute("select data from messages where topic_id = ? order by timestamp", (topic,)):
        seconds, nanoseconds = np.frombuffer(raw, "<i4", 2, 4)
        body = raw[-(16 * COLUMNS * POINT.itemsize + 1):-1]
        yield int(seconds) * 10**9 + int(nanoseconds), np.frombuffer(body, POINT)


def ros1_scans(path):
    from rosbags.rosbag1 import Reader
    with Reader(path) as reader:
        wanted = [c for c in reader.connections if c.topic == TOPIC]
        for _, _, raw in reader.messages(connections=wanted):
            seconds, nanoseconds = np.frombuffer(raw, "<u4", 2, 4)
            body = raw[-(16 * COLUMNS * POINT.itemsize + 1):-1]
            yield int(seconds) * 10**9 + int(nanoseconds), np.frombuffer(body, POINT)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument("recording")
    parser.add_argument("trajectory")
    parser.add_argument("output")
    parser.add_argument("--world-roll", type=float, default=0.0,
                        help="degrees around x that turn the world of the trajectory z-up")
    args = parser.parse_args()

    tum = np.loadtxt(args.trajectory)
    tum = tum[np.r_[True, np.diff(tum[:, 0]) > 0]]
    turn = Rotation.from_euler("x", args.world_roll, degrees=True)
    flip = Rotation.from_euler("x", 180, degrees=True)
    body = turn * Rotation.from_quat(tum[:, 4:8])
    position = turn.apply(tum[:, 1:4]) + body.apply(BODY_LIDAR)
    seconds = tum[:, 0]
    slerp = Slerp(seconds, body * flip)

    def poses(t):
        return np.stack([np.interp(t, seconds, position[:, k]) for k in range(3)], -1), slerp(t)

    scans = ros2_scans if Path(args.recording).suffix == ".db3" else ros1_scans
    stamps, grids = [], []
    offsets = []
    elevations = np.radians(-RINGS[::-1])   # the 180 degree turn changes the sign
    for stamp, points in scans(args.recording):
        start = stamp * 1e-9
        if start < seconds[0] or start + 0.11 > seconds[-1] or (stamps and stamp - stamps[-1] < PERIOD):
            continue
        xyz = np.stack([points["x"], points["y"], points["z"]], -1).astype(float)
        distance = np.linalg.norm(xyz, axis=1)
        good = np.isfinite(distance) & (distance > BLIND) & (distance < 100)
        xyz = flip.apply(xyz[good])
        p, r = poses(start + points["t"][good] * 1e-9)
        p0, r0 = poses(np.array([start]))
        xyz = r0[0].inv().apply(r.apply(xyz) + p - p0[0])
        distance = np.linalg.norm(xyz, axis=1)
        elevation = np.arcsin(xyz[:, 2] / distance)
        ring = np.abs(elevation[:, None] - elevations).argmin(1)
        column = np.rint(np.arctan2(xyz[:, 1], xyz[:, 0]) / (2 * np.pi) * COLUMNS).astype(int) % COLUMNS
        offsets.append(np.abs(elevation - elevations[ring]))
        inside = offsets[-1] < np.radians(1.1)
        grid = np.full((len(RINGS), COLUMNS), np.inf)
        np.minimum.at(grid, (ring[inside], column[inside]), distance[inside])
        stamps.append(stamp)
        grids.append(np.where(np.isfinite(grid), grid, 0).astype(np.float32))

    true_position, true_rotation = poses(np.array(stamps) * 1e-9)
    true_quaternion = true_rotation.as_quat()
    drift_position, drift_quaternion = cd.apply_drift(true_position, true_quaternion)
    writer = cd.DatasetWriter(args.output, Path(args.output).name, elevations, COLUMNS,
                              scan_period_ns=PERIOD, max_range=100.0)
    for i, stamp in enumerate(stamps):
        writer.add_scan(stamp - stamps[0], grids[i], (true_position[i], true_quaternion[i]),
                        (drift_position[i], drift_quaternion[i]))
    writer.close()
    (Path(args.output) / "origin.txt").write_text(f"{stamps[0]}\n", encoding="utf-8")
    residual = np.degrees(np.concatenate(offsets))
    length = np.linalg.norm(np.diff(true_position, axis=0), axis=1).sum()
    tilt = np.degrees(np.arccos(np.clip(true_rotation.as_matrix()[:, 2, 2], -1, 1)))
    print(f"[convert] {len(stamps)} scans, path {length:.1f} m, returns kept "
          f"{np.mean([np.mean(g > 0) for g in grids]):.1%}, elevation moved by {np.median(residual):.3f} deg "
          f"(median) {np.percentile(residual, 95):.3f} deg (95 %), tilt median {np.median(tilt):.1f} deg")


if __name__ == "__main__":
    main()
