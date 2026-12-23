"""Synthetic recording for coVoxSLAM: a hall with pillars and boxes, scanned by a spinning LiDAR.

usage: make_scene.py OUTPUT_FOLDER [SCANS] [RINGS]
Ranges are analytic (ray against axis-aligned boxes) with 1 cm noise. The odometry is the true
path plus a drift proportional to the distance travelled (covox_dataset.apply_drift).
"""
import sys

import numpy as np

import covox_dataset as cd

HALL = (np.array([-20.0, -12.0, 0.0]), np.array([20.0, 12.0, 8.0]))
BOXES = [(np.array(lo, float), np.array(hi, float)) for lo, hi in (
    ((-6, -2, 0), (-3, 2, 5)), ((3, -1.5, 0), (7, 1.5, 3)), ((-19, -11, 0), (-16, -8, 4)),
    ((15, 7, 0), (18, 11, 6)), ((-1, 9.5, 0), (1, 12, 8)), ((8, -12, 0), (9, -10, 8)),
    ((-12, 9, 0), (-9, 11, 2)), ((-0.5, -0.5, 0), (0.5, 0.5, 8)), ((16.5, -9, 0), (17.5, -8, 8)),
    ((-18.5, 5, 0), (-17.5, 6, 8)), ((-9, -11.5, 0), (-6, -10, 3)))]


def cast(origin, directions):
    """Distance along each unit ray to the nearest surface."""
    with np.errstate(divide="ignore", invalid="ignore"):
        inverse = 1.0 / directions
        walls = np.maximum((HALL[0] - origin) * inverse, (HALL[1] - origin) * inverse)
        nearest = np.nanmin(walls, axis=-1)
        for low, high in BOXES:
            a, b = (low - origin) * inverse, (high - origin) * inverse
            enter = np.nanmax(np.minimum(a, b), axis=-1)
            leave = np.nanmin(np.maximum(a, b), axis=-1)
            hit = (enter > 0) & (enter < leave)
            nearest = np.where(hit & (enter < nearest), enter, nearest)
    return nearest


def signed_distance(points):
    """Exact distance to the nearest surface, positive in free space."""
    def outside_box(low, high):
        q = np.maximum(low - points, points - high)
        return np.linalg.norm(np.maximum(q, 0), axis=-1) + np.minimum(q.max(-1), 0)
    distance = -outside_box(*HALL)
    for low, high in BOXES:
        distance = np.minimum(distance, outside_box(low, high))
    return distance


def path(scans):
    """Two laps around the obstacles at a constant 10 Hz, with small roll and pitch."""
    phase = np.linspace(0, 4 * np.pi, scans, endpoint=False)
    position = np.stack([13 * np.cos(phase), 6.5 * np.sin(phase), 2 + 0.8 * np.sin(1.5 * phase)], -1)
    yaw = np.unwrap(np.arctan2(6.5 * np.cos(phase), -13 * np.sin(phase)))
    tilt = np.radians(4)
    zero = np.zeros(scans)
    roll, pitch = tilt * np.sin(7 * phase), tilt * np.cos(5 * phase)
    q = cd.quat_multiply(cd.yaw_quat(yaw), np.stack([zero, np.sin(pitch / 2), zero, np.cos(pitch / 2)], -1))
    return position, cd.quat_multiply(q, np.stack([np.sin(roll / 2), zero, zero, np.cos(roll / 2)], -1))


def main():
    scans = int(sys.argv[2]) if len(sys.argv) > 2 else 600
    rings = int(sys.argv[3]) if len(sys.argv) > 3 else 32
    noise = np.random.default_rng(1)
    position, quaternion = path(scans)
    odometry = cd.apply_drift(position, quaternion)
    writer = cd.DatasetWriter(sys.argv[1], "synthetic_hall", np.radians(np.linspace(-22.5, 22.5, rings)),
                              1024, max_range=60.0, synthetic=True)
    rotation = cd.quat_to_matrix(quaternion)
    for i in range(scans):
        ranges = cast(position[i], writer.directions @ rotation[i].T)
        ranges = ranges + noise.normal(0, 0.01, ranges.shape)
        writer.add_scan(i * writer.period, ranges, (position[i], quaternion[i]),
                        (odometry[0][i], odometry[1][i]))
    writer.close()
    length = np.linalg.norm(np.diff(position, axis=0), axis=1).sum()
    end = np.linalg.norm(odometry[0][-1] - position[-1])
    print(f"[scene] {scans} scans, path {length:.1f} m, odometry error at the end {end:.2f} m")


if __name__ == "__main__":
    main()
