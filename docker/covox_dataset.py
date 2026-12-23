"""Writer for the input format of coVoxSLAM ("covox.spinning_lidar.v2", see src/input/dataset.cpp).

A recording is a folder with dataset.json, sensor.json, two JSON-lines trajectories (world from
LiDAR) and, per scan, a JSON file and little-endian buffers in ring-major order. The upstream
repository has no converter, so the layout below was read from the loader.
"""
import json
from pathlib import Path

import numpy as np

SCHEMA = "covox.spinning_lidar.v2"
STATUS_HIT = 1
STATUS_DROPOUT = 2


def quat_to_matrix(q):
    """Rotation matrices of quaternions in x, y, z, w order (last axis)."""
    q = np.asarray(q, float)
    x, y, z, w = np.moveaxis(q / np.linalg.norm(q, axis=-1, keepdims=True), -1, 0)
    return np.stack([
        np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
        np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
        np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1)], -2)


def quat_multiply(a, b):
    ax, ay, az, aw = np.moveaxis(np.asarray(a, float), -1, 0)
    bx, by, bz, bw = np.moveaxis(np.asarray(b, float), -1, 0)
    return np.stack([aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw,
                     aw * bw - ax * bx - ay * by - az * bz], -1)


def yaw_quat(yaw):
    yaw = np.asarray(yaw, float)
    zero = np.zeros_like(yaw)
    return np.stack([zero, zero, np.sin(yaw / 2), np.cos(yaw / 2)], -1)


def apply_drift(position, quaternion, direction_deg=30.0, along=0.015, up=0.005, yaw_deg_per_m=0.03):
    """Left-multiply the poses by a drift that grows with the distance travelled."""
    travelled = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(position, axis=0), axis=1))]
    yaw = np.radians(yaw_deg_per_m) * travelled
    heading = np.radians(direction_deg)
    shift = travelled[:, None] * np.array([along * np.cos(heading), along * np.sin(heading), up])
    centred = position - position[0]
    turned = np.einsum("nij,nj->ni", quat_to_matrix(yaw_quat(yaw)), centred)
    return position[0] + turned + shift, quat_multiply(yaw_quat(yaw), quaternion)


def beam_directions(elevations, columns, azimuth_start, counter_clockwise):
    """Unit vectors of every beam, (rings, columns, 3), as in sensor/lookup.hpp."""
    step = 2 * np.pi * np.arange(columns) / columns
    azimuth = azimuth_start + step if counter_clockwise else azimuth_start - step
    elevations = np.asarray(elevations, float)[:, None]
    return np.stack([np.cos(elevations) * np.cos(azimuth), np.cos(elevations) * np.sin(azimuth),
                     np.broadcast_to(np.sin(elevations), (len(elevations), columns))], -1)


def _pose(position, quaternion):
    quaternion = np.asarray(quaternion, float) / np.linalg.norm(quaternion)
    return {"translation_m": [float(v) for v in position],
            "quaternion_xyzw": [float(v) for v in quaternion]}


class DatasetWriter:
    def __init__(self, root, name, elevations, columns, azimuth_start=0.0, counter_clockwise=True,
                 scan_period_ns=100_000_000, max_range=120.0, synthetic=False):
        self.root = Path(root)
        (self.root / "frames").mkdir(parents=True, exist_ok=False)
        self.name = name
        self.elevations = [float(e) for e in elevations]
        self.columns = columns
        self.period = scan_period_ns
        self.synthetic = synthetic
        self.directions = beam_directions(elevations, columns, azimuth_start, counter_clockwise)
        self.frames = []
        self._write("sensor.json", {
            "schema_version": SCHEMA, "document_type": "spinning_lidar_sensor",
            "sensor_model": name, "acquisition_model": "spinning",
            "rings": len(self.elevations), "columns": columns,
            "beam_count": len(self.elevations) * columns,
            "scan_rate_hz": 1e9 / scan_period_ns, "scan_period_ns": scan_period_ns,
            "azimuth_start_rad": azimuth_start, "azimuth_coverage_rad": 2 * np.pi,
            "rotation_direction": "counter_clockwise" if counter_clockwise else "clockwise",
            "vertical_angles_rad": self.elevations, "min_range_m": 0.1, "max_range_m": max_range,
            "T_parent_child": _pose((0, 0, 0), (0, 0, 0, 1))})

    def _write(self, relative, document):
        (self.root / relative).write_text(json.dumps(document), encoding="utf-8")

    def add_scan(self, stamp_ns, ranges, true_pose, odometry_pose):
        """ranges: (rings, columns) in metres, 0 for no return, all seen from the scan-start pose."""
        index = len(self.frames)
        millimetres = np.rint(np.asarray(ranges, float) * 1000).astype("<u4")
        xyz = (self.directions * (millimetres[..., None] * 1e-3)).astype("<f4")
        hit = millimetres > 0
        status = np.where(hit, STATUS_HIT, STATUS_DROPOUT).astype(np.uint8)
        offsets = (np.arange(self.columns, dtype=np.int64) * self.period // self.columns).astype("<u4")
        shape = list(millimetres.shape)
        stem = f"frames/{index:06d}"
        buffers = {}
        for key, array, dtype, layout, extent, extra in (
                ("raw_xyz", xyz, "float32", "ring_major", shape + [3], {"invalid_encoding": "zero_xyz"}),
                ("range", millimetres, "uint32", "ring_major", shape,
                 {"unit": "millimeters", "invalid_encoding": "zero"}),
                ("status", status, "uint8", "ring_major", shape, {}),
                ("time_offset_ns", offsets, "uint32", "one_per_column", [self.columns],
                 {"unit": "nanoseconds"})):
            file = f"{stem}.{key}.bin"
            array.tofile(self.root / file)
            buffers[key] = {"file": file, "dtype": dtype, "layout": layout,
                            "byte_order": "little_endian", "shape": extent, **extra}
        self._write(f"{stem}.json", {
            "schema_version": SCHEMA, "document_type": "spinning_lidar_frame", "frame_id": index,
            "header_stamp_ns": int(stamp_ns), "scan_end_stamp_ns": int(stamp_ns) + self.period,
            "organized_rows": shape[0], "organized_cols": shape[1], "beam_count": int(hit.size),
            "hit_count": int(hit.sum()), "dropout_count": int((~hit).sum()), "invalid_count": 0,
            "outlier_count": 0, "pose_world_lidar_start": _pose(*true_pose),
            "pose_world_lidar_end": _pose(*true_pose), "buffers": buffers})
        self.frames.append((int(stamp_ns), true_pose, odometry_pose))

    def _trajectory(self, file, kind, poses):
        with open(self.root / file, "w", encoding="utf-8") as stream:
            for stamp, (position, quaternion) in poses:
                stream.write(json.dumps({
                    "schema_version": SCHEMA, "document_type": "spinning_lidar_trajectory_record",
                    "trajectory_kind": kind, "parent_frame": "world", "child_frame": "lidar",
                    "stamp_ns": stamp, **_pose(position, quaternion)}) + "\n")

    def close(self):
        truth = [(s, t) for s, t, _ in self.frames]
        odometry = [(s, o) for s, _, o in self.frames]
        for poses in (truth, odometry):   # the trajectories must cover the end of the last scan
            poses.append((poses[-1][0] + self.period, poses[-1][1]))
        self._trajectory("ground_truth.jsonl", "ground_truth", truth)
        self._trajectory("odometry.jsonl", "odometry", odometry)
        with open(self.root / "frames.txt", "w", encoding="utf-8") as stream:
            for index, (stamp, _, (position, quaternion)) in enumerate(self.frames):
                values = " ".join(f"{v:.9g}" for v in [*position, *quaternion])
                stream.write(f"{index} {stamp} {values}\n")
        self._write("dataset.json", {
            "schema_version": SCHEMA, "document_type": "spinning_lidar_dataset", "name": self.name,
            "type": "synthetic_spinning_lidar" if self.synthetic else "recorded_spinning_lidar",
            "units": {"distance": "meters", "angle": "radians", "timestamp": "nanoseconds",
                      "range": "millimeters"},
            "sensor_file": "sensor.json", "frame_metadata_pattern": "frames/*.json",
            "num_frames": len(self.frames),
            "frame_convention": {"handedness": "right_handed", "quaternion_order": "xyzw",
                                 "transform_notation": "T_parent_child_maps_child_to_parent",
                                 "world_frame": "world", "sensor_frame": "lidar"},
            "timestamp_convention": {"origin": "dataset_relative", "scan_header": "first_column",
                                     "beam_offsets": "relative_to_scan_header"},
            "trajectory_ground_truth_file": "ground_truth.jsonl", "odometry_file": "odometry.jsonl"})
