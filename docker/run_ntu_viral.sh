#!/bin/bash
# One flight of NTU VIRAL. usage: run_ntu_viral.sh FLIGHT ; files expected under /data (writable):
#   FLIGHT/recording.db3 or FLIGHT/recording.bag   /os1_cloud_node1/points (.bag needs the Python package rosbags, not in the image)
#   FLIGHT/trajectory.txt                          body poses of a LiDAR-inertial odometry, TUM format
#   FLIGHT/ground_truth.csv                        /leica/pose/relative as csv (rostopic echo -p)
set -eu
FLIGHT=/data/$1; OUT=${OUT:-$FLIGHT/covoxslam}; export PYTHONPATH=/opt/demo/docker
RECORDING=$FLIGHT/recording.db3; [ -f "$RECORDING" ] || RECORDING=$FLIGHT/recording.bag
mkdir -p "$OUT"
[ -d "$OUT/input" ] || python3 docker/convert_ntu_viral.py "$RECORDING" "$FLIGHT/trajectory.txt" "$OUT/input" --world-roll "${WORLD_ROLL:-0}"
rm -rf "$OUT/map"
covoxslam --submaps --dataset "$OUT/input" --output "$OUT/map" --pgo cpu --store-memory-mib "${STORE_MIB:-12288}" | grep -E "frames, .* submaps|integration ms"
grep -E "^termination|registration_cost|total ms|ESDF derive" "$OUT/map/pgo.txt" || true
python3 docker/eval_ntu_viral.py "$OUT/input" "$FLIGHT/ground_truth.csv" "$OUT/map"
