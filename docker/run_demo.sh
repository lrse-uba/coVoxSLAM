#!/bin/bash
# Synthetic demo: scene with exact truth, coVoxSLAM on the GPU, checks against the truth.
set -u
WORK=$(mktemp -d) || exit 1
trap 'rm -rf "$WORK"' EXIT
export PYTHONPATH=/opt/demo/docker

echo "[demo] device"; covoxslam_cuda || { echo "[demo] RESULT: FAIL (no CUDA device, use --gpus all)"; exit 1; }
echo "[demo] step 1/4: scene"
python3 docker/make_scene.py "$WORK/hall" "${SCANS:-600}" || { echo "[demo] RESULT: FAIL (scene)"; exit 1; }
echo "[demo] step 2/4: submaps, ESDF and pose graph (native CPU solver)"
timeout 300 covoxslam --submaps --dataset "$WORK/hall" --output "$WORK/out" --pgo cpu > "$WORK/log.txt" 2>&1
code=$?
grep -E "covoxslam:|scans|frames, .* submaps|integration ms" "$WORK/log.txt"
[ $code = 0 ] || { echo "[demo] RESULT: FAIL (covoxslam exit code $code)"; exit 1; }
grep -hE "ESDF derive|^termination|registration_cost|total ms|pose publication" "$WORK/log.txt" "$WORK/out/pgo.txt" | sort -u
echo "[demo] step 3/4: checks against the exact scene and path"
python3 docker/check_scene.py "$WORK/hall" "$WORK/out"; checks=$?
echo "[demo] step 4/4: the two solvers of the release on a two-node graph (information, not part of the result)"
echo "[demo] odometry asks for x = 1.0, registration for x = 1.2: a solver that uses both ends in between"
timeout 60 solver_parity
if [ $checks = 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; exit 1; fi
