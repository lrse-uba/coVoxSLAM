---
venue: ICRA
year: 2025
repo: lrse-uba__coVoxSLAM
url: https://github.com/lrse-uba/coVoxSLAM
commit: 4af9898
paper: "coVoxSLAM: GPU Accelerated Globally Consistent Dense SLAM"
languages: C++23, CUDA
ros: none
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/run_demo.sh, docker/covox_dataset.py, docker/make_scene.py, docker/check_scene.py, docker/solver_parity.cpp, docker/accept_rejection_limit.py, docker/convert_ntu_viral.py, docker/eval_ntu_viral.py, docker/run_ntu_viral.sh
base_image: ubuntu:24.04
gpu_required: "yes"
data: "synthetic hall made by the demo; NTU VIRAL eee_01, eee_03, nya_01 as a stand-in, because the ARCHE flights of the paper are offline"
demo: "synthetic hall (600 scans, 32 rings) with exact truth: TSDF, ESDF and submap poses checked; optional script for NTU VIRAL flights"
run_command: docker build -t osrr/lrse-uba__covoxslam:demo . && docker run --rm --gpus all osrr/lrse-uba__covoxslam:demo
result: partial
result_detail: "Stand-in flights (NTU VIRAL + synthetic drift), not the paper's data. ATE coVoxSLAM/voxgraph 0.239/0.220, 0.241/0.230, 0.087/0.073 m (ratio 1.05-1.18; paper 0.96-1.44), odometry 0.83-1.10 m. ESDF 16-21x faster than voxblox (paper 10-50x). TSDF only 7.5-8.7x (12x with 64 rings; paper about 100x). Backend speed-up (paper 2-14x) not reproduced: the released CUDA solver ignores the registration factors and leaves the poses unchanged; the CPU solver needs a one-line fix and is 6-8x slower than the last Ceres solve."
fixes: "termination rejection_limit of the solver accepted (without it every --pgo cpu run stopped with an error); -include cstdint for a .cu file of the solver library; --store-memory-mib 12288; own writer for the undocumented input format"
image_size: 255 MB
build_minutes: 4
work_minutes: 60
date: "2026-12-23"
---

## Summary

Partial. coVoxSLAM fuses LiDAR scans into TSDF submaps on the GPU, derives an ESDF per submap, and
corrects the submap poses with a pose graph. The paper compares it with voxgraph, which does the
same on the CPU. The flights of the paper (ARCHE) could not be downloaded, so three flights of
NTU VIRAL stand in for them.

- The trajectory error is close to that of voxgraph, as in the paper.
- The ESDF speed-up is in the range of the paper.
- The TSDF speed-up is about ten times smaller than in the paper.
- The backend speed-up was not reproduced. The released CUDA solver does not use the registration
  factors, so it does not correct the poses. All pose corrections below come from the CPU solver.

## Repository

The release is a rewrite in C++23 and CUDA, without ROS and without build or run instructions (the
`README.md` of 2024 had some, for another version of the code). It needs two libraries of the author,
`EmiHoess/urd` (002827d) and `EmiHoess/abseil` (b19cabd, a pose-graph solver, not Google's Abseil). It
differs from the paper:

- The TSDF uses a precomputed table of the voxels near each ray, not the ray casting and hash table
  of the paper. Voxel 0.20 m, truncation 0.60 m and range 16 m are locked.
- There is no colour, no loop closure and no program for the hash-table test (Fig. 7), nvBlox, Replica
  or Redwood (Fig. 4).
- The pose graph is solved once, at the end of the run.
- The input is a format of its own (`covox.spinning_lidar.v2`), without a converter or a description: `docs/`
  holds only two images. The layout was read from `src/input/`.

| Claim of the paper | Released program | Tested |
|---|---|---|
| Fig. 4a: TSDF 30-140x faster than voxblox (mean about 100x), 1.5-2x faster than nvBlox | another TSDF method, no colour | against voxblox only |
| Fig. 5: ESDF 10-50x faster than voxgraph | yes | yes |
| Fig. 6: backend 2-14x faster than voxgraph (Ceres) | CUDA solver without registration | yes |
| Fig. 7: 50 M inserts in the hash table | no | no |
| Table I: ATE of flights 1-4, coVoxSLAM/voxgraph 0.96-1.44 | yes, data offline | on other flights |

The paper gives no numbers for map error or memory.

## Steps

1. The pass criteria were written before the first run and not changed.
2. The image was built with CUDA 12.8. `src/native_cuda_cold/solver.cu` of the solver library lacks
   `#include <cstdint>`, which is an error with nvcc 12.8.93 and GCC 13.3. A compiler flag supplies it.
3. A synthetic hall with exact geometry and a drifting odometry was made in the input format.
4. With `--pgo cpu`, every run of the unmodified code stopped with "native solver failure cannot publish
   poses", on synthetic and on real data. The solver stops with `rejection_limit` after eight steps in a row
   that do not lower the cost, and marks the solution as usable, but coVoxSLAM refuses it. A one-line change,
   applied only in the image, accepts it.
5. With `--pgo cuda`, runs with two submaps of 100 scans and of 2 scans were stopped after 50 s and 20 s
   without a result. Two submaps of one scan each took 14 s, and cost and poses did not change.
6. Three NTU VIRAL flights (drone, Ouster OS1-16, Leica truth) were converted. The poses come from
   LiDAR-inertial odometry runs of earlier replications. A synthetic drift was added: 1.5 % of the
   distance, 0.5 % upwards and 0.03 degrees per metre. About 9 % of the scans were dropped because their
   time stamps are less than 80 ms apart.
7. voxgraph (bd802b5) ran on the same points and poses with its own default configuration, which has the
   same voxel size, truncation and range. A small driver calls its classes in the order of its node and
   times each stage.
8. Each flight, and a synthetic hall with 64 rings, ran three times on both systems, one container at a
   time.

## Result

Criteria, as written before the first run:

| Check | Result |
|---|---|
| A1 ESDF against the exact nearest surface voxel: median <= 0.01 m, 95 % <= 0.20 m | PASS (0.000 and 0.000 m) |
| A2 CUDA and CPU solver give the same poses | FAIL (the CUDA solver does not move them) |
| A3 mean submap error at most half of the odometry's | PASS (0.791 -> 0.069 m) |
| A4 TSDF against the exact scene: median <= 0.10 m | PASS (0.061 m) |
| B1 ATE lower than the odometry's on every flight | PASS |
| B2 ATE at most 1.5 times that of voxgraph | PASS (1.05-1.18) |
| B3 TSDF at least 30x faster than voxblox | FAIL (7.5-8.7x) |
| B4 ESDF 10-50x faster than voxblox | PASS (16-21x) |
| B5 backend at least 2x faster than Ceres | FAIL (0.13-0.16x) |

The demo in the image prints PASS for A1, A3 and A4. It shows A2 as information only.

ATE RMSE in metres. The repeats agree within 0.001 m.

| Flight | Poses without drift | Odometry with drift | coVoxSLAM (CPU solver) | voxgraph | Ratio |
|---|---|---|---|---|---|
| eee_01 | 0.114 | 1.097 | 0.239 | 0.220 | 1.09 |
| eee_03 | 0.228 | 0.830 | 0.241 | 0.230 | 1.05 |
| nya_01 | 0.062 | 0.840 | 0.087 | 0.073 | 1.18 |

Mean time of three runs in ms: TSDF per scan, ESDF per submap, backend per solve.

| Data (points per scan) | TSDF coVoxSLAM / voxblox | ESDF coVoxSLAM / voxblox | Backend coVoxSLAM CPU / last Ceres solve |
|---|---|---|---|
| eee_01 (11,700) | 1.62 / 13.6 (8.4x) | 16.7 / 266 (16x) | 18,970 / 2,430 |
| eee_03 (11,800) | 1.67 / 14.5 (8.7x) | 17.2 / 355 (21x) | 6,180 / 880 |
| nya_01 (12,300) | 1.68 / 12.6 (7.5x) | 13.2 / 270 (20x) | 22,090 / 3,420 |
| hall, 64 rings (65,500) | 2.22 / 27.5 (12x) | 11.3 / 501 (44x) | 760 / 205 |

These ratios compare an RTX 3090 with a container limited to 2 CPU cores, on a host with a load of 5 to 16.
The paper used an RTX 2060 and a Ryzen 9 5950X. Our setting favours the GPU, so the ratios are not
speed-ups of the paper's hardware. The voxblox TSDF uses several threads and suffers most from the limit;
its ESDF uses one. voxgraph solves after every submap and starts from the previous solution, while
coVoxSLAM solves once from the odometry. All Ceres solves of a flight together take about twice as long as
the single solve of coVoxSLAM.

The CUDA solver (`src/native_cuda_cold/solver.cu` of the library) starts its kernels with one block of one
thread. `solve_sparse_system_serial` receives only the relative and absolute factors. The registration
factors are evaluated before and after, but not used. In a two-node graph where the odometry asks for
x = 1.0 and the registration for x = 1.2, the CPU solver ends at 1.024 and the CUDA solver at 1.000, with
the cost unchanged and the status `converged_update`. The test of the library compares the initial cost
of the two solvers, not the final poses. The `development` branch has the same code. The library also has a Ceres
backend, for the CPU, but coVoxSLAM turns it off in `cmake/abseil.cmake` and offers only `cpu` and `cuda`.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/lrse-uba__coVoxSLAM.git
cd lrse-uba__coVoxSLAM
docker build -t osrr/lrse-uba__covoxslam:demo .
docker run --rm --gpus all osrr/lrse-uba__covoxslam:demo
```

The demo takes about 1 minute. For a flight of NTU VIRAL, put the files listed at the top of
`docker/run_ntu_viral.sh` in `<data>/<flight>`, make `<data>` writable for user 1000, and run:

```bash
docker run --rm --gpus all -v <data>:/data osrr/lrse-uba__covoxslam:demo docker/run_ntu_viral.sh <flight>
```

The trajectory in `<data>` must come from a LiDAR-inertial odometry of your own. For eee_03 our trajectory
had its z axis down, which `-e WORLD_ROLL=180` corrects.

## Limitations / notes

- The server of the ARCHE flights did not answer, and no copy was found. Table I itself is untested.
- The drift is synthetic, and the poses under it come from the same LiDAR. The test shows that the
  registration removes a smooth drift, not how the system behaves with the odometry of the paper.
- In the ESDF, 0.1 % of the voxels (3,609 of 3.4 million) differ by more than one voxel from the straight
  distance. The distance spreads only through observed voxels, which may explain them; this was not
  checked. Only 25 of them lie in regions without any surface voxel.
- The voxgraph driver is not in the image. It was used only for the comparison.
- Containers ran with `--cpus=2`. The Jetson results were not tested.

## Reviewer note (2026-12-23)

- **The CUDA solver was read and tested again.** In `src/native_cuda_cold/solver.cu` (library `EmiHoess/abseil`, b19cabd) the kernel `solve_sparse_system_serial` receives the nodes and the relative and absolute edges only. It moves each node towards the measured edge in turn (`relax_edge`). The registration terms are used only to compute the cost before and after. The two-node test was repeated: CPU solver x = 1.024, cost 0.080 -> 0.0025; CUDA solver x = 1.000, cost unchanged. No setting was found that would switch the registration on.
- This is about the **released** code, which is a rewrite. It says nothing about the solver used for the paper.
- `rejection_limit` is refused by `validate_solve_result` in `src/pgo/solver.cpp`, although the solver marks the solution as usable. The list of refused cases is explicit, so this may be intended. The run of the unmodified code on eee_03 ends with the quoted message.
- The demo was run again with the same image: PASS. The averages of TSDF and ESDF times of the first flight were computed again from its log (5851 ms for 3623 scans; 667 ms for 40 submaps): equal to the table.
- **Not computed again:** the trajectory errors, because the converted flights had been deleted. The table was compared with the output of the evaluation only.
- The registration removes a drift that we added ourselves, on another data set than the paper's. The agreement with Table I is therefore only a similar ratio between two systems. The result stays **partial**.
- **Added while preparing the pull request: why the CPU solver stops.** On the synthetic hall the solver was traced. It accepts 9 steps (cost 2988 -> 1000.7), and then the damping has fallen to 5e-8. Eight rejected steps raise it only to 0.5, too little to shorten the step, so the solver stops although the gradient is not small. With `maximum_rejected_steps` = 16 instead of 8, the unmodified check accepts the result (`maximum_iterations`, cost 1000.5), and the mean submap error is 0.070 m instead of 0.069 m. The option exists in the library, but the program does not expose it. A larger `minimum_cost_change` (1e-4, 1e-2) did not help. This was not traced on the flights, where the solver also stopped after eight rejected steps.
- A run with one submap also ends with the same message, because the solver returns `no_free_nodes`. The image does not change this.
