---
venue: RAL
year: 2022
repo: uzh-rpg__sb_min_time_quadrotor_planning
url: https://github.com/uzh-rpg/sb_min_time_quadrotor_planning
commit: 87ef4b0
paper: Minimum-Time Quadrotor Waypoint Flight in Cluttered Environments
languages: C++, Python
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/make_config.py, docker/evaluate.py
base_image: ubuntu:20.04
gpu_required: "no"
data: bundled (Blender meshes of the Forest and Racing environments; ESDF maps generated at build time with the repo's python/map.py)
demo: Sampling-based planner on Forest test case 0 of Table II (3 runs, paper stopping rule 2e5 iterations without improvement); per-run goal reach, ESDF collision and thrust-limit checks; mean/best duration vs paper
run_command: docker build --progress=plain -t osrr/uzh-rpg__sb_min_time_quadrotor_planning:demo . && docker run --rm --cpus=3 --name osrr_sbmintime osrr/uzh-rpg__sb_min_time_quadrotor_planning:demo
result: partial
result_detail: "Forest case 0 (Table II): 8 of 9 runs gave collision-free, thrust-feasible trajectories, Ta 1.057+-0.058 s, Tb 0.979 s vs paper 1.10+-0.13 / 0.96 s (demo PASS in 2 of 3 sets of 3 runs; one run produced no output); computation 93-779 s vs 14.92 s; Racing (Table IV) not reproduced: 2 attempts ended by upstream exit(1) calls; other Table II-IV cases not run"
fixes: added optional TIME_LIMIT (SIGINT) and planner exit-status reporting in the demo script; submodules lib/cnpy and lib/flann fetched at the recorded commits; dependencies built with -j3 instead of the Makefile's make -j4; built without -march=native (CXXFLAGS="-std=c++17 -O3"); mesh-to-sdf 0.0.14 installed with --no-deps (depends on the retired sklearn PyPI name); pyrender import needs a pyglet window, so map.py runs under xvfb-run with libglu1-mesa; Python packages pinned to 2022 versions
image_size: 2.12 GB
build_minutes: 15
work_minutes: 175
date: "2026-12-21"
---

## Summary

The repository is the C++ implementation of the paper's hierarchical planner (topological PRM, point-mass
velocity search, guided multi-goal SST with the full quadrotor model). It has no ROS and no neural networks; the
Python script only converts the bundled Blender meshes to ESDF maps. A new `Dockerfile` (Ubuntu 20.04) fetches the
two empty submodules, builds everything with 3 jobs, generates the ESDF maps of the Forest and Racing environments
at build time, and runs a headless demo: Forest test case 0 of Table II (the scenario active in the repo's
`sst.yaml`), 3 planner runs with the paper's stopping rule, each checked for goal reach, collisions and thrust
limits, and compared with the paper.

Trajectory durations match Table II for this case (ours Ta 1.057 +- 0.058 s, Tb 0.979 s over 8 valid runs; paper
1.10 +- 0.13 s, 0.96 s). Computation times are 6-52x the paper's 14.92 s. One run of nine ended without writing its
trajectory, and two attempts at the racing scenario of Table IV ended early in `exit(1)` calls in the upstream code,
so only one of the paper's 12 + 20 + 2 test cases was reproduced: **partial**.

## Repository

- Commit `87ef4b0` ("update readme and the image"). Paper: R. Penicka, D. Scaramuzza, RA-L 2022,
  DOI 10.1109/LRA.2022.3154013 (PDF from the README link, rpg.ifi.uzh.ch/docs/RAL22_Penicka.pdf).
- C++17, plain Makefile (`Makefile`, `Mk/libs_flags.mk`, `Mk/recipe.mk`). Dependencies: log4cxx, yaml-cpp, Eigen,
  lz4, and the submodules `lib/cnpy` and `lib/flann` (a fork by the first author), which are empty in a plain clone.
- `main` reads `sst.yaml` and `drone.yaml` from the working directory (`src/main.cpp:41-44`), writes `path.csv`,
  `path_dense.csv` and appends one line to a log file with `COMP_TIME_MS`, `NUM_ITERS`, `SOLUTION_QUALITY`
  (`src/sst.cpp:1732-1785`). The RNG is seeded with `time(NULL)` (`src/common.cpp:144`); `main()` always returns 1
  (`src/main.cpp:59`).
- `sst.yaml` contains two scenario blocks: "columns 0" (Forest, start (0,-6,1.3), goal (0,7.5,1.3), active) and an
  "arena" block (7 gates, commented out). The parameters match Table I (m 0.85 kg, l 0.15 m, f_max 7 N,
  omega_max 15 rad/s, kappa 0.05, delta_s 0.5, delta_bn 1.3).
- Bundled data: `blender/random_columns.obj` (Forest), `blender/repairing_office.obj` (Office, 37 MB),
  `blender/arena_track_obstacles_multistory.obj` (Racing). The `.obj.npy` ESDF maps must be generated with
  `python/map.py` (mesh_to_sdf, 0.05 m voxels).

## Steps

1. Read the paper (`pdftotext`). Target: Table II, Forest, test case 0 (the scenario in the repo's `sst.yaml`):
   computation time 14.92 s, Ta = 1.10 +- 0.13 s, Tb = 0.96 s over 30 runs; stopping conditions 2e6 iterations
   and 2e5 iterations without improvement (Sec. V). The repo's `sst.yaml` sets `max_num_iterations_wo_impr:
   2000000`; the demo passes the paper's 2e5 via the existing `--max_num_iterations_wo_impor` option.
   **Pass criterion, written before the first run:** every run reaches the goal within d_tol = 0.3 m (Table I),
   the dense trajectory is collision free in the ESDF map (nearest-voxel distance > 0) and all rotor thrusts are
   within [0, 7] N, and the mean duration over the runs is within +-20 % of the paper's Ta = 1.10 s
   ([0.88, 1.32] s). For the optional racing case: mean within +-10 % of 7.10 s (Table IV, with obstacles).
2. Dockerfile on `ubuntu:20.04` (the README's tested OS). Submodules cloned at the commits recorded in the tree
   (cnpy `4e8810b`, flann `6e297f0`) and built with CMake and 3 jobs (the Makefile's `make dependencies` uses
   `make -j4`, `Mk/recipe.mk:42,46`); flann without Python/MATLAB bindings, examples, tests and docs. `main` built with
   `make -j3 CXXFLAGS="-std=c++17 -O3"`, dropping the `-march=native` of `Mk/libs_flags.mk:44`.
3. Build 1: `pip install mesh-to-sdf==0.0.14` failed: it depends on the retired `sklearn` PyPI name
   ("The 'sklearn' PyPI package is deprecated, use 'scikit-learn'"). Fix: install scikit-learn, scikit-image,
   trimesh, pyrender explicitly (2022 versions), then mesh-to-sdf with `--no-deps`.
4. Build 2: `map.py` failed on import: mesh_to_sdf imports pyrender, whose viewer creates a pyglet window at import
   (`AttributeError: 'NoneType' object has no attribute 'Window'`). Fix: run map.py under `xvfb-run`. Build 3: then
   `ImportError: Library "GLU" not found.` Fix: add `libglu1-mesa`. Nothing is rendered (map.py uses
   `surface_point_method="sample"`).
5. Build 4 succeeded. ESDF generation: 241 s (random_columns, 401^3 voxels, extents 20 x 20 x 2.8 m) and 277 s
   (arena, extents 20 x 20 x 5.65 m), build 4 log. Whole build about 13-15 min, image 2.12 GB.
6. Demo set A (image of build 4): 3 runs, all valid, Ta 1.027 +- 0.034 s, Tb 0.979 s,
   `[demo] RESULT: PASS`.
7. Restructured the Dockerfile (separate COPY steps so that changes in `docker/` do not rebuild the maps), added
   `TIME_LIMIT` (the planner stops on SIGINT and keeps its best trajectory, `src/sst.cpp:1916-1919`). Build 5.
8. Demo set B (build 5, default command without a mounted output directory): runs 1 and 2
   valid (1.077 s, 0.982 s); run 3 printed "loop ended ... iterate ended with time 0.981004"
   (planner output of set B) but left no `path_dense.csv` / results line, so the evaluator reported no solution and the
   set gave `[demo] RESULT: FAIL`. The run directory was inside the removed container, so the cause could not be
   inspected. The script then swallowed the exit status; it now prints any status other than the normal 1. Is
   it the same debug `exit(1)` on body-rate limits as in step 9 (`src/sst.cpp:2183-2187` lies in the sampling of
   the final trajectory)? Not confirmed.
9. Racing (`SCENARIO=racing`, block switched by `docker/make_config.py`), attempt 1 (planner log of
   run 1): after 3.4 s the topological PRM stopped with
   `ERROR ... no point added to shortened path after collision` followed by `exit(1)`
   (`include/topological_prm.hpp:1220-1222`); the log also has "no path found between gates 4 and 5".
   Attempt 2 (`TIME_LIMIT=900`, planner log of run 1): the SST ran 78,000
   iterations without a complete trajectory and stopped after 40.7 s with
   `out of bounds w -18.7972 -7.35929 ...` / `out of drone limits`, the debug check
   `if (!drone->check_limits(...)) { INFO("out of drone limits"); exit(1); }` at `src/sst.cpp:2530-2533`
   ("DEBUG part, remove later"). No racing trajectory was obtained; not retried further (time box).
10. Rebuilt the final image (build 6; the ESDF layer was rebuilt because the build cache had been cleared) and ran
    demo set C: 3 valid runs, Ta 1.106 +- 0.049 s, Tb 1.041 s, `[demo] RESULT: PASS`.
    The evaluator was also rerun on set A's outputs with the final scripts: same numbers, PASS.

Resource limits: every container ran with `--cpus=3` and `-e NVIDIA_VISIBLE_DEVICES=void`; all builds with 3 jobs
(`MAKE_JOBS=3`: `cmake --build -j3`, `make -j3`). The planner is single-threaded.

## Result

Forest test case 0 (Table II), paper's stopping rule (2e5 iterations without improvement), 9 runs in 3 sets:

| Set | Run | T [s] | comp. time [s] | iterations | goal err. [m] | min ESDF [m] | thrust [N] | valid |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| A | 1 | 1.057 | 92.7 | 278,164 | 0.295 | 0.174 | 0.00-7.00 | yes |
| A | 2 | 1.046 | 286.5 | 749,668 | 0.298 | 0.183 | 0.00-7.00 | yes |
| A | 3 | 0.979 | 169.0 | 482,800 | 0.295 | 0.223 | 0.00-7.00 | yes |
| B | 1 | 1.077 | 197.2 | 465,307 | 0.291 | 0.124 | 0.00-7.00 | yes |
| B | 2 | 0.982 | 187.7 | 467,674 | 0.244 | 0.124 | 0.00-7.00 | yes |
| B | 3 | (0.981 printed) | 74.7 (loop) | - | - | - | - | no output |
| C | 1 | 1.041 | 744.1 | 1,152,381 | 0.300 | 0.192 | 0.00-7.00 | yes |
| C | 2 | 1.117 | 638.1 | 786,010 | 0.294 | 0.160 | 0.00-7.00 | yes |
| C | 3 | 1.160 | 778.5 | 1,084,150 | 0.289 | 0.134 | 0.00-7.00 | yes |

| | Ta [s] | Tb [s] | comp. time [s] | source |
| --- | --- | --- | --- | --- |
| Paper (30 runs, Xeon Gold 6252, 1 core) | 1.10 +- 0.13 | 0.96 | 14.92 | Table II, Forest 0 |
| Ours, 8 valid runs | 1.057 +- 0.058 | 0.979 | 93-779 (median 242) | demo sets A, B, C |
| Racing with obstacles, paper | 7.10 +- 0.06 | 7.01 | 734.65 | Table IV |
| Racing, ours | - | - | - | 2 attempts, both ended by upstream `exit(1)` |

Final image, set C:

```
[demo] run  T[s]   comp[s]  iters     goal_err[m]  max_gate_err[m]  min_esdf[m]  thrust[N] min/max  ok
[demo] 1     1.041   744.06   1152381    0.300        0.000            0.192       0.00/7.00  yes
[demo] 2     1.117   638.13    786010    0.294        0.000            0.160       0.00/7.00  yes
[demo] 3     1.160   778.53   1084150    0.289        0.000            0.134       0.00/7.00  yes
[demo] ours : Ta = 1.106 +- 0.049 s, Tb = 1.041 s over 3 runs
[demo] paper: Ta = 1.10 +- 0.13 s, Tb = 0.96 s, comp. time 14.92 s (Table II, Forest case 0)
[demo] mean T within +-20% of paper Ta [0.880, 1.320]: True
[demo] RESULT: PASS
```

The durations agree with the paper (mean 4 % below Ta, best 2 % above Tb), and the trajectories respect the
motor limits (thrusts saturate at 0 and 7 N, a bang-bang solution) and keep at least 0.12 m from obstacles in the
ESDF map. Computation time is 6-52x the paper's. The number of iterations until 2e5 iterations pass without
improvement varies between 0.28 and 1.15 million, which explains much of the spread; the remaining gap is
presumably the slower shared host CPU and the missing `-march=native` (not measured separately).

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/uzh-rpg__sb_min_time_quadrotor_planning.git
cd uzh-rpg__sb_min_time_quadrotor_planning
docker build --progress=plain -t osrr/uzh-rpg__sb_min_time_quadrotor_planning:demo .
docker run --rm --cpus=3 osrr/uzh-rpg__sb_min_time_quadrotor_planning:demo
# keep the outputs (directory must be writable by the container user):
mkdir -p <out> && chmod 777 <out>
docker run --rm --cpus=3 -e OUT_DIR=/out -v <out>:/out osrr/uzh-rpg__sb_min_time_quadrotor_planning:demo
# racing track of Table IV (did not complete here, see notes):
docker run --rm --cpus=3 -e SCENARIO=racing -e RUNS=1 -e TIME_LIMIT=1500 osrr/uzh-rpg__sb_min_time_quadrotor_planning:demo
```

On a host whose default Docker runtime is `nvidia`, add `-e NVIDIA_VISIBLE_DEVICES=void`; no GPU is used. Each
Forest run takes 1.5-13 min on our shared host, the build about 15 min (5 min of it for the ESDF maps).

## Limitations / notes

- Only Forest test case 0 of Table II was reproduced, with 9 runs instead of 30. The other 11 Table II cases need
  start/goal positions that the paper does not list (only the case-0 positions are in the repo), Table III uses
  randomly generated column maps that are not in the repo, and the Office map was not generated.
- Racing (Table IV) was not reproduced: both attempts ended in `exit(1)` calls left in the upstream code
  (`include/topological_prm.hpp:1221-1222` when shortening a path fails, `src/sst.cpp:2530-2533` when a propagated
  state exceeds the body-rate limit, marked "DEBUG part, remove later"). These are random events; more attempts
  might succeed. Also, `sampling_pos_min_max` in `sst.yaml` is +-7 m while the arena gates reach x = 9.2 m; whether
  the arena block needs other sampling bounds is not documented (not checked).
- One Forest run of nine (set B, run 3) printed a solution but wrote no trajectory and no results line; the cause
  was not captured. The demo now reports any planner exit status other than 1.
- The planner seeds its RNG with the wall clock, so runs cannot be repeated exactly; the demo waits 1 s between runs.
- Goal errors are close to 0.3 m because the planner accepts the goal at `pos_tolerance_diameter: 0.6`; the end
  velocity is not enforced (`enforce_end_velocity: False`), so the drone flies through the goal at about 20 m/s,
  as in the repo's configuration.
- ESDF clearance is checked on the dense trajectory points with a nearest-voxel lookup (0.05 m voxels), not on the
  continuous trajectory.
- Built without `-march=native` for portability; this may account for part of the computation-time gap.

## Reviewer note (2026-12-21)

Checked: the logs of demo sets A and C print `RESULT: PASS`, set B `RESULT: FAIL` (one run left no output), and both racing logs `RESULT: FAIL`. The two `exit(1)` calls are as quoted: `include/topological_prm.hpp:1220-1222` ("no point added to shortened path after collision") and `src/sst.cpp:2530-2533` ("out of drone limits").

The result stays `partial`: one of the twelve Table II cases (Forest case 0) was run, 9 runs instead of 30, with a stopping rule passed by flag (2e5) that differs from the repo's `sst.yaml` (2e6), and computation 6–52× slower than the paper on a different CPU; Racing (Table IV) ended twice in the upstream `exit(1)` calls; the other cases were not run.
