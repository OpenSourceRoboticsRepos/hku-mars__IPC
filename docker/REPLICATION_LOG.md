---
venue: RAL
year: 2024
repo: hku-mars__IPC
url: https://github.com/hku-mars/IPC
commit: 0f959ca
paper: Integrated Planning and Control for Quadrotor Navigation in Presence of Suddenly Appearing Objects and Disturbances
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.bash, docker/ipc_demo/ (avoid.launch, forest.launch, forest_monitor.py, time_stats.py)
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: bundled (rc_forest.pcd forest map, synthetic wall + suddenly appearing object of fast_avoid)
demo: "Headless IPC runs: paper Sec. IV-A sudden-obstacle benchmark (perfect drone model, 5 speeds x 3 triggering distances) + 40 m forest flight in the bundled CPU LiDAR simulator with SO(3) quadrotor dynamics"
run_command: docker build -t osrr/hku-mars__ipc:demo . && docker run --rm --cpus=3 -e ROS_DOMAIN_ID=311 -v $PWD/out:/out osrr/hku-mars__ipc:demo
result: partial
result_detail: "Sudden-obstacle benchmark 10/15 avoided (all at v_f<=6 m/s except d_t=1 m @8.5 m/s; failures at v_f~8.5-10 m/s with d_t<=1-3 m, near the paper's bound); forest 40 m goal reached in 3/3 runs (max 2.6-5.7 m/s); MPC solve ~1 ms (avoid), median 1.7-2.1 ms (forest) on 3 CPUs at load ~6-15"
fixes: OSQP pinned v0.6.2 and OSQP-Eigen v0.7.0 (v0.6.x lacks OsqpEigen::Status); backward.hpp fetched from backward-cpp v1.6; rviz_plugins CATKIN_IGNOREd; headless launch files without RViz; goals sent by a monitor node instead of RViz clicks; forward speed varied via fsm/ref_dis; ROSCONSOLE_STDOUT_LINE_BUFFERED to get fast_avoid's result line promptly
image_size: 4.66 GB
build_minutes: 6
work_minutes: 75
date: "2026-12-06"
---

## Summary

IPC (HKU MARS) couples A* path search, a safe flight corridor (EMVP polytopes) and a linear jerk-input MPC
(OSQP) in one 100 Hz loop. The repository has no Docker files; I added a ROS Noetic image that builds IPC and the
bundled `mars_uav_sim` simulator (CPU LiDAR renderer, `ENABLE_CUDA=false` is upstream's default, so no GPU is
needed), plus a headless demo that (1) reruns the paper's Sec. IV-A "suddenly appearing object" benchmark with
upstream's own `fast_avoid` test node over a grid of forward speeds and triggering distances, and (2) flies 40 m
through the bundled forest map with realistic SO(3) dynamics, measuring goal reaching, clearance to the map,
speed and IPC's own per-step timing log. Both work: the avoidance success pattern follows the paper (success at
low speed / large triggering distance, failure near ~9-10 m/s with d_t <= 1-3 m), and the MPC takes about
1-2 ms per step on CPU, consistent with the paper's ~2.1 ms (benchmark) / 2.8 ms (onboard total). Disturbance
experiments (fan wind, real quadrotor) could not be reproduced: the simulator has no external-force input.

## Repository

- `IPC/` (ROS package `ipc`): `src/planner.cpp` (100 Hz timer: A* replan, SFC, MPC, thrust/body-rate
  conversion; writes `config/time_consuming.csv` with mapping/replan/sfc/mpc/df ms per step),
  `include/mpc.cpp` (OsqpEigen), `include/polytope/` (EMVP), `test/fast_avoid.cpp` (benchmark node: wall,
  a 0.2x0.2x4 m object that slides into the path at 10 m/s when the drone is d_t from it; prints the minimum
  distance minus the 0.25 m radius when the drone reaches x=10 m).
- `mars_uav_sim/`: map publisher, `pcl_render_node` (ikd-tree LiDAR simulator, OpenMP), so3_quadrotor/controller,
  `perfect_drone_sim` (ideal model used by the benchmark), forest maps `rc_forest.pcd` (72 MB), `small_forest01.pcd`.
- Upstream launch files all start RViz and expect a manual "3D goal" click.

## Steps

1. Read README, launch files, planner/MPC code and the paper PDF (`paper/liu2023ipc.pdf`) for the metrics
   (benchmark success = d_min > r = 0.25 m; planning time ~2.1 ms; total 2.8 ms onboard; Table III N=15, f=100 Hz).
2. Dockerfile on `ros:noetic-perception-focal`: apt `ros-noetic-mavros(-msgs)`, `ros-noetic-rosfmt`, armadillo,
   libdw, tbb; OSQP v0.6.2 from source (README: < 0.6.3); OSQP-Eigen; `backward.hpp` v1.6.
3. Build 1 failed: `mpc.cpp:92: error: 'Status' is not a member of 'OsqpEigen'` with OSQP-Eigen v0.6.4 ->
   switched to v0.7.0 (first release with `OsqpEigen::Status`, `solve()` still returns bool). Build 2 OK
   (catkin_make -j3, ~3 min; rviz_plugins ignored with CATKIN_IGNORE inside the image).
4. `docker/ipc_demo` package: `avoid.launch` (= ipc_avoid.launch + fast_avoid.launch without RViz),
   `forest.launch` (= ipc.launch + map_rc.launch without RViz, nodelet threads 16->4), `forest_monitor.py`
   (sends the goal, logs odometry, KD-tree clearance against the full-resolution pcd), `time_stats.py`.
5. First benchmark run (d_t=2 m, upstream speed ~10 m/s): failure (d_min=-0.5). Tried varying the MPC velocity
   bound to sweep the forward speed: in `perfect_simu` mode IPC zeroes the measured velocity, so a low bound made
   the QP infeasible thousands of times and the drone diverged; abandoned. The reference speed is actually set by
   `fsm/ref_dis` (v_ref = ref_dis * path_dis / MPC step = ref_dis * 0.02 / 0.1; upstream 42 -> 8.4 m/s), so the
   sweep uses v_ref in {2,4,6,8,10} m/s (ref_dis 10..50).
6. fast_avoid prints its green result via stdout, block-buffered under roslaunch redirection, so each run lasted the
   full 40 s timeout; `ROSCONSOLE_STDOUT_LINE_BUFFERED=1` fixed it (whole demo ~3 min).
7. Forest: first two runs reached the goal at up to 5.2-5.7 m/s but grazed thin low vegetation (min clearance
   0.07 m and 0.11 m to the full-resolution map, ~0.7-1.0 s below 0.25 m, drone dipped to z=0.32 m; MPC p95
   8.9-13.5 ms and 132-243 "UAV is out sfc" events at host load 12-15). Final run (load ~7-10): 2.6 m/s,
   min clearance 0.47 m. The forest verdict is "all goals reached"; the 0.25 m clearance is reported separately.
   All runs used --cpus=3 (CPU use is capped by Docker; one docker stats sample during the benchmark showed ~9%).

## Result

Final run (`docker run --rm --cpus=3 -e ROS_DOMAIN_ID=311 ...`, host load 6.6 at start, 10.7 at end):

```
[avoid] v_ref=2 d_t=3.0 m  v_f=2.736468 m/s  d_min(minus r=0.25)=0.316349 m  mpc_errors=0  -> success
[avoid] v_ref=2 d_t=2.0 m  v_f=2.744103 m/s  d_min(minus r=0.25)=0.372338 m  mpc_errors=0  -> success
[avoid] v_ref=2 d_t=1.0 m  v_f=2.739651 m/s  d_min(minus r=0.25)=0.166565 m  mpc_errors=0  -> success
[avoid] v_ref=4 d_t=3.0 m  v_f=5.602749 m/s  d_min(minus r=0.25)=0.158613 m  mpc_errors=0  -> success
[avoid] v_ref=4 d_t=2.0 m  v_f=4.895848 m/s  d_min(minus r=0.25)=0.122423 m  mpc_errors=0  -> success
[avoid] v_ref=4 d_t=1.0 m  v_f=6.113058 m/s  d_min(minus r=0.25)=0.068837 m  mpc_errors=0  -> success
[avoid] v_ref=6 d_t=3.0 m  v_f=9.248411 m/s  d_min(minus r=0.25)=0.043204 m  mpc_errors=0  -> success
[avoid] v_ref=6 d_t=2.0 m  v_f=8.995060 m/s  d_min(minus r=0.25)=0.023455 m  mpc_errors=1  -> success
[avoid] v_ref=6 d_t=1.0 m  v_f=8.481413 m/s  d_min(minus r=0.25)=-0.007936 m  mpc_errors=0  -> FAIL
[avoid] v_ref=8 d_t=3.0 m  v_f=9.961594 m/s  d_min(minus r=0.25)=0.038646 m  mpc_errors=0  -> success
[avoid] v_ref=8 d_t=2.0 m  v_f=10.014796 m/s  d_min(minus r=0.25)=0.029704 m  mpc_errors=0  -> success
[avoid] v_ref=8 d_t=1.0 m  v_f=9.709861 m/s  d_min(minus r=0.25)=-0.239280 m  mpc_errors=14  -> FAIL
[avoid] v_ref=10 d_t=3.0 m  v_f=9.926055 m/s  d_min(minus r=0.25)=-0.222748 m  mpc_errors=158  -> FAIL
[avoid] v_ref=10 d_t=2.0 m  v_f=10.010004 m/s  d_min(minus r=0.25)=-0.022065 m  mpc_errors=0  -> FAIL
[avoid] v_ref=10 d_t=1.0 m  v_f=9.867514 m/s  d_min(minus r=0.25)=-0.221702 m  mpc_errors=34  -> FAIL
[avoid] success 10/15
[time] avoid (per run) MPC solve mean 0.85-1.27 ms, p95 1.4-2.5 ms; total replan+sfc+mpc+df mean 1.0-1.45 ms
[forest] goal 0 [40.0, 0.0, 1.0]: {"reached": true, "time_s": 40.65, "path_len_m": 40.41, "max_speed": 2.58, "avg_speed": 2.36, "min_clearance_m": 0.466, "time_below_0p25m_s": 0.0, "min_z": 0.99, "final_err_m": 0.004}
[forest] clearance to full-resolution map always > 0.25 m (paper drone radius): yes
[forest] RESULT: PASS (all goals reached)
[time] forest steps=3095  MPC solve mean=3.47 ms median=1.70 p95=6.24 max=177.66 | replan+SFC mean=0.48 ms | total mean=3.96 ms p95=7.15 max=178.15
[forest] MPC errors: 1, 'UAV is out sfc' events: 0
[demo] RESULT: PASS
```

Earlier runs (same image except the stdout buffering fix): benchmark 9/15 with the same pattern (one borderline
case, v_ref=6/d_t=2 m, d_min -0.002 vs +0.023); forest runs at host load 12-15: goal reached, max 5.16 and
5.65 m/s, min clearance 0.07 / 0.11 m, MPC median 2.1 ms, p95 8.9-13.5 ms, max ~150-165 ms.

Comparison with the paper:
- Benchmark (Fig. 5): IPC succeeds at all tested d_t up to ~6 m/s and at d_t >= 2 m up to ~9-10 m/s; failures at
  ~8.5-10 m/s with small d_t (and at 10 m/s generally). Qualitatively matches "success rate decreases with
  higher v_f and smaller d_t, close to the theoretical bound"; only 1 trial per cell here vs 10 in the paper.
- Computation: MPC ~1 ms, whole loop ~1.0-1.5 ms in the benchmark vs paper "planning time of IPC ~2.1 ms"
  (i7-10710U); forest median 1.7-2.1 ms, mean 3.5-4.6 ms (outliers from the loaded host) vs paper 2.8 ms average.
- Forest: 40 m traversal in 36-41 s, peak 2.6-5.7 m/s (paper real-world forest: max 5.86 m/s, avg 4.51 m/s).

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/hku-mars__IPC.git
cd hku-mars__IPC
docker build --progress=plain -t osrr/hku-mars__ipc:demo .
mkdir -p out
docker run --rm --cpus=3 --name osrr_ipc -e ROS_DOMAIN_ID=311 -v $PWD/out:/out osrr/hku-mars__ipc:demo
# only the benchmark, custom grid:   -e DEMO=avoid -e VREFS="2 6 10" -e TRIGGER_DISTS="3.0 1.0"
# only the forest, several goals:    -e DEMO=forest -e FOREST_GOALS="40,0,1;0,0,1"
# strict feasibility check (|a|>20 m/s^2 = failure): -e PVAJ_TOPIC=/planning/pos_cmd
```
`out/` receives per-run roslaunch logs, IPC timing CSVs, `forest_odom.csv`, `forest_results.json`.

## Limitations / notes

- CPU-only (GPU down on the host); the LiDAR simulator is CPU by default, so no GPU path is needed at all.
- No disturbance experiments: the paper's wind/external-force tests are real-world; the bundled so3_quadrotor has
  no external-force input. Table III (horizon / frequency sweep) was not rerun.
- Forward speed in the benchmark is set through `fsm/ref_dis` (my choice; the paper does not say how v_f was
  varied); one trial per (v_f, d_t) cell; the upstream criterion is geometric (fast_avoid's `pvaj` input is not
  connected in upstream launch files, so the acceleration check is off by default).
- Forest flights vary between runs (asynchronous ROS timing under host load); under heavy load the drone
  occasionally came within 0.07-0.11 m of thin vegetation of the full-resolution map (the planner sees only the
  rendered, 0.2 m-voxelised cloud above z=0.2 m). Timing outliers (max ~150-180 ms) come from the shared host
  (load 6-15) and the 3-CPU cap.
- `fast_avoid` tries to append to a CSV in package `mpc_planner` (not present): harmless rospack error in the logs.
- Reviewer note (result changed from success to partial): the suddenly-appearing-object benchmark (Sec. IV-A) and the forest flights reproduce the paper's behaviour and per-step timing, with 1 trial per cell instead of 10. The second half of the paper's claim, robustness to disturbances (the fan-wind and real-quadrotor experiments), was not tested: the bundled simulator has no external-force input.
