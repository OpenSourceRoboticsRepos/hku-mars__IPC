# CLAUDE.md

## What this is
IPC (Liu, Ren, Zhang, RAL 2023/2024): Integrated Planning and Control for quadrotors. A single 100 Hz loop
builds a local A* path on a LiDAR point cloud, inflates a safe flight corridor (SFC, polytopes via EMVP) around it,
and solves a linear MPC (jerk input, OSQP) with the SFC as hard constraints; the MPC output is converted directly
to body rates + thrust (or a PVA position command in simulation). Bundled `mars_uav_sim` provides a LiDAR
simulator (CPU ikd-tree renderer by default, CUDA optional), SO(3) quadrotor dynamics/controller and an ideal
"perfect" drone model.

## Layout
- `IPC/` ROS 1 package `ipc`: `src/planner.{h,cpp}` (FSM, A* replan, SFC, timer loop, timing CSV
  `IPC/config/time_consuming.csv`), `include/mpc.cpp` (MPC via OsqpEigen), `include/local_astar.cpp`,
  `include/polytope/` (EMVP corridor), `test/fast_avoid.cpp` (paper Sec. IV-A sudden-obstacle benchmark node).
  Launch: `ipc.launch` (forest sim), `ipc_avoid.launch` + `fast_avoid.launch` (benchmark), `ipc_real.launch`.
  Configs: `config/param*.yaml`.
- `mars_uav_sim/` simulator packages (`test_interface/launch/map_rc.launch` = forest world `rc_forest.pcd`).
- `paper/liu2023ipc.pdf`.

## Build (native)
ROS Noetic, PCL, Eigen, rosfmt, mavros, OSQP < 0.6.3, OSQP-Eigen (needs `OsqpEigen::Status`, i.e. >= 0.7.0),
`backward.hpp`, libdw. `catkin_make` in a workspace containing this repo.

## Run (upstream, needs RViz)
`roslaunch ipc ipc.launch` + `roslaunch test_interface map_rc.launch`, click a 3D goal; or
`roslaunch ipc ipc_avoid.launch` + `roslaunch ipc fast_avoid.launch`.

## Docker (replication)
- `Dockerfile` (root): `ros:noetic-perception-focal` + OSQP v0.6.2 + OSQP-Eigen v0.7.0 + backward-cpp v1.6;
  builds the whole repo (rviz_plugins ignored) plus `docker/ipc_demo` (headless launch files, monitors).
- `docker/run_demo.bash` (default CMD): starts roscore on 11300+ROS_DOMAIN_ID, runs
  1) the sudden-obstacle benchmark (`ipc_demo/avoid.launch`) for TRIGGER_DISTS, parsing fast_avoid's
     `minimum distance` and `velocity now` lines, and 2) the forest flight (`ipc_demo/forest.launch`,
     `forest_monitor.py` sends goals, computes clearance to the map with a KD-tree, speed, path length).
  Per-step timing from IPC's own CSV is summarised by `ipc_demo/scripts/time_stats.py`.
- `docker build --progress=plain -t osrr/hku-mars__ipc:demo .`
- `docker run --rm --cpus=3 --name osrr_ipc -e ROS_DOMAIN_ID=311 -v $PWD/out:/out osrr/hku-mars__ipc:demo`
  Env: `DEMO=avoid|forest|all`, `TRIGGER_DISTS`, `VREFS` (reference speed via fsm/ref_dis), `FOREST_GOALS="x,y,z;x,y,z"`.
- CPU only; no GPU needed.
