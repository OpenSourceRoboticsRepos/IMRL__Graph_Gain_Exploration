---
venue: RAL
year: 2023
repo: IMRL__Graph_Gain_Exploration
url: https://github.com/IMRL/Graph_Gain_Exploration
commit: b28bcf5
paper: Concave-Hull Induced Graph-Gain for Fast and Robust Robotic Exploration
languages: C++, C (LKH)
ros: ROS 1 Noetic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/system_headless.launch, docker/local_planner_sim.launch, docker/lidar.urdf.xacro, docker/camera_dummy.sdf, docker/graph_gain_headless.launch, docker/gt_keyframes.py, docker/twist_to_stamped.py, docker/metrics.py
base_image: osrf/ros:noetic-desktop-full
gpu_required: "no"
data: downloaded CMU development environment models (Google Drive zip, ~460 MB; garage + indoor kept)
demo: headless gzserver + bundled CMU development environment; graph-gain planner (dsvplanner + LidarAtlas chunk map, ground-truth keyframes instead of LeGO-LOAM) explores garage/indoor; prints explored volume, distance and planning time over time
run_command: docker build --network=host --progress=plain -t osrr/imrl__graph_gain_exploration:demo . && docker run --rm --cpus=3 --name osrr_ggexp -e ROS_DOMAIN_ID=346 [-e WORLD=indoor] osrr/imrl__graph_gain_exploration:demo
result: partial
result_detail: "Pipeline builds and runs headless in sim (adapted from the real-robot launch), but exploration does not complete: garage 600 s cap 4992 m3 / 922 m (8.3 m3/s; DSVP same setup 17 990 m3 at 600 s), indoor stopped at 1082 s with 1873 m3 (DSVP completed 4256 m3 in 605 s); robot oscillates locally and the exploration node hangs waiting on the graph planner; planning 118-206 ms/iteration vs DSVP 345-398 ms"
fixes: LeGO-LOAM replaced by a ground-truth keyframe feeder (/points_indexed, /global_poses) for simulation; message headers generated before the parallel catkin build (chunkmap lacks the dependency); Twist->TwistStamped relay (bundled pathFollower publishes Twist, vehicleSimulator expects TwistStamped); CMU simulation local-planner parameters instead of the bundled real-robot tuning (0.5 m/s, maxAccel 0.1); 32-beam HDL-32E lidar with 1800 samples instead of the 16-beam 350-sample VLP-16; headless launch without RViz/camera; environment zip via current Google Drive id with confirm=t; author debug-file directories created
image_size: 4.8 GB
build_minutes: 6
work_minutes: 150
date: "2026-12-07"
---

## Summary

The repository is the authors' whole ROS 1 workspace for a real robot: modified LeGO-LOAM, then LidarAtlas
(2.5D "chunk map" + virtual scan), then a modified DSVP planner with the concave-hull "graph gain", an LKH TSP
solver, and a copy of the CMU development environment re-tuned for their robot. There is no simulation launch for
the graph-gain planner. I built everything except LeGO-LOAM in Docker (Noetic, CPU only, -j3, about 4 min of
catkin). I ran it headless in the bundled CMU simulator (garage and indoor; the arXiv version of the paper uses the
indoor environment). To do that I replaced LeGO-LOAM with a ground-truth keyframe feeder and fixed three
sim/real-robot mismatches (cmd_vel message type, local-planner tuning, lidar model).

The planner runs, builds the chunk map, plans at 118 to 206 ms per iteration (DSVP in the same setup: 345 to
398 ms) and drives the robot. It never completed an exploration. The robot often oscillates back and forth inside an
area of 10 to 25 m while the explored volume stays flat. In both long runs the authors' exploration interface node
then stopped planning: it waits on the graph planner while the robot jitters near an unreachable goal. Its give-up
counter was raised from 200 (20 s) to 9999 and is reset whenever the robot moves. Explored volume after 600 s in
garage was 4992 m3, against 17 990 m3 for DSVP in the same simulator. Indoor reached 1873 m3, against DSVP's
completed 4256 m3 in 605 s. The paper's claim (more robust and faster than DSVP) is therefore not reproduced in
this simulation adaptation. The cause could be the adaptation (ground-truth keyframes instead of LeGO-LOAM, simulated
sensor) or the published code (real-robot tuning, interface changes). I could not separate the two within the time
box. Result: partial.

## Repository

- `graph_gain_exploration/src/dsvplanner/*`: DSVP fork. `drrt.cpp` adds `graphGain_concave`, the concave hull
  (`include/concave2d`, delaunator), virtual-scan-limited polar sampling (`scanPolar`/`samplePolar`) and a TSP over
  frontiers. The octomap is replaced by a `ChunkMapClient` (`/chunkmap` services). The planner syncs
  `/state_estimation_at_scan` with `/virtual_scan` (ApproximateTime). It still contains debug writes to
  `/home/szz/...`.
- `dsvp_launch/src/exploration.cpp`: DSVP interface. It publishes `/next_submap` after relocation; goal-reached
  distance 0.2 m; graph-planner give-up counter 9999 (DSVP: 200).
- `LidarAtlas`: ground segmentation on a 1800-column range image per keyframe, multi-layer occupancy chunk map,
  virtual scan. It needs `/points_indexed` (frame_id `"submap:keyframe"`) and `/global_poses`.
- `LeGO-LOAM` (32-beam lidar hard-coded, GTSAM, LidarIris), `chunkmap*`, `lkh_tsp_solver`, `static_map_server`,
  `localization`, `ogm_sender`, `way_point_sender`.
- `autonomous_exploration_development_environment`: CMU environment copy. Differences from upstream noetic: local
  planner 0.5 m/s, maxAccel 0.1, 1.0 m footprint; pathFollower publishes `geometry_msgs/Twist`; terrain_analysis merges
  `/chunkmap_terrain_map`; the environment download script points to an older Google Drive file.
- README usage: real robot only (`system_real_robot.launch`, `lidar_atlas run.launch`, `chunkmap_terrain_node`,
  `dsvp.launch`). No Dockerfile, no tests, no simulation instructions.

## Steps

1. Read the README, launch files and sources. Diffed the bundled planner against DSVP (IROS 2021 replication) and the
   bundled development environment against CMU noetic (ICRA 2022 replication). The RA-L version is closed access.
   I used the arXiv preprint (2204.10698): indoor-corridors CMU environment; graph gain takes 38.4% of the gain
   computation time of DSVP's unknown gain. It reports no exploration-efficiency table.
2. Dockerfile `FROM osrf/ros:noetic-desktop-full`. It adds octomap, glog/gflags, msgpack, yaml-cpp and
   laser_geometry, downloads the CMU environment zip (current Google Drive id, `confirm=t`, garage + indoor), copies
   every package except LeGO-LOAM, the RViz plugins and ps3joy, and builds with -j3.
   - First build: `chunkmap_msgs/GetChunkMapInfo.h: No such file or directory` (chunkmap has no dependency on
     the message generation). Fix: generate the message headers first, then the full catkin_make (about 3.5 min).
3. Simulation adaptation (all in `docker/`):
   - `system_headless.launch`: the development environment without RViz, joystick and camera sensor (camera placeholder
     model), gzserver only.
   - The bundled pathFollower publishes `Twist` on `/cmd_vel`, and vehicleSimulator subscribes `TwistStamped`, so the
     vehicle would never move. The pathFollower output is remapped to `/cmd_vel_twist` and relayed
     (`twist_to_stamped.py`).
   - `local_planner_sim.launch`: CMU simulation parameters (2 m/s, maxAccel 2.5), the setting used for the
     DSVP/TARE runs, instead of the bundled real-robot tuning.
   - `gt_keyframes.py`: replaces LeGO-LOAM. It publishes `/sensor_scan` keyframes (sensor frame, every 0.5 m / 15 deg)
     as `/points_indexed` with frame_id `submap:k`, and the ground-truth `/state_estimation_at_scan` poses as
     `/global_poses`. It switches submap on `/next_submap`. Stamps are kept so the virtual scan syncs with the
     odometry.
   - `graph_gain_headless.launch`: LidarAtlas (parameters of `LidarAtlas/launch/run.launch`), chunkmap_terrain,
     dsvplanner, exploration and graph_planner. Parameters come from the per-environment DSVP files (the paper uses
     DSVP's defaults) plus the graph-gain topics of `config/exploration.yaml`.
4. First run (garage, simulator default VLP-16 with 350 samples/rev): the vehicle moved, but explored volume stalled
   at about 2500 m3 while it oscillated between y = 24 and 48 m. The virtual scan had 1615 of 1800 bins at "free 15
   m", because most range-image columns were empty. Second run with 1800 samples: same oscillation (4199 m3 at 300
   s). The 16-beam +-15 deg sensor hits the ground only on sparse rings from 2.8 m outwards, and LidarAtlas builds the
   map from ground segmentation. So I switched to a simulated HDL-32E (32 beams, -30.67..+10.67 deg, 1800 samples),
   which matches the authors' LeGO-LOAM configuration (N_SCAN=32, 41.33 deg). Volume at 120 s improved (4094
   against 2513 m3), but the local oscillation remained.
5. Long runs with the HDL-32E: indoor (TIMEOUT 1800) and garage (TIMEOUT 600). See Result.

## Result

Host load (uptime) 11 to 17 during the indoor run and 6 to 12 during garage, with other replications in parallel.
The container used 1.3 to 2 cores. Gazebo ran at about 0.6 to 0.8x real time (garage: 600 sim s in 1112 s wall).

| Run | Ended | Sim time (s) | Distance (m) | Explored vol. (m3) | m3/s | Planning time / iteration |
|---|---|---|---|---|---|---|
| Graph gain, garage | TIMEOUT 600 (last planning iteration at t~350 s) | 600.7 | 921.6 | 4992 | 8.3 | 118 ms (123 it.) |
| Graph gain, indoor | stopped by me at t=1082 s (no planning after t~804 s) | 1081.6 | 1492.5 | 1873 | 1.7 | 206 ms (204 it.) |
| DSVP, garage (IROS 2021 replication, same simulator) | completed | 2330.6 | 4149.9 | 37 715 (17 990 at 600 s) | 16.2 | 345 ms |
| DSVP, indoor (same) | completed | 604.8 | 1046.7 | 4256 | 7.0 | 398 ms |
| TARE (ICRA 2022 replication) garage / indoor | completed | 2294 / 681 | 4314 / 1233 | 41 972 / 5282 | 18.3 / 7.8 | 258 / 331 ms |

Explored volume vs time (m3), graph gain vs DSVP:
- indoor: 60 s 913 vs 1613; 120 s 1249 vs 2052; 300 s 1444 vs 2900; 600 s 1688 vs 4254 (DSVP done); 800 s 1818.
- garage: 120 s 4094 vs 5646; 300 s 4885 vs 8397; 600 s 4992 vs 17 990. The vehicle never left the ground floor
  (max z 1.8 m; DSVP climbed to the upper floors).

Run output (garage, default command with TIMEOUT=600):
```
[demo] Graph-gain exploration world=garage speed=2.0m/s lidar=hdl32 samples=1800 timeout=600s ROS_MASTER_URI=http://localhost:11646 GAZEBO_MASTER_URI=http://localhost:11746
[demo] simulation stack up (gzserver, vehicleSimulator, localPlanner, terrainAnalysis, visualizationTools)
[metrics] t=61s dist=109.9m explored_volume=2694m3 planner_runtime=108ms
[metrics] t=121s dist=216.5m explored_volume=4094m3 planner_runtime=129ms
[metrics] t=181s dist=312.5m explored_volume=4674m3 planner_runtime=81ms
[metrics] t=301s dist=523.2m explored_volume=4885m3 planner_runtime=145ms
[metrics] t=421s dist=701.6m explored_volume=4990m3 planner_runtime=202ms
[metrics] t=601s dist=921.6m explored_volume=4992m3 planner_runtime=202ms
[metrics] FINAL t=600.7s dist=921.6m explored_volume=4992m3 efficiency=8.3m3/s mean_planner_runtime=154ms (n=126)
[planner] planning iterations: 128
[planner] submap switches: 0
[demo] wall time 1112s, status: timeout, host load: 7.20 6.38 8.53
[demo] RESULT: PARTIAL (timeout before completion)
```
Indoor (progress lines; I ended the run with the stop file at t=1082 s, so run_demo.sh's status is "stopped"):
```
[metrics] t=61s dist=88.1m explored_volume=913m3 planner_runtime=136ms
[metrics] t=301s dist=429.6m explored_volume=1444m3 planner_runtime=376ms
[metrics] t=601s dist=894.8m explored_volume=1688m3 planner_runtime=584ms
[metrics] t=901s dist=1283.9m explored_volume=1863m3 planner_runtime=1255ms
[metrics] t=1021s dist=1425.8m explored_volume=1868m3 planner_runtime=1255ms
planner.log (last lines): Planning iteration 262 / Relocation Stage / ... Total plan lasted 0.130783   (nothing after t~804 s)
trajectory 985..1058 s: x 19.1..21.4, y -6.5..-5.9 (jittering in place)
```

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/IMRL__Graph_Gain_Exploration.git
cd IMRL__Graph_Gain_Exploration
docker build --network=host --progress=plain -t osrr/imrl__graph_gain_exploration:demo .
mkdir -p out_garage out_indoor
docker run --rm --cpus=3 --name osrr_ggexp -e ROS_DOMAIN_ID=346 -e TIMEOUT=600 -v $PWD/out_garage:/tmp/demo osrr/imrl__graph_gain_exploration:demo
docker run --rm --cpus=3 --name osrr_ggexp -e ROS_DOMAIN_ID=346 -e WORLD=indoor -e TIMEOUT=1800 -v $PWD/out_indoor:/tmp/demo osrr/imrl__graph_gain_exploration:demo
# options: LIDAR=vlp16 LIDAR_SAMPLES=350 (development-environment sensor), SPEED=0.5 (authors' robot), KF_DIST/KF_YAW
# stop a run early (keeps FINAL line): docker exec osrr_ggexp touch /tmp/demo/stop
```
Output files: curve.csv (time, distance, volume), metrics/trajectory files of visualizationTools, planner.log,
keyframes.log. Build logs, run logs and outputs of this replication are in
/data/ecervera/replication_scratch/IMRL__Graph_Gain_Exploration (build*.log, run_garage.log, out_test*/,
out_indoor/, out_garage/, paper.pdf = arXiv preprint).

## Limitations / notes

- Adaptation, not the authors' setup. The README only covers the real robot. In simulation, LeGO-LOAM (32-beam
  hard-coded, GTSAM, loop closure) is replaced by ground-truth keyframes. The lidar is a simulated HDL-32E rather
  than the development environment's VLP-16. The local planner uses the CMU simulation tuning (2 m/s). Any of these
  can change the planner's behaviour. The authors' own simulation setup is not published.
- The exploration interface stalls in the published code. `exploration.cpp` waits while `gp_in_progress` with a
  give-up counter of 9999 x 0.1 s that resets whenever the robot moves (DSVP: 200). When the graph planner cannot
  reach a goal and the robot jitters, planning stops (garage after about 350 s, indoor after about 804 s). The
  stall rule of metrics.py (< 10 m in 300 s) does not fire because the jitter keeps adding distance. I did not
  modify upstream code to work around it.
- Local oscillation: in all runs the robot often drove back and forth along a 10 to 25 m segment, gaining no
  volume, for minutes. I did not find the cause. Candidates: graph gain staying high where the chunk map leaves
  cells unobserved; the virtual-scan-limited sampling; the planner root only updating at keyframes (as with
  LeGO-LOAM).
- Planning time: 118 to 206 ms per iteration against 345 to 398 ms for DSVP in the same simulator (different
  hosts/loads; the planner differs in more than the gain function). The planner's own "Computing gain" timer reads
  0.9 to 14 ms, but DSVP computes gain inside RRT generation, so the 38.4% gain-time ratio of the preprint cannot be
  isolated from these logs.
- Exploration efficiency is far below DSVP and TARE in the same simulator. This does not test the paper's claim
  fairly, because of the adaptation above. Volume numbers with the HDL-32E (+10.67 deg up) and the VLP-16 (+15 deg)
  are not strictly comparable either, since visualizationTools counts what the lidar sees.
- One run per environment; host loaded (load 6 to 17); Gazebo below real time. CPU only (GPU down); no GPU needed.
- Not run: real-robot pipeline (LeGO-LOAM, static_map_server, localization), campus/tunnel/forest environments,
  DSVP/TARE baselines (numbers taken from the earlier replications in the same simulator).
