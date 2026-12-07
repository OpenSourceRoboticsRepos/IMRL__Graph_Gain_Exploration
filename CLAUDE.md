# CLAUDE.md

## What this is

Graph Gain Exploration (Sun, Wu, Xu, Kong; RA-L 2023, "Concave-Hull Induced Graph-Gain for Fast and Robust Robotic
Exploration"; arXiv preprint 2204.10698 "Graph Gain: A Concave-Hull Based Volumetric Gain for Robotic Exploration").
It is a modified DSVP (Dual-Stage Viewpoint Planner) for ground robots. The volumetric gain of an RRT node is not
counted from unknown voxels of an octomap. It is computed from a concave hull around the RRT nodes and the
expansion-failure nodes (obstacle-collision / beyond-sliding-window), and the RRT sampling space is limited by a
"virtual scan". The map is a 2.5D multi-layer "chunk map" built by LidarAtlas from LeGO-LOAM keyframes. A TSP
(LKH) solver orders the frontiers.

The repository is a catkin workspace of ROS 1 (Noetic) packages:
- `graph_gain_exploration/src/dsvplanner/*`: the planner (`dsvplanner` node, `drrt.cpp` with `graphGain_concave`,
  `include/concave2d`), `dsvp_launch` (exploration interface node, configs), `graph_planner`, `graph_utils`,
  `misc_utils`, plus vendored `volumetric_mapping`, `minkindr(_ros)`, `kdtree`, `catkin_simple`.
- `LidarAtlas`: builds the chunk map (service `/chunkmap/*`) and publishes `/virtual_scan` from `/points_indexed` +
  `/global_poses` (keyframe clouds and poses; frame_id `"<submap>:<keyframe>"`).
- `chunkmap`, `chunkmap_msgs`: the chunk-map library and its ROS service/client. `chunkmap_terrain`: chunk map ->
  `/chunkmap_terrain_map` (merged into terrain_analysis). `static_map_server`, `localization`, `ogm_sender`,
  `way_point_sender`: real-robot helpers.
- `LeGO-LOAM`: modified LeGO-LOAM (32-beam lidar hard-coded in `include/utility.h`, GTSAM, LidarIris loop closure)
  that publishes `/points_indexed`, `/global_poses`, `/pose_with_cov`, and starts a new submap on `/next_submap`.
- `lkh_tsp_solver`: LKH TSP solver.
- `autonomous_exploration_development_environment`: a copy of the CMU development environment (noetic). It is tuned
  for the authors' real robot: local planner 0.5 m/s, maxAccel 0.1; pathFollower publishes `geometry_msgs/Twist` on
  `/cmd_vel` (the vehicle simulator expects `TwistStamped`); terrain_analysis also merges `/chunkmap_terrain_map`.

## Build (native, ROS 1 Noetic)

```
sudo apt install ros-noetic-octomap-ros ros-noetic-octomap-msgs libgoogle-glog-dev libgflags-dev libmsgpack-dev libyaml-cpp-dev libgtsam-dev
catkin_make chunkmap_msgs_generate_messages_cpp graph_utils_generate_messages_cpp graph_planner_generate_messages_cpp dsvplanner_generate_messages_cpp
catkin_make -DCMAKE_BUILD_TYPE=Release
```
`chunkmap` lacks a dependency on chunkmap_msgs' generated headers, so a parallel build fails unless the messages are
generated first. Remove `graph_gain_exploration/src/catkin_simple/test` (dummy packages foo/bar/baz).

## Run (README, real robot)

Lidar driver + robot base, then `roslaunch vehicle_simulator system_real_robot.launch`, `roslaunch lidar_atlas
run.launch`, `rosrun chunkmap_terrain chunkmap_terrain_node`, `roslaunch dsvp_launch dsvp.launch` (LeGO-LOAM is
started separately: `roslaunch lego_loam run.launch`). Configs: `dsvp_launch/config/exploration.yaml` (graph-gain
topics: `/virtual_scan`, `/state_estimation_at_scan`) and per-environment DSVP files `exploration_<env>.yaml`.

## Docker (replication, simulation)

- `Dockerfile`: `FROM osrf/ros:noetic-desktop-full`. It downloads the CMU environment models (Google Drive,
  garage + indoor) and builds every package except LeGO-LOAM, the RViz plugins and ps3joy (-j3, about 4 min).
- `docker/run_demo.sh` (entrypoint): roscore on 11300+ROS_DOMAIN_ID, Gazebo master on 11400+ROS_DOMAIN_ID.
  1. `docker/system_headless.launch`: the development environment headless (gzserver, no RViz, no camera sensor).
     It uses the CMU simulation local planner parameters (`docker/local_planner_sim.launch`, 2 m/s) and a 32-beam
     HDL-32E lidar with 1800 samples (`docker/lidar.urdf.xacro`; LIDAR=vlp16 gives the environment's default sensor).
  2. `docker/twist_to_stamped.py`: relays the bundled pathFollower's Twist (`/cmd_vel_twist`) to TwistStamped `/cmd_vel`.
  3. `docker/gt_keyframes.py`: stands in for LeGO-LOAM in simulation. It publishes `/points_indexed` and
     `/global_poses` from `/sensor_scan` + `/state_estimation_at_scan` (ground truth), with a keyframe every 0.5 m /
     15 deg, and starts a new submap on `/next_submap`.
  4. `docker/graph_gain_headless.launch`: LidarAtlas, chunkmap_terrain, dsvplanner, exploration and graph_planner
     (no RViz), with `exploration_<world>.yaml` + the graph-gain topics.
  5. `docker/metrics.py`: explored volume / distance / time from the environment's visualizationTools and the
     planner's `/runtime`. It stops on "Exploration completed", on a stall (< 10 m in 300 s) or at TIMEOUT, and
     prints `[demo] RESULT: PASS|PARTIAL|FAIL`.
- `docker build --network=host --progress=plain -t osrr/imrl__graph_gain_exploration:demo .`
- `docker run --rm --cpus=3 --name osrr_ggexp -e ROS_DOMAIN_ID=346 [-e WORLD=indoor|garage] [-e TIMEOUT=1800] -v $PWD/out:/tmp/demo osrr/imrl__graph_gain_exploration:demo`
