# Graph-Gain Exploration (RA-L 2023, "Concave-Hull Induced Graph-Gain for Fast and Robust Robotic Exploration")
# -- headless simulation demo in the CMU Autonomous Exploration Development Environment, CPU only, ROS 1 Noetic.
#
# The upstream usage is for a real robot (LeGO-LOAM -> LidarAtlas chunk map -> graph-gain DSVP planner).
# This image runs the same planner (graph_gain_exploration/dsvplanner + LidarAtlas + chunkmap) in the bundled
# CMU vehicle simulator; LeGO-LOAM is replaced by docker/gt_keyframes.py, which feeds LidarAtlas with ground-truth
# keyframes (/points_indexed, /global_poses) built from the simulated Velodyne and /state_estimation.
#
# Build (host network: Google Drive download of the CMU environment models, ~460 MB zip):
#   docker build --network=host --progress=plain -t osrr/imrl__graph_gain_exploration:demo .
# Run (default: explore 'garage' until the planner reports completion or TIMEOUT; prints explored volume /
# traveling distance over time and "[demo] RESULT: ..."):
#   docker run --rm --cpus=3 --name osrr_ggexp -e ROS_DOMAIN_ID=346 osrr/imrl__graph_gain_exploration:demo
# Options (environment variables):
#   WORLD=garage|indoor     environment model
#   TIMEOUT=2400            max simulated seconds since the vehicle started moving
#   LIDAR=hdl32|vlp16       simulated lidar (default HDL-32E like the authors' 32-beam sensor; dev. environment: vlp16)
#   LIDAR_SAMPLES=1800      horizontal samples per revolution (dev. environment: 350)
#   SPEED=2.0               vehicle max/autonomy speed (CMU simulation default 2 m/s; the repo's real-robot launch uses 0.5)
#   PRINT_EVERY=60          progress print period (sim s)
#   ROS_DOMAIN_ID=N         ROS master on port 11300+N, Gazebo master on 11400+N
#   KF_DIST=0.5 KF_YAW=15   keyframe spacing of the ground-truth keyframe feeder (m, deg)
#   -v $PWD/out:/tmp/demo   keep logs, metrics/trajectory files and curve.csv
FROM osrf/ros:noetic-desktop-full

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      curl unzip ca-certificates libusb-dev libmsgpack-dev libyaml-cpp-dev \
      ros-noetic-octomap-ros ros-noetic-octomap-msgs ros-noetic-laser-geometry libgoogle-glog-dev libgflags-dev \
    && rm -rf /var/lib/apt/lists/*

# CMU environment models. The bundled download_environments.sh scrapes a file name from the Google Drive warning
# page (no longer works) and points to an older file id; use the current CMU file with confirm=t.
ARG ENVS="garage indoor"
RUN mkdir -p /models && cd /tmp && curl -sSL -o env.zip \
      "https://drive.usercontent.google.com/download?id=1V4MWCD3qYLr3RFLLATbqAh_lXKcCU39C&confirm=t" \
    && cd /models && for e in ${ENVS}; do unzip -q /tmp/env.zip "$e/*"; done \
    && rm /tmp/env.zip && ls /models

# Workspace: all repository packages except LeGO-LOAM (needs a 32-beam lidar + GTSAM; replaced by ground truth
# in simulation), the RViz plugins and the PS3 joystick driver, and catkin_simple's test dummy packages.
COPY autonomous_exploration_development_environment /ws/src/autonomous_exploration_development_environment
COPY chunkmap /ws/src/chunkmap
COPY chunkmap_msgs /ws/src/chunkmap_msgs
COPY chunkmap_terrain /ws/src/chunkmap_terrain
COPY graph_gain_exploration /ws/src/graph_gain_exploration
COPY LidarAtlas /ws/src/LidarAtlas
COPY lkh_tsp_solver /ws/src/lkh_tsp_solver
COPY localization /ws/src/localization
COPY ogm_sender /ws/src/ogm_sender
COPY static_map_server /ws/src/static_map_server
COPY way_point_sender /ws/src/way_point_sender
RUN cd /ws/src && rm -rf autonomous_exploration_development_environment/src/waypoint_rviz_plugin \
      autonomous_exploration_development_environment/src/joystick_drivers/ps3joy \
      graph_gain_exploration/src/catkin_simple/test \
    && for e in ${ENVS}; do ln -s /models/$e /ws/src/autonomous_exploration_development_environment/src/vehicle_simulator/mesh/$e; done

# chunkmap does not declare a dependency on chunkmap_msgs' generated headers: generate all messages first.
RUN source /opt/ros/noetic/setup.bash && cd /ws \
    && catkin_make -j3 -DCMAKE_BUILD_TYPE=Release chunkmap_msgs_generate_messages_cpp graph_utils_generate_messages_cpp \
         graph_planner_generate_messages_cpp dsvplanner_generate_messages_cpp > /tmp/msgs.log 2>&1 || { tail -40 /tmp/msgs.log; exit 1; }
RUN source /opt/ros/noetic/setup.bash && cd /ws \
    && (catkin_make -j3 -DCMAKE_BUILD_TYPE=Release > /tmp/build.log 2>&1 || { grep -B2 -A8 -E "error" /tmp/build.log | head -80; exit 1; }) \
    && test -x devel/lib/dsvplanner/dsvplanner && test -x devel/lib/lidar_atlas/lidar_atlas_node \
    && test -x devel/lib/vehicle_simulator/vehicleSimulator && test -x devel/lib/dsvp_launch/exploration \
    && test -x devel/lib/chunkmap_terrain/chunkmap_terrain_node

# the planner and LidarAtlas write debug files to hard-coded author paths; create them so the writes succeed
RUN mkdir -p /home/szz/Documents/dsv_planner_graphgain+tsp_20230110/result /home/szz/Documents/chunkmap_backup_szz_20221122/results
COPY docker /ws/docker
RUN chmod +x /ws/docker/*.sh /ws/docker/*.py
ENV GAZEBO_MODEL_DATABASE_URI=""
WORKDIR /ws
ENTRYPOINT ["/ws/docker/run_demo.sh"]
