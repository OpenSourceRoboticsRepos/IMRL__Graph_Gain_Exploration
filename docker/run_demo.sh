#!/bin/bash
# Headless graph-gain exploration in the CMU development environment (gzserver only, no RViz, CPU only).
set -u
WORLD=${WORLD:-garage}; TIMEOUT=${TIMEOUT:-2400}; SPEED=${SPEED:-2.0}; LIDAR_SAMPLES=${LIDAR_SAMPLES:-1800}; LIDAR=${LIDAR:-hdl32}
DOM=${ROS_DOMAIN_ID:-0}
export ROS_MASTER_URI=http://localhost:$((11300 + DOM))
export GAZEBO_MASTER_URI=http://localhost:$((11400 + DOM))
export TIMEOUT
mkdir -p /tmp/demo; rm -f /tmp/demo/status /tmp/demo/stop /tmp/demo/finished
source /ws/devel/setup.bash
export ROS_LOG_DIR=/tmp/demo/roslog
echo "[demo] Graph-gain exploration world=$WORLD speed=${SPEED}m/s lidar=$LIDAR samples=$LIDAR_SAMPLES timeout=${TIMEOUT}s ROS_MASTER_URI=$ROS_MASTER_URI GAZEBO_MASTER_URI=$GAZEBO_MASTER_URI"

roscore -p $((11300 + DOM)) > /tmp/demo/roscore.log 2>&1 &
for i in $(seq 60); do rostopic list >/dev/null 2>&1 && break; sleep 1; done
CONN=true; [ "$WORLD" = indoor ] && CONN=false
roslaunch --wait /ws/docker/system_headless.launch world_name:=$WORLD checkTerrainConn:=$CONN speed:=$SPEED lidar_samples:=$LIDAR_SAMPLES lidar_model:=$LIDAR > /tmp/demo/system.log 2>&1 &
python3 /ws/docker/twist_to_stamped.py > /tmp/demo/relay.log 2>&1 &
for i in $(seq 180); do
  rostopic echo -n 1 /registered_scan/header/seq >/dev/null 2>&1 && break; sleep 1
done
rostopic echo -n 1 /registered_scan/header/seq >/dev/null 2>&1 || { echo "[demo] no lidar scan; tail of system.log:"; tail -30 /tmp/demo/system.log; echo "[demo] RESULT: FAIL"; exit 1; }
echo "[demo] simulation stack up (gzserver, vehicleSimulator, localPlanner, terrainAnalysis, visualizationTools)"

python3 /ws/docker/gt_keyframes.py > /tmp/demo/keyframes.log 2>&1 &
python3 /ws/docker/metrics.py &
MPID=$!
roslaunch /ws/docker/graph_gain_headless.launch world_name:=$WORLD > /tmp/demo/planner.log 2>&1 &
PPID2=$!
START=$(date +%s)
while kill -0 $MPID 2>/dev/null; do
  grep -q "Exploration completed" /tmp/demo/planner.log && touch /tmp/demo/finished
  if ! kill -0 $PPID2 2>/dev/null; then echo "[demo] planner launch exited"; touch /tmp/demo/stop; fi
  sleep 2
done
WALL=$(( $(date +%s) - START ))
STATUS=$(cat /tmp/demo/status 2>/dev/null || echo unknown)
grep -ac "Planning iteration" /tmp/demo/planner.log | sed 's/^/[planner] planning iterations: /'
grep -ac "Next Submap" /tmp/demo/planner.log | sed 's/^/[planner] submap switches: /'
grep -aE "process has died|Segmentation|terminate called" /tmp/demo/planner.log | head -3 | sed 's/^/[planner] /'
echo "[demo] wall time ${WALL}s, status: $STATUS, host load: $(cut -d' ' -f1-3 /proc/loadavg)"
pkill -INT -f roslaunch; sleep 5; pkill -9 -f gzserver; pkill -f gt_keyframes; pkill -f twist_to_stamped; pkill -f roscore
if [ "$STATUS" = finished ]; then echo "[demo] RESULT: PASS (graph-gain planner explored $WORLD and reported completion)"
elif [ "$STATUS" = timeout ] || [ "$STATUS" = stalled ]; then echo "[demo] RESULT: PARTIAL ($STATUS before completion)"
else echo "[demo] RESULT: FAIL"; fi
