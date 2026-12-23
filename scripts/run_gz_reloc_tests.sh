#!/usr/bin/env bash
set -e
source /opt/ros/noetic/setup.bash
source /workspace/catkin_ws/devel/setup.bash

mkdir -p /workspace/results/gazebo_corridor

if [ ! -f /workspace/maps/gazebo_corridor/prior_map.pcd ]; then
  echo "ERROR: /workspace/maps/gazebo_corridor/prior_map.pcd not found."
  echo "Run /workspace/scripts/run_gz_eval.sh first to generate the Gazebo prior map."
  exit 1
fi

cleanup_gz() {
  pkill -9 gzserver 2>/dev/null || true
  pkill -9 gzclient 2>/dev/null || true
  pkill -9 fastlio_mapping 2>/dev/null || true
  pkill -9 relocalization_node 2>/dev/null || true
  pkill -9 robot_state_publisher 2>/dev/null || true
  pkill -9 rosmaster 2>/dev/null || true
  pkill -9 rosout 2>/dev/null || true
  pkill -9 -x roslaunch 2>/dev/null || true
  sleep 2
}

run_spawn() {
  local NAME=$1
  local X=$2
  local Y=$3
  local YAW=$4
  local ROUTE=$5
  echo "================ Reloc Test $NAME (x=$X, y=$Y, yaw=$YAW, route=$ROUTE) ================"
  cleanup_gz

  roslaunch hw3_sim sim_relocalization.launch gui:=false rviz:=false x:=$X y:=$Y z:=0.02 yaw:=$YAW >/tmp/gz_reloc_${NAME}.log 2>&1 &
  LAUNCH_PID=$!
  sleep 8

  python3 /workspace/scripts/save_odom_tum.py /localization/odometry /workspace/results/gazebo_corridor/reloc_${NAME}_odom.tum &
  REC_PID=$!
  python3 /workspace/scripts/save_gt_live_tum.py /workspace/results/gazebo_corridor/reloc_${NAME}_gt.tum 0.35986 &
  GT_PID=$!
  rostopic echo /localization/status > /workspace/results/gazebo_corridor/reloc_${NAME}_status.txt &
  STAT_PID=$!
  sleep 3

  rosrun hw3_sim auto_driver.py --route $ROUTE --speed 1.35
  sleep 2

  kill -INT $REC_PID $GT_PID $STAT_PID $LAUNCH_PID 2>/dev/null || true
  sleep 2
  kill -9 $REC_PID $GT_PID $STAT_PID $LAUNCH_PID 2>/dev/null || true
  cleanup_gz

  echo "--- Log ($NAME) ---"
  grep -E "Reloc|RELOCALIZED|INITIALIZING|IMU Initial" /tmp/gz_reloc_${NAME}.log | head -n 15
  echo "--- Status ($NAME) ---"
  grep -v "^---$" /workspace/results/gazebo_corridor/reloc_${NAME}_status.txt | head -n 12
  wc -l /workspace/results/gazebo_corridor/reloc_${NAME}_odom.tum /workspace/results/gazebo_corridor/reloc_${NAME}_gt.tum
  echo "--- Unaligned evo_ape ($NAME) ---"
  evo_ape tum /workspace/results/gazebo_corridor/reloc_${NAME}_gt.tum /workspace/results/gazebo_corridor/reloc_${NAME}_odom.tum --no_warnings | grep -E "rmse|mean|median|max" || true
  echo "--- Aligned SE(3) evo_ape ($NAME) ---"
  evo_ape tum /workspace/results/gazebo_corridor/reloc_${NAME}_gt.tum /workspace/results/gazebo_corridor/reloc_${NAME}_odom.tum -a --no_warnings | grep -E "rmse|mean|median|max" || true
}

run_spawn spawn1_zoneC 115.0 17.0 3.14159 reloc_zoneC
run_spawn spawn2_zoneA 4.0 -2.5 1.5708 reloc_zoneA
