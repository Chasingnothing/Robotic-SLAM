#!/usr/bin/env bash
set -e
source /opt/ros/noetic/setup.bash
source /workspace/catkin_ws/devel/setup.bash

mkdir -p /workspace/results/gazebo_corridor

if [ ! -f /workspace/datasets/gazebo_corridor.bag ]; then
  echo "ERROR: /workspace/datasets/gazebo_corridor.bag not found."
  echo "Run /workspace/scripts/record_gz_bag.sh first to record the Gazebo bag."
  exit 1
fi

if [ ! -f /workspace/results/gazebo_corridor/gt_zero.tum ]; then
  echo "Extracting zero-start ground truth from gazebo_corridor.bag..."
  python3 /workspace/scripts/extract_gt_tum.py \
    /workspace/datasets/gazebo_corridor.bag \
    /ground_truth/odom \
    /workspace/results/gazebo_corridor/gt_zero.tum \
    --zero-start
fi

cleanup_ros() {
  pkill -9 fastlio_mapping 2>/dev/null || true
  pkill -9 rosmaster 2>/dev/null || true
  pkill -9 rosout 2>/dev/null || true
  pkill -9 -x roslaunch 2>/dev/null || true
  sleep 1
}

run_pass() {
  local MODE=$1
  local DEGEN=$2
  local KF_SAVE=$3
  local WHEEL=$4
  echo "================ Running $MODE (degen=$DEGEN, kf=$KF_SAVE, wheel=$WHEEL) ================"
  cleanup_ros
  rm -f /workspace/catkin_ws/src/FAST_LIO/PCD/scans.pcd

  roslaunch fast_lio mapping_sim_bag.launch degen_enable:=$DEGEN kf_save:=$KF_SAVE pcd_save:=true >/tmp/gz_${MODE}.log 2>&1 &
  LAUNCH_PID=$!
  sleep 4
  rosparam set /degeneracy/use_wheel_odom $WHEEL || true

  python3 /workspace/scripts/save_odom_tum.py /Odometry /workspace/results/gazebo_corridor/${MODE}_odom.tum &
  REC_PID=$!
  python3 /workspace/scripts/save_degen_csv.py /workspace/results/gazebo_corridor/${MODE}_eig.csv &
  EIG_PID=$!
  sleep 1

  rosbag play /workspace/datasets/gazebo_corridor.bag -r 4.0 >/tmp/bag_${MODE}.log 2>&1
  sleep 2

  kill -INT $LAUNCH_PID $REC_PID $EIG_PID 2>/dev/null || true
  sleep 2
  kill -9 $REC_PID $EIG_PID $LAUNCH_PID 2>/dev/null || true
  wait $LAUNCH_PID 2>/dev/null || true
  wait $REC_PID 2>/dev/null || true
  wait $EIG_PID 2>/dev/null || true
  cleanup_ros

  if [ -f /workspace/catkin_ws/src/FAST_LIO/PCD/scans.pcd ]; then
    mv /workspace/catkin_ws/src/FAST_LIO/PCD/scans.pcd /workspace/results/gazebo_corridor/${MODE}_scans.pcd
  fi
}

run_pass baseline false false false
rm -rf /workspace/maps/gazebo_corridor && mkdir -p /workspace/maps/gazebo_corridor
run_pass improved true true false

echo "=== Summary ==="
ls -lh /workspace/results/gazebo_corridor/ /workspace/maps/gazebo_corridor/prior_map.pcd
wc -l /workspace/maps/gazebo_corridor/keyframes.txt /workspace/results/gazebo_corridor/*_odom.tum
echo "=== Baseline APE ==="
evo_ape tum /workspace/results/gazebo_corridor/gt_zero.tum /workspace/results/gazebo_corridor/baseline_odom.tum --no_warnings | grep -E "rmse|mean|median|max|std"
echo "=== Improved (Pure LIO) APE ==="
evo_ape tum /workspace/results/gazebo_corridor/gt_zero.tum /workspace/results/gazebo_corridor/improved_odom.tum --no_warnings | grep -E "rmse|mean|median|max|std"
echo "=== Baseline RPE (1s) ==="
evo_rpe tum /workspace/results/gazebo_corridor/gt_zero.tum /workspace/results/gazebo_corridor/baseline_odom.tum --delta 10 --delta_unit f --no_warnings | grep -E "rmse|mean|max"
echo "=== Improved (Pure LIO) RPE (1s) ==="
evo_rpe tum /workspace/results/gazebo_corridor/gt_zero.tum /workspace/results/gazebo_corridor/improved_odom.tum --delta 10 --delta_unit f --no_warnings | grep -E "rmse|mean|max"
