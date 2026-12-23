#!/usr/bin/env bash
set -e
source /opt/ros/noetic/setup.bash
source /workspace/catkin_ws/devel/setup.bash

mkdir -p /workspace/datasets /workspace/results/gazebo_corridor

cleanup_gz() {
  pkill -9 gzserver 2>/dev/null || true
  pkill -9 gzclient 2>/dev/null || true
  pkill -9 robot_state_publisher 2>/dev/null || true
  pkill -9 rosbag 2>/dev/null || true
  pkill -9 rosmaster 2>/dev/null || true
  pkill -9 rosout 2>/dev/null || true
  pkill -9 -x roslaunch 2>/dev/null || true
  sleep 2
}

echo "================ Recording Gazebo Degenerate Corridor Bag ================"
cleanup_gz

roslaunch hw3_sim sim_world.launch gui:=false >/tmp/gz_record_world.log 2>&1 &
WORLD_PID=$!
sleep 8

rosbag record -O /workspace/datasets/gazebo_corridor.bag \
  /velodyne_points /imu/data /ground_truth/odom /clock >/tmp/gz_record_bag.log 2>&1 &
BAG_PID=$!
sleep 2

rosrun hw3_sim auto_driver.py --route mapping

echo "Stopping rosbag record cleanly..."
kill -INT $BAG_PID 2>/dev/null || true
for _ in $(seq 1 20); do
  if ! kill -0 $BAG_PID 2>/dev/null; then
    break
  fi
  sleep 0.5
done
kill -9 $BAG_PID 2>/dev/null || true
wait $BAG_PID 2>/dev/null || true

kill -INT $WORLD_PID 2>/dev/null || true
sleep 2
kill -9 $WORLD_PID 2>/dev/null || true
wait $WORLD_PID 2>/dev/null || true
cleanup_gz

python3 /workspace/scripts/extract_gt_tum.py \
  /workspace/datasets/gazebo_corridor.bag \
  /ground_truth/odom \
  /workspace/results/gazebo_corridor/gt_zero.tum \
  --zero-start

echo "Done: /workspace/datasets/gazebo_corridor.bag"
ls -lh /workspace/datasets/gazebo_corridor.bag /workspace/results/gazebo_corridor/gt_zero.tum
