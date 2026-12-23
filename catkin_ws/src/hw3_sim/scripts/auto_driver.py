#!/usr/bin/env python3
import math
import sys
import argparse
import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

ROUTES = {
    "mapping": [
        (4.5, -1.5),
        (9.5, -3.0),
        (13.5, -0.5),
        (13.5, 7.8),
        (15.0, 8.2),
        (35.0, 8.2),
        (65.0, 8.2),
        (95.0, 8.2),
        (113.5, 8.2),
        (113.5, 13.5),
        (114.5, 18.5),
        (119.5, 19.5),
        (119.0, 15.5),
        (114.0, 16.5),
    ],
    "reloc_zoneC": [
        (113.5, 14.0),
        (113.5, 8.5),
        (110.0, 8.2),
        (85.0, 8.2),
    ],
    "reloc_zoneA": [
        (8.0, -2.5),
        (13.2, 0.0),
        (13.5, 7.8),
        (22.0, 8.2),
    ],
}

def yaw_from_quat(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)

def norm_angle(a):
    while a > math.pi: a -= 2.0 * math.pi
    while a < -math.pi: a += 2.0 * math.pi
    return a

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--route", default="mapping", choices=list(ROUTES.keys()))
    parser.add_argument("--speed", type=float, default=1.35)
    args, _ = parser.parse_known_args()

    rospy.init_node("auto_driver", anonymous=True)
    pub = rospy.Publisher("/cmd_vel", Twist, queue_size=10)
    state = {"x": 0.0, "y": 0.0, "yaw": 0.0, "ready": False}

    def odom_cb(msg):
        state["x"] = msg.pose.pose.position.x
        state["y"] = msg.pose.pose.position.y
        state["yaw"] = yaw_from_quat(msg.pose.pose.orientation)
        state["ready"] = True

    rospy.Subscriber("/ground_truth/odom", Odometry, odom_cb, queue_size=20)
    waypoints = ROUTES[args.route]
    rate = rospy.Rate(20)

    while not rospy.is_shutdown() and not state["ready"]:
        rate.sleep()
    rospy.sleep(1.0)
    rospy.loginfo(f"[auto_driver] Starting route={args.route} ({len(waypoints)} waypoints)")

    idx = 0
    while not rospy.is_shutdown() and idx < len(waypoints):
        tx, ty = waypoints[idx]
        dx = tx - state["x"]
        dy = ty - state["y"]
        dist = math.hypot(dx, dy)
        if dist < 0.75:
            rospy.loginfo(f"[auto_driver] Reached waypoint {idx}: ({tx:.1f}, {ty:.1f})")
            idx += 1
            continue

        desired_yaw = math.atan2(dy, dx)
        err_yaw = norm_angle(desired_yaw - state["yaw"])

        cmd = Twist()
        if abs(err_yaw) > 0.35:
            cmd.linear.x = 0.15
            cmd.angular.z = max(-0.9, min(0.9, 1.5 * err_yaw))
        else:
            cmd.linear.x = min(args.speed, max(0.35, 0.8 * dist))
            cmd.angular.z = max(-0.8, min(0.8, 1.4 * err_yaw))
        pub.publish(cmd)
        rate.sleep()

    pub.publish(Twist())
    rospy.sleep(0.5)
    rospy.loginfo(f"[auto_driver] Finished route={args.route}")

if __name__ == "__main__":
    main()
