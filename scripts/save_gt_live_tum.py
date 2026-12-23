#!/usr/bin/env python3
import sys
import rospy
from nav_msgs.msg import Odometry

def main():
    if len(sys.argv) < 3:
        sys.exit(1)
    out_path = sys.argv[1]
    z_offset = float(sys.argv[2])
    rospy.init_node("save_gt_live_tum", anonymous=True)
    f = open(out_path, "w")
    n = [0]
    def cb(msg):
        t = msg.header.stamp.to_sec()
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        f.write(f"{t:.9f} {p.x:.6f} {p.y:.6f} {p.z - z_offset:.6f} {q.x:.6f} {q.y:.6f} {q.z:.6f} {q.w:.6f}\n")
        n[0] += 1
    rospy.Subscriber("/ground_truth/odom", Odometry, cb, queue_size=200)
    rospy.spin()
    f.close()
    print(f"[save_gt_live_tum] Saved {n[0]} GT poses to {out_path}")

if __name__ == "__main__":
    main()
