#!/usr/bin/env python3
import sys
import rospy
from nav_msgs.msg import Odometry

def main():
    if len(sys.argv) < 3:
        print("Usage: save_odom_tum.py <topic> <out_tum_path>")
        sys.exit(1)
    topic = sys.argv[1]
    out_path = sys.argv[2]
    rospy.init_node("save_odom_tum", anonymous=True)
    f = open(out_path, "w")
    count = [0]

    def cb(msg):
        t = msg.header.stamp.to_sec()
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        f.write(f"{t:.9f} {p.x:.6f} {p.y:.6f} {p.z:.6f} {q.x:.6f} {q.y:.6f} {q.z:.6f} {q.w:.6f}\n")
        count[0] += 1

    rospy.Subscriber(topic, Odometry, cb, queue_size=200)
    rospy.spin()
    f.close()
    print(f"[save_odom_tum] Saved {count[0]} poses from {topic} to {out_path}")

if __name__ == "__main__":
    main()
