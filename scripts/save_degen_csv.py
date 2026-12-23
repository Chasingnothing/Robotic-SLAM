#!/usr/bin/env python3
import sys
import rospy
from std_msgs.msg import Float64MultiArray, Bool
from nav_msgs.msg import Odometry

def main():
    if len(sys.argv) < 2:
        print("Usage: save_degen_csv.py <out_csv>")
        sys.exit(1)
    out_path = sys.argv[1]
    rospy.init_node("save_degen_csv", anonymous=True)
    f = open(out_path, "w")
    f.write("ros_time,lam_t1,lam_t2,lam_t3,lam_r1,lam_r2,lam_r3,w_t1,w_r1,is_degen\n")
    state = {"is_degen": 0, "t": 0.0}

    def odom_cb(msg):
        state["t"] = msg.header.stamp.to_sec()

    def flag_cb(msg):
        state["is_degen"] = 1 if msg.data else 0

    def eig_cb(msg):
        d = msg.data
        if len(d) >= 8 and state["t"] > 0.0:
            f.write(f"{state['t']:.6f},{d[0]:.4f},{d[1]:.4f},{d[2]:.4f},{d[3]:.4f},{d[4]:.4f},{d[5]:.4f},{d[6]:.4f},{d[7]:.4f},{state['is_degen']}\n")

    rospy.Subscriber("/Odometry", Odometry, odom_cb, queue_size=50)
    rospy.Subscriber("/degeneracy/is_degenerate", Bool, flag_cb, queue_size=50)
    rospy.Subscriber("/degeneracy/eigenvalues", Float64MultiArray, eig_cb, queue_size=50)
    rospy.spin()
    f.close()

if __name__ == "__main__":
    main()
