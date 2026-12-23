#!/usr/bin/env python3
import sys
import rosbag

def main():
    if len(sys.argv) < 4:
        print("Usage: extract_gt_tum.py <bag_path> <topic> <out_tum> [--zero-start]")
        sys.exit(1)
    bag_path, topic, out_path = sys.argv[1], sys.argv[2], sys.argv[3]
    zero_start = ("--zero-start" in sys.argv)
    bag = rosbag.Bag(bag_path)
    z0 = None
    x0, y0 = 0.0, 0.0
    n = 0
    with open(out_path, "w") as f:
        for _, msg, _ in bag.read_messages(topics=[topic]):
            t = msg.header.stamp.to_sec()
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            if z0 is None:
                z0 = p.z if zero_start else 0.0
                if zero_start:
                    x0, y0 = p.x, p.y
            f.write(f"{t:.9f} {p.x - x0:.6f} {p.y - y0:.6f} {p.z - z0:.6f} {q.x:.6f} {q.y:.6f} {q.z:.6f} {q.w:.6f}\n")
            n += 1
    bag.close()
    print(f"[extract_gt_tum] Wrote {n} poses from {topic} to {out_path} (offset=({x0:.3f},{y0:.3f},{z0:.3f}))")

if __name__ == "__main__":
    main()
