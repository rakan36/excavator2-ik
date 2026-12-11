#!/usr/bin/env python3
"""Read Excavator joint feedback and estimate the tip position. NO motor commands."""

import argparse
import csv
import math
import statistics
import time
from pathlib import Path

from excavator_ik import DEFAULT_CONFIG, JOINTS, forward, load_config


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--topic", default="/excavator2/joint_states")
    parser.add_argument("--samples", type=int, default=20)
    parser.add_argument("--timeout", type=float, default=15.0)
    parser.add_argument("--csv", type=Path, help="Optional new CSV file; will not overwrite an existing file")
    args = parser.parse_args()
    if args.samples < 1 or not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("samples and timeout must be positive")
    config = load_config(args.config)
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState
    except ImportError:
        parser.exit(2, "ROS 2 Python is unavailable. Source /opt/ros/jazzy/setup.bash and use system python3.\n")

    rows, rejected = [], []
    seen_stamps = set()
    rclpy.init(args=[])
    node = Node("excavator_ik_readonly")

    def callback(msg):
        try:
            if len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name):
                raise ValueError("JointState contains mismatched or duplicate names")
            readings = dict(zip(msg.name, msg.position))
            angles = {j: math.degrees(readings[j + "_joint"]) for j in JOINTS}
            pose = forward(angles, config)
            stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
            if stamp == (0, 0):
                raise ValueError("JointState has no timestamp")
            age = (node.get_clock().now().nanoseconds - stamp[0]*1_000_000_000 - stamp[1]) / 1e9
            if not -1.0 <= age <= 2.0:
                raise ValueError(f"JointState timestamp age is {age:.2f}s; check stream and computer clocks")
            if stamp in seen_stamps:
                return
            swing = math.degrees(readings.get("swing_joint", float("nan")))
            seen_stamps.add(stamp)
            rows.append({
                "stamp_sec": stamp[0], "stamp_nanosec": stamp[1], "age_sec": age,
                "swing_deg": swing, **{j + "_deg": angles[j] for j in JOINTS},
                "estimated_x_cm": 100*pose["x_m"], "estimated_z_cm": 100*pose["z_m"],
                "calibration_status": config["calibration_status"]
            })
        except (ValueError, KeyError) as exc:
            if not rejected:
                print("Rejected reading:", exc, flush=True)
            rejected.append(str(exc))

    sub = node.create_subscription(JointState, args.topic, callback, qos_profile_sensor_data)
    del sub  # node retains its subscription
    print("READ ONLY: subscribes to joint states; sends no motion commands.", flush=True)
    print("Keep the arm stationary while collecting samples.", flush=True)
    print("Calibration:", config["calibration_status"], flush=True)
    print("Origin: boom base pivot. x forward, z upward in the arm plane.", flush=True)
    start = time.monotonic()
    failure = None
    try:
        while rclpy.ok() and len(rows) < args.samples and time.monotonic() - start < args.timeout:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.count_publishers(args.topic) > 1:
                failure = "Multiple publishers detected on the joint-state topic. Stop duplicate servers and retry."
                break
    except KeyboardInterrupt:
        failure = "Capture interrupted."
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if failure:
        parser.exit(2, failure + "\n")
    if len(rows) < args.samples:
        parser.exit(2, f"Captured {len(rows)}/{args.samples} valid samples. Check server, ROS environment, Zenoh router and clocks.\n")
    print(f"\nCaptured {len(rows)} samples; rejected {len(rejected)}.")
    for joint in JOINTS:
        values = [row[joint + "_deg"] for row in rows]
        print(f"{joint:<8} mean={statistics.mean(values):8.2f} deg   span={max(values)-min(values):6.2f} deg")
    for axis in ("x", "z"):
        values = [row["estimated_" + axis + "_cm"] for row in rows]
        print(f"Estimated {axis} = {statistics.mean(values):.2f} cm (sample span {max(values)-min(values):.2f} cm)")
    print("These are model estimates, NOT independent measurements or proven positioning accuracy.")
    if args.csv:
        with args.csv.open("x", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        print("Saved:", args.csv)


if __name__ == "__main__":
    main()
