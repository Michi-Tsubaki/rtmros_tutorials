#!/usr/bin/env python3
"""Supervise the task camera driver and exit on a depth stall so ROS launch can respawn it."""
import argparse
import math
import signal
import subprocess
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("timeout", type=float)
    parser.add_argument("startup_timeout", type=float)
    parser.add_argument("command", nargs=argparse.REMAINDER)
    args = parser.parse_args()
    if not args.command or not all(math.isfinite(s) and s > 0 for s in (args.timeout, args.startup_timeout)):
        parser.error("positive timeouts and a driver command are required")

    stopping = False

    def stop(signum, frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("depth_watchdog", namespace="/task_camera")
    last_stamp = None
    last_frame = None

    def receive(msg):
        nonlocal last_stamp, last_frame
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        if stamp != last_stamp and msg.width and msg.height and len(msg.data):
            last_stamp = stamp
            last_frame = time.monotonic()

    node.create_subscription(Image, "aligned_depth_to_color/image_raw", receive, qos_profile_sensor_data)
    driver = None
    try:
        driver = subprocess.Popen(args.command)
        started = time.monotonic()
        while not stopping:
            result = driver.poll()
            if result is not None:
                return result
            rclpy.spin_once(node, timeout_sec=.2)
            limit = args.startup_timeout if last_frame is None else args.timeout
            if time.monotonic() - (started if last_frame is None else last_frame) >= limit:
                node.get_logger().error(f"No fresh aligned depth for {limit:g} s. Restarting the task camera.")
                return 1
        return 0
    finally:
        if driver is not None and driver.poll() is None:
            driver.terminate()
            try:
                driver.wait(timeout=5.)
            except subprocess.TimeoutExpired:
                driver.kill()
                driver.wait()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
