#!/usr/bin/env python3
#
# Copyright 2026 Junsheng Ding (SHEAR, IEEE RA-L 2026).
# Released under the Apache License, Version 2.0.
#
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Int8MultiArray
import numpy as np
import collections
import pyspacemouse
import threading
import time


class SpaceMouseNode(Node):
    def __init__(self):
        super().__init__('spacemouse_node')

        # Open hardware
        self.dev = pyspacemouse.open()
        if self.dev:
            self.get_logger().info("SpaceMouse device opened")
        else:
            self.get_logger().error("Failed to open SpaceMouse device")
            return

        # State
        self.latest_state = None
        self.bias = np.zeros(6, dtype=np.float32)
        self.bias_set = False
        self.static_buf = collections.deque(maxlen=5)
        self.static_eps = 0.5

        # Dedicated read thread (keeps the HID buffer drained for fresh data)
        self.running = True
        self.read_thread = threading.Thread(target=self._hardware_read_loop)
        self.read_thread.daemon = True
        self.read_thread.start()

        # Publishers
        self.raw_pub = self.create_publisher(Twist, '/spacemouse/raw_command', 10)
        self.button_pub = self.create_publisher(Int8MultiArray, '/spacemouse/buttons', 10)

        # Publish timer (stable ROS topic rate)
        self.timer = self.create_timer(0.01, self.publish_callback)  # 100 Hz

    def _hardware_read_loop(self):
        """Drain the HID buffer so we always read the latest physical signal."""
        while self.running:
            # read() may block or return stale data; keep it off the ROS loop
            state = self.dev.read()
            if state:
                self.latest_state = state
            time.sleep(0.001)  # high-rate refresh

    def publish_callback(self):
        if self.latest_state is None:
            return

        state = self.latest_state

        # Axis mapping
        raw_action = np.array([
            state.y, state.x, state.z,
            state.roll, state.pitch, state.yaw
        ], dtype=np.float32)
        buttons = state.buttons

        # Bias calibration
        if not self.bias_set:
            if np.linalg.norm(raw_action) < self.static_eps:
                self.static_buf.append(raw_action.copy())
                if len(self.static_buf) == self.static_buf.maxlen:
                    self.bias = np.mean(np.stack(self.static_buf), axis=0)
                    self.bias_set = True
                    self.get_logger().info("Bias calibration complete")
            return

        # Apply bias
        calibrated_action = raw_action - self.bias

        # Publish
        twist_msg = Twist()
        twist_msg.linear.x = float(calibrated_action[0])
        twist_msg.linear.y = float(calibrated_action[1])
        twist_msg.linear.z = float(calibrated_action[2])
        twist_msg.angular.x = float(calibrated_action[3])
        twist_msg.angular.y = float(calibrated_action[4])
        twist_msg.angular.z = float(calibrated_action[5])
        self.raw_pub.publish(twist_msg)

        btn_msg = Int8MultiArray()
        btn_msg.data = [int(b) for b in buttons]
        self.button_pub.publish(btn_msg)

    def destroy_node(self):
        self.running = False
        self.read_thread.join()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SpaceMouseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()