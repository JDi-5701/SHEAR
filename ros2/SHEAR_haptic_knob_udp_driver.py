#!/usr/bin/env python3
#
# Copyright 2026 Junsheng Ding (SHEAR, IEEE RA-L 2026).
# Released under the Apache License, Version 2.0.
#
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Int32
import socket
import struct

# --- Network configuration ---
PC_IP = "0.0.0.0"
PC_PORT = 5001
ESP32_IP = "192.168.1.200"   # ESP32 static IP (must match firmware)
ESP32_PORT = 5000

# Packet formats
# "<i" : knob_state (int32) received from ESP32
# "<f" : force_cmd (float) sent to ESP32
UPLINK_FORMAT = "<i"
DOWNLINK_FORMAT = "<f"
MOTOR_MSG_SIZE = struct.calcsize(UPLINK_FORMAT)

class KnobInterfaceNode(Node):
    def __init__(self):
        super().__init__('knob_interface')
        
        # ROS 2 topics
        self.publisher_ = self.create_publisher(Int32, 'knob_state', 10)
        self.subscription = self.create_subscription(
            Float64, 'knob_force_command', self.force_callback, 10)
        
        # UDP socket
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((PC_IP, PC_PORT))
        self.sock.setblocking(False)
        
        # State
        self.current_force_cmd = 0.0
        
        self.last_raw_state = None      
        self.jump_threshold = 1000      # outlier rejection threshold
        
        # Low-pass filter
        self.alpha = 0.2                
        self.filtered_state = 0.0

        # UDP send/receive loop at ~80 Hz
        self.timer = self.create_timer(0.0125, self.udp_loop)
        self.get_logger().info('Knob UDP interface active (4-byte protocol)')

    def force_callback(self, msg):
        # clamp force command to safe voltage range
        self.current_force_cmd = max(min(msg.data, 0.15), -0.15)

    def udp_loop(self):
        # Send force command (downlink, 4 bytes)
        try:
            send_data = struct.pack(DOWNLINK_FORMAT, float(self.current_force_cmd))
            self.sock.sendto(send_data, (ESP32_IP, ESP32_PORT))
        except Exception as e:
            self.get_logger().error(f'UDP send failed: {e}')

        # Receive knob state (uplink, 4 bytes)
        latest_data = None
        while True:
            try:
                data, addr = self.sock.recvfrom(1024)
                latest_data = data
            except BlockingIOError:
                break

        # Parse and filter
        if latest_data and len(latest_data) == MOTOR_MSG_SIZE:
            res = struct.unpack(UPLINK_FORMAT, latest_data)
            raw_k_state = res[0]
            
            state_msg = Int32()

            if self.last_raw_state is None:
                self.last_raw_state = raw_k_state
                self.filtered_state = 0.0
                state_msg.data = 0
            else:
                diff = raw_k_state - self.last_raw_state
                
                if abs(diff) > self.jump_threshold:
                    self.get_logger().error(f"Data jump detected (diff={diff}), resetting.")
                    self.filtered_state = 0.0
                    state_msg.data = 0
                else:
                    self.filtered_state = self.alpha * float(raw_k_state) + (1.0 - self.alpha) * self.filtered_state
                    state_msg.data = int(round(self.filtered_state))
                
                self.last_raw_state = raw_k_state
            
            self.publisher_.publish(state_msg)

    def destroy_node(self):
        self.sock.close()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = KnobInterfaceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()