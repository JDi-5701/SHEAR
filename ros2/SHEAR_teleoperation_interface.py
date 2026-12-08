#!/usr/bin/env python3
#
# Copyright 2026 Junsheng Ding (SHEAR, IEEE RA-L 2026).
# Released under the Apache License, Version 2.0.
#
import rclpy
from rclpy.node import Node
import numpy as np
import time
from geometry_msgs.msg import PoseStamped, Twist, WrenchStamped, Point
from std_msgs.msg import Bool, Int32, Float64
from visualization_msgs.msg import Marker, MarkerArray 
from scipy.spatial.transform import Rotation as R

class FriRealControl(Node):
    def __init__(self):
        super().__init__('fri_real_control')

        # =========================
        # 1. Parameters
        # =========================
        self.pose_sub_topic = '/world/tcp_pose'
        self.cmd_pub_topic = '/world/tcp_command' 
        self.sm_sub_topic = '/spacemouse/raw_command'
        self.reset_sub_topic = '/reset_kuka'
        self.ft_sub_topic = '/world/ft_data' 
        self.knob_state_sub_topic = '/knob_state'
        self.knob_cmd_pub_topic = '/knob_force_command'
        self.viz_pub_topic = '/world/haptic_visualization'

        # Control rate and filtering
        self.target_hz = 15.0  # policy / control rate
        self.dt = 1.0 / self.target_hz
        self.alpha_pos = 0.5    # measurement low-pass coefficient
        self.alpha_quat = 0.5

        self.force_limit = 20.0 
        self.max_step_limit_lin = 0.002 #0.002  
        self.max_step_limit_ang = 0.004 # 0.006 0.003

        # =========================
        # 2. State
        # =========================
        self.curr_pos = None
        self.curr_quat = None
        # previous measured pose, for measurement-based filtering
        self.prev_curr_pos = None
        self.prev_curr_quat = None

        self.cmd_pos = None     
        self.cmd_quat = None    
        self.latest_sm = np.zeros(6)
        self.latest_force = np.zeros(3) 
        self.is_active = False 
        self.stop_publishing = False 
        self.knob_state = 0.0

        self.last_pose_time = 0.0
        self.last_ft_time = 0.0
        self.last_knob_time = 0.0
        self.topic_timeout = 1.0 

        # =========================
        # 3. ROS 2 interface
        # =========================
        self.pose_sub = self.create_subscription(PoseStamped, self.pose_sub_topic, self.pose_callback, 10)
        self.sm_sub = self.create_subscription(Twist, self.sm_sub_topic, self.sm_callback, 10)
        self.reset_sub = self.create_subscription(Bool, self.reset_sub_topic, self.reset_callback, 10)
        self.ft_sub = self.create_subscription(WrenchStamped, self.ft_sub_topic, self.ft_callback, 10)
        self.knob_sub = self.create_subscription(Int32, self.knob_state_sub_topic, self.knob_callback, 10)
        
        self.knob_pub = self.create_publisher(Float64, self.knob_cmd_pub_topic, 10)
        self.cmd_pub = self.create_publisher(PoseStamped, self.cmd_pub_topic, 10)
        self.viz_pub = self.create_publisher(MarkerArray, self.viz_pub_topic, 10)
        self.human_action_pub = self.create_publisher(Twist, '/human_action', 10)

        # main control loop
        self.timer = self.create_timer(self.dt, self.control_loop)
        self.monitor_timer = self.create_timer(0.5, self.check_topics_health)

        self.get_logger().info(f"Control loop started at {self.target_hz} Hz (alpha={self.alpha_pos})")

    def check_topics_health(self):
        now = time.time()
        missing = []
        if now - self.last_pose_time > self.topic_timeout: missing.append(self.pose_sub_topic)
        if now - self.last_ft_time > self.topic_timeout: missing.append(self.ft_sub_topic)
        if now - self.last_knob_time > self.topic_timeout: missing.append(self.knob_state_sub_topic)
        if missing:
            self.get_logger().error(f"Waiting for topics: {', '.join(missing)}")
        return missing

    def publish_haptic_markers(self, unit_dir_tcp, magnitude, projected_force_1d):
        if self.curr_pos is None or self.curr_quat is None: return
        markers = MarkerArray()
        now = self.get_clock().now().to_msg()
        r_curr = R.from_quat(self.curr_quat)
        unit_dir_world = r_curr.apply(unit_dir_tcp)
        start_pt = Point(x=float(self.curr_pos[0]), y=float(self.curr_pos[1]), z=float(self.curr_pos[2]))
        CMD_VIZ_SCALE, FORCE_VIZ_SCALE = 300.0, 100 

        cmd_marker = Marker()
        cmd_marker.header.frame_id, cmd_marker.header.stamp, cmd_marker.ns, cmd_marker.id = "world_frame", now, "haptic_cmds", 0
        cmd_marker.type, cmd_marker.action = Marker.ARROW, Marker.ADD
        cmd_end_pt = Point(
            x=self.curr_pos[0] + unit_dir_world[0] * magnitude * CMD_VIZ_SCALE,
            y=self.curr_pos[1] + unit_dir_world[1] * magnitude * CMD_VIZ_SCALE,
            z=self.curr_pos[2] + unit_dir_world[2] * magnitude * CMD_VIZ_SCALE
        )
        cmd_marker.points = [start_pt, cmd_end_pt]
        cmd_marker.scale.x, cmd_marker.scale.y, cmd_marker.color.g, cmd_marker.color.a = 0.05, 0.1, 1.0, 1.0
        markers.markers.append(cmd_marker)

        force_marker = Marker()
        force_marker.header.frame_id, force_marker.header.stamp, force_marker.ns, force_marker.id = "world_frame", now, "haptic_forces", 1
        force_marker.type, force_marker.action = Marker.ARROW, Marker.ADD
        f_end_pt = Point(
            x=self.curr_pos[0] + unit_dir_world[0] * projected_force_1d * FORCE_VIZ_SCALE,
            y=self.curr_pos[1] + unit_dir_world[1] * projected_force_1d * FORCE_VIZ_SCALE,
            z=self.curr_pos[2] + unit_dir_world[2] * projected_force_1d * FORCE_VIZ_SCALE
        )
        force_marker.points = [start_pt, f_end_pt]
        force_marker.scale.x, force_marker.scale.y, force_marker.color.r, force_marker.color.a = 0.05, 0.1, 1.0, 0.8
        markers.markers.append(force_marker)
        self.viz_pub.publish(markers)

    def knob_callback(self, msg):
        self.last_knob_time = time.time()
        self.knob_state = float(msg.data)

    def ft_callback(self, msg):
        self.last_ft_time = time.time()
        self.latest_force = np.array([msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z])

    def reset_callback(self, msg):
        if msg.data:
            self.stop_publishing = True
            if self.curr_pos is not None:
                self.cmd_pos, self.cmd_quat = self.curr_pos.copy(), self.curr_quat.copy()
        else:
            self.stop_publishing = False

    def pose_callback(self, msg):
        self.last_pose_time = time.time()
        self.curr_pos = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
        self.curr_quat = np.array([msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w])
        
        # initialize previous measured pose
        if self.prev_curr_pos is None:
            self.prev_curr_pos = self.curr_pos.copy()
            self.prev_curr_quat = self.curr_quat.copy()
        
        if self.cmd_pos is None:
            self.cmd_pos, self.cmd_quat = self.curr_pos.copy(), self.curr_quat.copy()

    def sm_callback(self, msg):
        self.latest_sm = np.array([-1*msg.linear.x, -1*msg.linear.y, -1*msg.linear.z, -1*msg.angular.x, msg.angular.y, msg.angular.z])
        self.is_active = np.linalg.norm(self.latest_sm) > 0.5
    
    def publish_human_action(self, delta_world_lin, delta_rot_vec):
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.linear.z = delta_world_lin.tolist()
        msg.angular.x, msg.angular.y, msg.angular.z = delta_rot_vec.tolist()
        self.human_action_pub.publish(msg)

    def control_loop(self):
        # topic health check
        now = time.time()
        if (now - self.last_pose_time > self.topic_timeout or 
            now - self.last_ft_time > self.topic_timeout or 
            now - self.last_knob_time > self.topic_timeout):
            return

        if self.curr_pos is None or self.prev_curr_pos is None:
            return
        
        # filter current pose to a smooth reference
        filtered_base_pos = self.alpha_pos * self.curr_pos + (1.0 - self.alpha_pos) * self.prev_curr_pos
        target_q = self.curr_quat
        if np.dot(self.prev_curr_quat, target_q) < 0: target_q = -target_q
        raw_q = self.alpha_quat * target_q + (1.0 - self.alpha_quat) * self.prev_curr_quat
        filtered_base_quat = raw_q / np.linalg.norm(raw_q)

        # reset command reference to filtered current pose
        self.cmd_pos = filtered_base_pos.copy()
        self.cmd_quat = filtered_base_quat.copy()
        self.prev_curr_pos = self.curr_pos.copy()
        self.prev_curr_quat = self.curr_quat.copy()


        # knob ratio in [0, 1]: delta = (theta - theta_eng) / (theta_max - theta_eng), Eq. (2)
        knob_ratio = min(1.0, max(0.0, (self.knob_state - 1000.0) / 1400.0))
        
        r_base = R.from_quat(self.cmd_quat)
        raw_sm_lin, raw_sm_ang = self.latest_sm[0:3], self.latest_sm[3:6]
        human_action_lin = np.zeros(3)
        human_action_ang = np.zeros(3)
        projected_force_1d = 0.0

        if self.is_active:
            sm_lin_norm = np.linalg.norm(raw_sm_lin)
            sm_ang_norm = np.linalg.norm(raw_sm_ang)

            # --- Translation ---
            if sm_lin_norm > 0.3:
                # normalized intent direction scaled by knob ratio
                human_action_lin = (raw_sm_lin / sm_lin_norm) * knob_ratio
                
                # map intent to a physical increment (1.0 -> max_step_limit_lin)
                delta_world_lin = r_base.apply(human_action_lin) * self.max_step_limit_lin

                # force safety limit
                for i in range(3):
                    if self.latest_force[i] > self.force_limit and delta_world_lin[i] > 0: delta_world_lin[i] = 0.0
                    elif self.latest_force[i] < -self.force_limit and delta_world_lin[i] < 0: delta_world_lin[i] = 0.0
                
                self.cmd_pos += delta_world_lin

                # project contact force onto intent direction for haptic feedback
                unit_intent_dir_world = r_base.apply(raw_sm_lin / sm_lin_norm)
                projected_force_1d = np.dot(self.latest_force, unit_intent_dir_world)

            # --- Rotation ---
            if sm_ang_norm > 0.3:
                # normalized intent direction scaled by knob ratio
                human_action_ang = (raw_sm_ang / sm_ang_norm) * knob_ratio
                
                # apply physical rotation step
                delta_rot_vec = human_action_ang * self.max_step_limit_ang
                
                if np.linalg.norm(delta_rot_vec) > 1e-9:
                    r_delta = R.from_rotvec(delta_rot_vec)
                    self.cmd_quat = (r_base * r_delta).as_quat()

        # publish and feedback
        self.publish_human_action(human_action_lin, human_action_ang)
        
        # visualization uses physical step
        mag_lin_viz = np.linalg.norm(human_action_lin) * self.max_step_limit_lin
        self.publish_haptic_markers(raw_sm_lin, mag_lin_viz, projected_force_1d)

        # knob force feedback: gamma = -0.04 (feedback gain, Eq. (4))
        knob_f_msg = Float64()
        knob_f_msg.data = float(projected_force_1d * -0.04 if self.knob_state > 0 else 0.0)
        self.knob_pub.publish(knob_f_msg)

        # publish pose command
        cmd_msg = PoseStamped()
        cmd_msg.header.stamp = self.get_clock().now().to_msg()
        cmd_msg.header.frame_id = 'world_frame'
        cmd_msg.pose.position.x, cmd_msg.pose.position.y, cmd_msg.pose.position.z = self.cmd_pos.tolist()
        cmd_msg.pose.orientation.x, cmd_msg.pose.orientation.y, \
        cmd_msg.pose.orientation.z, cmd_msg.pose.orientation.w = self.cmd_quat.tolist()
        if not self.stop_publishing:
            self.cmd_pub.publish(cmd_msg)

def main(args=None):
    rclpy.init(args=args)
    node = FriRealControl()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()