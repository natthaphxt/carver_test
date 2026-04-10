#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2 # This is no longer strictly needed, but safe to keep
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import numpy as np
import math

from std_msgs.msg import String  # <-- ADDED: To subscribe to the status topic
import re  # <-- ADDED: To parse the string

def quaternion_to_euler(x, y, z, w):
    sinr_cosp = 2 * (w * x + y * z)
    cosr_cosp = 1 - 2 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2 * (w * y - z * x)
    if abs(sinp) >= 1:
        pitch = math.copysign(math.pi / 2, sinp)
    else:
        pitch = math.asin(sinp)
    siny_cosp = 2 * (w * z + x * y)
    cosy_cosp = 1 - 2 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return roll, pitch, yaw


class TrajectoryPlotter(Node):
    def __init__(self):
        super().__init__('trajectory_plotter')
        self.x_data, self.y_data, self.z_data = [], [], []
        self.roll_data, self.pitch_data, self.yaw_data = [], [], []
        self.icp_quality_history = [] 
        # self.create_subscription(Odometry, '/lidar_odometry/pose', self.odometry_callback, 10)
        self.create_subscription(Odometry, '/current_pose', self.odometry_callback, 10)
        self.create_subscription(
            String,
            '/mola_diagnostics/lidar_odom/status',
            self.status_callback, 
            10)


    def odometry_callback(self, msg):
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation

        self.x_data.append(pos.x)
        self.y_data.append(pos.y)
        self.z_data.append(pos.z)

        roll, pitch, yaw = quaternion_to_euler(ori.x, ori.y, ori.z, ori.w)
        self.roll_data.append(roll)
        self.pitch_data.append(pitch)
        self.yaw_data.append(yaw)

    def status_callback(self, msg):

        text = msg.data
        match = re.search(r"icp_quality:\s*([\d\.]+)", text)
        
        if match:
            try:
                quality_value = float(match.group(1))
                self.icp_quality_history.append(quality_value)
            except ValueError:
                self.get_logger().warn("Could not parse ICP quality value.")
        

    def get_data(self):
        return (
            np.array(self.x_data),
            np.array(self.y_data),
            np.array(self.z_data),
            np.array(self.roll_data),
            np.array(self.pitch_data),
            np.array(self.yaw_data),
            np.array(self.icp_quality_history),
        )


def plot_realtime(node):
    fig, axes = plt.subplots(2, 3, figsize=(15, 8))
    fig.suptitle("LIDAR Odometry + Orientation (RPY) + ICP Quality", fontsize=16, fontweight='bold') # <-- CHANGED title

    # XY plane
    line_xy, = axes[0, 0].plot([], [], 'b-', linewidth=1.5, alpha=0.8)
    axes[0, 0].set_title("XY Plane (Top View)")
    axes[0, 0].set_xlabel("X (m)")
    axes[0, 0].set_ylabel("Y (m)")
    axes[0, 0].grid(True, alpha=0.3)

    # Combined XZ + YZ plane
    line_xz, = axes[0, 1].plot([], [], 'r-', linewidth=1.5, alpha=0.8, label='XZ')
    line_yz, = axes[0, 1].plot([], [], 'g--', linewidth=1.2, alpha=0.8, label='YZ')
    axes[0, 1].set_title("XZ + YZ Planes (Side Views)")
    axes[0, 1].set_xlabel("X/Y (m)")
    axes[0, 1].set_ylabel("Z (m)")
    axes[0, 1].grid(True, alpha=0.3)
    axes[0, 1].legend()

    # ICP Quality graph
    line_quality, = axes[0, 2].plot([], [], 'm-', linewidth=1.5) 
    axes[0, 2].set_title("ICP Quality Over Time")
    axes[0, 2].set_xlabel("Time (samples)")
    axes[0, 2].set_ylabel("ICP Quality")
    axes[0, 2].grid(True, alpha=0.3)

    # Orientation (Roll, Pitch, Yaw)
    labels = ['Roll (rad)', 'Pitch (rad)', 'Yaw (rad)']
    colors = ['c', 'y', 'orange']
    ori_lines = []
    for i, (label, color) in enumerate(zip(labels, colors)):
        line, = axes[1, i].plot([], [], color=color, linewidth=1.5)
        axes[1, i].set_title(label)
        axes[1, i].set_xlabel("Time (samples)")
        axes[1, i].set_ylabel("Angle (rad)")
        axes[1, i].grid(True, alpha=0.3)
        ori_lines.append(line)

    def init():
        return [line_xy, line_xz, line_yz, line_quality, *ori_lines]

    def update(frame):
        rclpy.spin_once(node, timeout_sec=0.01)
        x, y, z, roll, pitch, yaw, icp_hist = node.get_data()

        # XY plane 
        if len(x) > 0:
            line_xy.set_data(x, y)
            axes[0, 0].relim()
            axes[0, 0].autoscale_view()

            # Combined XZ + YZ 
            line_xz.set_data(x, z)
            line_yz.set_data(y, z)
            axes[0, 1].relim()
            axes[0, 1].autoscale_view()

        # ICP Quality plot
        if len(icp_hist) > 0: 
            line_quality.set_data(np.arange(len(icp_hist)), icp_hist)
            axes[0, 2].relim()
            axes[0, 2].autoscale_view()

        # Orientation (RPY)
        ori_data = [roll, pitch, yaw]
        for i, line in enumerate(ori_lines):
            line.set_data(np.arange(len(ori_data[i])), ori_data[i])
            axes[1, i].relim()
            axes[1, i].autoscale_view()

        return [line_xy, line_xz, line_yz, line_quality, *ori_lines]

    ani = FuncAnimation(fig, update, init_func=init, blit=False, interval=0.1, cache_frame_data=False)
    plt.tight_layout()
    plt.show()


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryPlotter()
    try:
        plot_realtime(node)
    except KeyboardInterrupt:
        print("\n[TrajectoryPlotter] Shutting down...")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()