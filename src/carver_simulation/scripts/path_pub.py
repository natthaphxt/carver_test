#!/usr/bin/env python3
"""
ROS 2 node to publish a path from saved waypoints to RViz2
"""
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
import json
import pickle
import sys
import numpy as np

class PathPublisher(Node):
    def __init__(self, waypoints_file):
        super().__init__('path_publisher')
        
        # Create publisher
        self.path_pub = self.create_publisher(Path, '/planned_path', 10)
        
        # Load waypoints
        self.waypoints = self.load_waypoints(waypoints_file)
        
        if not self.waypoints:
            self.get_logger().error('No waypoints loaded! Exiting...')
            sys.exit(1)
        
        self.get_logger().info(f'Loaded {len(self.waypoints)} waypoints')
        
        # Create timer to publish path periodically
        self.timer = self.create_timer(1.0, self.publish_path)
        
        self.get_logger().info('Path publisher node started')
    
    def load_waypoints(self, filename):
        """Load waypoints from file"""
        try:
            if filename.endswith('.json'):
                with open(filename, 'r') as f:
                    data = json.load(f)
                    return data['waypoints']
            elif filename.endswith('.pkl'):
                with open(filename, 'rb') as f:
                    return pickle.load(f)
            else:
                self.get_logger().error(f'Unsupported file format: {filename}')
                return []
        except Exception as e:
            self.get_logger().error(f'Failed to load waypoints: {e}')
            return []
    
    def publish_path(self):
        """Publish the path message"""
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = 'map'
        
        for i, wp in enumerate(self.waypoints):
            pose = PoseStamped()
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.header.frame_id = 'map'
            
            pose.pose.position.x = float(wp[0])
            pose.pose.position.y = float(wp[1])
            pose.pose.position.z = float(wp[2])
            
            # Calculate orientation to face next waypoint
            if i < len(self.waypoints) - 1:
                dx = self.waypoints[i+1][0] - wp[0]
                dy = self.waypoints[i+1][1] - wp[1]
                yaw = np.arctan2(dy, dx)
                
                # Convert yaw to quaternion
                pose.pose.orientation.z = np.sin(yaw / 2.0)
                pose.pose.orientation.w = np.cos(yaw / 2.0)
            else:
                # Last waypoint keeps same orientation
                pose.pose.orientation.w = 1.0
            
            path_msg.poses.append(pose)
        
        self.path_pub.publish(path_msg)
        
        # Log only occasionally
        if not hasattr(self, 'log_counter'):
            self.log_counter = 0
        self.log_counter += 1
        if self.log_counter % 10 == 0:
            self.get_logger().info(f'Publishing path with {len(path_msg.poses)} poses')


def main(args=None):
    # Import here to avoid issues
    global np
    
    rclpy.init(args=args)
    
    # Get waypoints file from command line or use default
    if len(sys.argv) > 1:
        waypoints_file = sys.argv[1]
    else:
        waypoints_file = 'path_waypoints.json'
    
    node = PathPublisher(waypoints_file)
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
