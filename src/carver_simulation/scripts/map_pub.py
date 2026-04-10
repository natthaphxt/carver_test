#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
import open3d as o3d
import numpy as np
import struct
import sys

class MapPublisher(Node):
    def __init__(self, map_file):
        super().__init__('map_publisher')
        
        # Load map
        self.get_logger().info(f'Loading map from: {map_file}')
        try:
            pcd = o3d.io.read_point_cloud(map_file)
            self.points = np.asarray(pcd.points)
            self.get_logger().info(f'Loaded {len(self.points)} points')
        except Exception as e:
            self.get_logger().error(f'Failed to load map: {e}')
            sys.exit(1)
        
        # Create publisher
        self.pub = self.create_publisher(PointCloud2, '/map_cloud', 10)
        
        # Publish periodically (every 2 seconds)
        self.timer = self.create_timer(2.0, self.publish_map)
        
        self.get_logger().info('Map publisher started - publishing to /map_cloud')
    
    def publish_map(self):
        """Publish map as PointCloud2"""
        msg = PointCloud2()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        
        # Define fields (x, y, z)
        msg.height = 1
        msg.width = len(self.points)
        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = msg.point_step * msg.width
        msg.is_dense = True
        
        # Convert points to bytes
        buffer = []
        for point in self.points:
            buffer.append(struct.pack('fff', point[0], point[1], point[2]))
        msg.data = b''.join(buffer)
        
        self.pub.publish(msg)

def main():
    rclpy.init()
    map_file = sys.argv[1] if len(sys.argv) > 1 else '/home/natthaphxt/carver_ws/map.pcd'
    node = MapPublisher(map_file)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
