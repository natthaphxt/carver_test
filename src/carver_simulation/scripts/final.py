#!/usr/bin/python3

import rclpy
from rclpy.node import Node
import math
import numpy as np
import yaml
from std_msgs.msg import Float32
from std_srvs.srv import SetBool
from tf_transformations import euler_from_quaternion
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker


class Stanley(Node):
    def __init__(self):
        super().__init__("stanley_node")

        self.steering_pub = self.create_publisher(Float32, "/steering_angle", 10)
        self.speed_pub = self.create_publisher(Float32, "/target_speed", 10)
        self.path_viz_pub = self.create_publisher(Path, "/path_visualization", 10)
        self.target_marker_pub = self.create_publisher(Marker, "/target_point", 10)

        self.create_subscription(
            Odometry, "/state_estimator/pose", self.pose_callback, 10
        )
        self.create_service(SetBool, "/auto/enable", self.bool_service_callback)

        self.declare_parameter("k_heading", 5.0)
        self.declare_parameter("k_crosstrack", 1.0)
        self.declare_parameter("ks_gain", 0.1)
        self.declare_parameter("target_speed", 1.25)
        self.declare_parameter("max_steer", 0.6)
        self.declare_parameter("steering_sign", 1.0)
        self.declare_parameter(
            "path_file",
            "/home/carver/Downloads/carver_ws/src/carver_controller/path/trajectory.yaml",
        )

        self.k_heading = self.get_parameter("k_heading").value
        self.k_crosstrack = self.get_parameter("k_crosstrack").value
        self.ks = self.get_parameter("ks_gain").value
        self.target_speed = min(self.get_parameter("target_speed").value, 1.5)
        self.max_steer = self.get_parameter("max_steer").value
        self.steering_sign = self.get_parameter("steering_sign").value

        path_file = self.get_parameter("path_file").value
        self.current_x = self.current_y = self.current_yaw = self.current_speed = 0.0
        self.controller_enabled = False

        self.waypoints = self.load_path_from_yaml(path_file)
        if len(self.waypoints) > 0:
            self.publish_path_visualization()

        self.create_timer(0.02, self.control_loop)  # 50 Hz is safe
        self.create_timer(1.0, self.publish_path_visualization)

        self.get_logger().info(
            f"Stanley ready | {len(self.waypoints)} waypoints loaded"
        )

    def load_path_from_yaml(self, filepath):
        """Load waypoints from YAML file with robust format handling"""
        try:

            yaml_path = os.path.expanduser(filepath)

            with open(yaml_path, "r") as file:
                data = yaml.safe_load(file)

            # Extract waypoints based on common YAML formats
            if "waypoints" in data:
                waypoints_data = data["waypoints"]
            elif "path" in data:
                waypoints_data = data["path"]
            elif "poses" in data:
                waypoints_data = data["poses"]
            else:
                # Assume the data itself is a list of waypoints
                waypoints_data = data

            # Convert to numpy array
            waypoint_list = []
            for wp in waypoints_data:
                if isinstance(wp, dict):
                    # Handle dictionary format with x, y, and optional yaw
                    if "x" in wp and "y" in wp:
                        yaw = wp.get("yaw", 0.0)
                        waypoint_list.append([wp["x"], wp["y"], yaw])
                    elif "pose" in wp:
                        if "position" in wp["pose"]:
                            pos = wp["pose"]["position"]
                            yaw = wp.get("yaw", 0.0)
                            waypoint_list.append([pos["x"], pos["y"], yaw])
                        else:
                            yaw = wp["pose"].get("yaw", 0.0)
                            waypoint_list.append(
                                [wp["pose"]["x"], wp["pose"]["y"], yaw]
                            )
                    elif "position" in wp:
                        pos = wp["position"]
                        yaw = wp.get("yaw", 0.0)
                        waypoint_list.append([pos["x"], pos["y"], yaw])
                elif isinstance(wp, (list, tuple)) and len(wp) >= 2:
                    # Handle list format: [x, y] or [x, y, yaw]
                    if len(wp) >= 3:
                        waypoint_list.append([wp[0], wp[1], wp[2]])
                    else:
                        waypoint_list.append([wp[0], wp[1], 0.0])

            waypoints = np.array(waypoint_list)

            if len(waypoints) == 0:
                raise ValueError("No valid waypoints found in YAML file")

            self.get_logger().info(
                f"Loaded {len(waypoints)} waypoints from {yaml_path}"
            )
            self.get_logger().info(f"First waypoint: {waypoints[0]}")
            self.get_logger().info(f"Last waypoint: {waypoints[-1]}")

            return waypoints

        except FileNotFoundError:
            self.get_logger().error(f"Waypoint file not found: {filepath}")
            return self.use_default_waypoints()
        except Exception as e:
            self.get_logger().error(f"Failed to load waypoints from YAML: {e}")
            return self.use_default_waypoints()

    def use_default_waypoints(self):
        """Use default waypoints as fallback"""
        default_wps = np.array(
            [
                [0.0, 0.0, 0.0],
                [5.0, 0.0, 0.0],
                [10.0, 2.0, 0.0],
                [15.0, 2.0, 0.0],
                [20.0, 0.0, 0.0],
            ]
        )
        self.get_logger().warn("Using default waypoints")
        return default_wps

    def yaw_to_quaternion(self, yaw):
        s = math.sin(yaw / 2.0)
        c = math.cos(yaw / 2.0)
        return [0.0, 0.0, s, c]

    def publish_path_visualization(self):
        if len(self.waypoints) == 0:
            return
        path_msg = Path()
        path_msg.header.frame_id = "map"
        path_msg.header.stamp = self.get_clock().now().to_msg()
        for wp in self.waypoints:
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x = float(wp[0])
            pose.pose.position.y = float(wp[1])
            if len(wp) >= 3:
                q = self.yaw_to_quaternion(wp[2])
                (
                    pose.pose.orientation.x,
                    pose.pose.orientation.y,
                    pose.pose.orientation.z,
                    pose.pose.orientation.w,
                ) = q
            else:
                pose.pose.orientation.w = 1.0
            path_msg.poses.append(pose)
        self.path_viz_pub.publish(path_msg)

    def publish_target_marker(self, point):
        if point is None:
            return
        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "target_point"
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = point[0]
        marker.pose.position.y = point[1]
        marker.pose.position.z = 0.4
        marker.scale.x = marker.scale.y = marker.scale.z = 0.4
        marker.color.r = 1.0
        marker.color.a = 1.0
        self.target_marker_pub.publish(marker)

    def pose_callback(self, msg):
        # Position
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y

        # Speed (critical!)
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        self.current_speed = math.hypot(vx, vy)

        # Yaw
        q = msg.pose.pose.orientation
        self.current_yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]

    def bool_service_callback(self, request, response):
        self.controller_enabled = request.data
        response.success = True
        response.message = "Enabled" if self.controller_enabled else "Disabled"
        self.get_logger().info(response.message)
        if not self.controller_enabled:
            self.publish_commands(0.0, 0.0)
        return response

    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle

    def find_target_point(self):
        if len(self.waypoints) == 0:
            return None, None
        dists = np.hypot(
            self.waypoints[:, 0] - self.current_x, self.waypoints[:, 1] - self.current_y
        )
        closest = np.argmin(dists)
        idx = min(closest + 5, len(self.waypoints) - 1)
        return idx, self.waypoints[idx]


    def calculate_cross_track_error(self, idx):
        if idx >= len(self.waypoints) - 1:
            return 0.0

        a = self.waypoints[idx][:2]
        b = self.waypoints[idx + 1][:2]
        p = np.array([self.current_x, self.current_y])

        ab = b - a
        ap = p - a

        # Project robot position onto line segment
        proj = np.dot(ap, ab) / np.dot(ab, ab)
        proj = np.clip(proj, 0.0, 1.0)

        # Find closest point on segment
        closest = a + proj * ab

        # Vector from closest point to robot
        error = p - closest

        # Calculate signed perpendicular distance
        cross = ab[0] * error[1] - ab[1] * error[0]
        cte = cross / np.linalg.norm(ab)  

        return cte

    def calculate_heading_error(self, point):
        if point is None or len(point) < 3:
            return 0.0
        desired = point[2]
        return self.normalize_angle(desired - self.current_yaw)

    def stanley_control(self):
        idx, target = self.find_target_point()
        if target is None:
            return 0.0

        self.publish_target_marker(target)

        cte = self.calculate_cross_track_error(idx)
        heading_err = self.calculate_heading_error(target)
        print(f"heading_err: {heading_err}")

        # Use real current speed!
        speed = max(self.current_speed, 0.3)

        # FIXED: atan2(y, x) → atan2(k*cte, ks + v)
        crosstrack_term = math.atan2(self.k_crosstrack * cte, self.ks + speed)
        print(f"cross: {crosstrack_term}")
        steer = self.k_heading * heading_err + crosstrack_term
        steer = np.clip(steer, -self.max_steer, self.max_steer)

        self.get_logger().info(
            f"CTE: {cte:+.3f}  HE: {math.degrees(heading_err):+6.1f}°  "
            f"Steer: {self.steering_sign*math.degrees(steer):+6.1f}°  Spd: {speed:.2f}",
            throttle_duration_sec=0.5,
        )
        return steer

    def control_loop(self):
        if not self.controller_enabled:
            return
        steer = self.stanley_control()
        self.publish_commands(steer, self.target_speed)

    def publish_commands(self, steering_angle, speed):
        self.steering_pub.publish(
            Float32(data=self.steering_sign * float(steering_angle))
        )
        self.speed_pub.publish(Float32(data=float(speed)))


def main(args=None):
    rclpy.init(args=args)
    node = Stanley()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
