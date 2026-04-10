#!/usr/bin/python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, PointCloud
from std_msgs.msg import Float32MultiArray
import numpy as np
import math
import time


class LinearNode(Node):
    def __init__(self):
        super().__init__("linear_node")
        print("Linear Node Initialized")
        
        # Create subscriptions
        self.create_subscription(PointCloud, "/front/edge_pos", self.front_lidar_callback, 10)
        self.create_subscription(PointCloud, "/back/edge_pos", self.back_lidar_callback, 10)
        self.create_subscription(LaserScan, "/front/scan", self.front_lidar_raw_callback, 10)
        self.create_subscription(LaserScan, "/back/scan", self.back_lidar_raw_callback, 10)
        self.create_subscription(Float32MultiArray, "/lidar_state", self.state_callback, 10)
        
        # Create publishers
        self.cmd_pub = self.create_publisher(Float32MultiArray, "/cmd_vel", 10)
        self.test_pub = self.create_publisher(Float32MultiArray, "/test", 10)

        # Sensor data
        self.front_dist = None
        self.back_dist = None
        self.front_dist_prev=0
        self.back_dist_prev=0
        self.front_side_dist = 0.75
        self.back_side_dist = 0.75
        self.front_space = None
        self.back_space = None
        self.ignore=0
        
        # Robot state
        self.direction = None
        self.is_active = None
        self.max_speed = None

        # Setup parameters
        self.setup_parameters()
        
        # PID controller settings
        self.setup_pid_controller()
        
        # Low-pass filter settings
        self.setup_low_pass_filter()

        # Create timer (10 Hz instead of 100 Hz to match 0.1 timer)
        self.create_timer(0.1, self.timer_callback)
        print("Timer created")
        
    def setup_parameters(self):
        """Setup and cache all parameters"""
        # Declare parameters
        self.declare_parameter("perfect_space", 0.25)
        self.declare_parameter("emergency_space", 0.05)
        self.declare_parameter("robot_width", 1.5)
        self.declare_parameter("panel_width", 1.0)
        self.declare_parameter("Kp", 20.0)
        
        # Cache parameters for better performance
        self.perfect_space = self.get_parameter("perfect_space").value
        self.emergency_space = self.get_parameter("emergency_space").value
        self.robot_width = self.get_parameter("robot_width").value
        self.panel_width = self.get_parameter("panel_width").value
        self.kp_correction = self.get_parameter("Kp").value
        
    def setup_pid_controller(self):
        """Setup PID controller with bounds"""
        self.kp = 0.025
        self.ki = 0.0
        self.kd = 0.0
        self.output_limits = 0.2 * np.pi
        
        # Add integral limits to prevent windup
        self.integral_limit = 100.0  # Prevent integral from growing too large
        
        self.previous_error = 0.0
        self.integral = 0.0
        self.previous_time = None
        
    def setup_low_pass_filter(self):
        """Setup 3rd order low-pass filter with proper bounds"""
        filter_cutoff_freq = 5.0  # Hz
        dt = 0.1  # Timer period
        
        # Calculate filter coefficient with bounds checking
        stage_cutoff = filter_cutoff_freq * (2.0 ** (1.0/3.0))
        denominator = dt + 1.0 / (2.0 * np.pi * stage_cutoff)
        
        # Ensure denominator is not zero or too small
        if abs(denominator) < 1e-10:
            denominator = 1e-10
            
        self.filter_alpha = float(dt / denominator)
        
        # Clamp filter alpha to reasonable bounds
        self.filter_alpha = np.clip(self.filter_alpha, 0.001, 0.999)
        
        # Filter state variables
        self.filtered_yaw_stage1 = 0.0
        self.filtered_yaw_stage2 = 0.0
        self.filtered_yaw_stage3 = 0.0
        self.filter_initialized = False
        
        print(f"Filter alpha: {self.filter_alpha:.6f}")
        
    def is_valid_number(self, value):
        """Check if a number is valid (not NaN or infinite)"""
        return not (math.isnan(value) or math.isinf(value))
        
    def sanitize_value(self, value, default=0.0, limits=None):
        """Sanitize a value to ensure it's valid and within limits"""
        if not self.is_valid_number(value):
            return default
            
        if limits is not None:
            value = np.clip(value, limits[0], limits[1])
            
        return value

    def timer_callback(self):
        """Main control loop - runs at 10 Hz"""
        if self.is_active:
            self.control_loop()

    def state_callback(self, msg: Float32MultiArray):
        """Handle robot state updates"""
        self.is_active = msg.data[0]
        self.max_speed = abs(msg.data[1])
        self.direction = msg.data[1]
        
        if msg.data[0] == 1:
            # Stop the robot when activated and reset controllers
            self.publish_velocity(0.0, 0.0)
            self.reset()

    def front_lidar_callback(self, msg: PointCloud):
        """Get front wall distance"""
        if msg.points:
            self.front_dist = self.sanitize_value(msg.points[1].x, limits=(0.01, 10.0))
            # if(float(self.front_dist)<0.25 or float(self.front_dist)>0.75):
            #     self.ignore=1
                
            # else:
            #     self.ignore=0
            #     self.front_dist_prev=self.front_dist_prev

    def back_lidar_callback(self, msg: PointCloud):
        """Get back wall distance"""
        if msg.points:
            self.back_dist = self.sanitize_value(msg.points[1].x, limits=(0.01, 10.0))
            # if ( float(self.front_dist)<0.25 or float(self.back_dist)>0.75):
            #     self.ignore=1
                
            # else:
            #     self.ignore=0
            #     self.back_dist_prev=self.back_dist_prev


    def front_lidar_raw_callback(self, msg: LaserScan):
        """Get front side distance from raw lidar"""
        if len(msg.ranges) > 539:
            # self.front_side_dist = self.sanitize_value(float(msg.ranges[539]), limits=(0.01, 10.0))
            self.front_side_dist=0.75

    def back_lidar_raw_callback(self, msg: LaserScan):
        """Get back side distance from raw lidar"""
        if len(msg.ranges) > 539:
            # self.back_side_dist = self.sanitize_value(float(msg.ranges[539]), limits=(0.01, 10.0))
            self.back_side_dist=0.75

    def apply_low_pass_filter(self, new_value):
        """Apply 3rd order low-pass filter with safety checks"""
        # Sanitize input
        new_value = self.sanitize_value(new_value, limits=(-180.0, 180.0))
        
        self.get_logger().info(f"filter_alpha: {self.filter_alpha:.3f}")
        
        if not self.filter_initialized:
            # Initialize all stages with the first value
            self.filtered_yaw_stage1 = new_value
            self.filtered_yaw_stage2 = new_value
            self.filtered_yaw_stage3 = new_value
            self.filter_initialized = True
            return new_value

        # Apply three cascaded first-order filters with safety checks
        stage1_new = self.filter_alpha * new_value + (1 - self.filter_alpha) * self.filtered_yaw_stage1
        self.filtered_yaw_stage1 = self.sanitize_value(stage1_new, 
                                                      default=self.filtered_yaw_stage1,
                                                      limits=(-180.0, 180.0))
        
        stage2_new = self.filter_alpha * self.filtered_yaw_stage1 + (1 - self.filter_alpha) * self.filtered_yaw_stage2
        self.filtered_yaw_stage2 = self.sanitize_value(stage2_new, 
                                                      default=self.filtered_yaw_stage2,
                                                      limits=(-180.0, 180.0))
        
        stage3_new = self.filter_alpha * self.filtered_yaw_stage2 + (1 - self.filter_alpha) * self.filtered_yaw_stage3
        self.filtered_yaw_stage3 = self.sanitize_value(stage3_new, 
                                                      default=self.filtered_yaw_stage3,
                                                      limits=(-180.0, 180.0))
        
        return self.filtered_yaw_stage3
        
    def control_loop(self):
        """Main control algorithm"""
        if((float(self.front_dist)<0.25 or float(self.front_dist)>0.75) or( float(self.front_dist)<0.25 or float(self.back_dist)>0.75)):
                self.ignore=1
                
        else:
            self.ignore=0
            self.front_dist_prev=self.front_dist_prev
            self.back_dist_prev=self.back_dist_prev
            
        # Check if we have all sensor data
        if (self.front_dist is None or self.back_dist is None or 
            self.front_side_dist is None or self.back_side_dist is None):
            print("Waiting for sensor data...")
            return

        # Step 1: Calculate raw yaw correction angle
        yaw_deg_raw = self.compute_yaw_correction()
        yaw_deg_raw = self.sanitize_value(yaw_deg_raw, limits=(-45.0, 45.0))
        self.get_logger().info(f"Final_deg_before_fil: {yaw_deg_raw:.3f}")
        
        # Step 2: Apply low-pass filter to smooth the angle
        yaw_deg_filtered = self.apply_low_pass_filter(yaw_deg_raw)
        self.get_logger().info(f"Final_deg_after_fil: {yaw_deg_filtered:.3f}")

        # Step 3: Use PID controller to get angular velocity
        omega = self.compute_pid_output(yaw_deg_filtered)
        
        # Step 4: Convert to wheel velocities
        left_vel, right_vel = self.compute_wheel_velocities(omega)
        
        # Step 5: Check for emergency stop conditions
        # if self.check_emergency_stop():
        #     self.publish_velocity(0.0, 0.0)
        # else:
        self.publish_velocity(left_vel, right_vel)

    def compute_yaw_correction(self):
        """Calculate the yaw correction angle based on wall distances"""
        front = self.sanitize_value(self.front_dist, limits=(0.01, 10.0))
        back = self.sanitize_value(self.back_dist, limits=(0.01, 10.0))
        
        # Create reference vector (perfectly parallel to wall)
        ref_vector = np.array([0, 0.30])
        
        # Create actual vector based on front-back distance difference
        actual_vector = np.array([front - back, 0.30])
        
        # Calculate angle between vectors using dot product with safety checks
        ref_norm = np.linalg.norm(ref_vector)
        actual_norm = np.linalg.norm(actual_vector)
        
        if ref_norm < 1e-10 or actual_norm < 1e-10:
            return 0.0
            
        cos_theta = np.dot(ref_vector, actual_vector) / (ref_norm * actual_norm)
        cos_theta = np.clip(cos_theta, -1.0, 1.0)  # Ensure valid range for arccos
        
        theta_deg = np.degrees(np.arccos(cos_theta))
        
        # Determine sign of angle using cross product
        cross_product = np.cross(ref_vector, actual_vector)
        if ((cross_product < 0) and (self.direction > 0)) or ((cross_product > 0) and (self.direction < 0)):
            theta_deg = -theta_deg
        
        # Log distances for debugging
        self.get_logger().info(f"--------------------------------------")
        self.get_logger().info(f"ignore: {self.ignore:.3f}")
        self.get_logger().info(f"Front: {front:.3f}, Back: {back:.3f}")
        self.get_logger().info(f"cos_theta: {cos_theta:.3f}")
        self.get_logger().info(f"pure_theta: {theta_deg:.3f}")
        
        # Apply space-based correction
        theta_deg = np.clip(theta_deg, -15.0, 15.0)
        
        theta_deg = self.apply_space_correction(theta_deg)
        
        return self.sanitize_value(theta_deg, limits=(-45.0, 45.0))

    def apply_space_correction(self, theta_deg):
        """Adjust yaw angle based on distance from perfect spacing"""
        # Calculate spaces from walls with safety checks
        if self.front_side_dist is not None and self.front_dist is not None:
            self.front_space = abs(self.front_side_dist - self.front_dist)
        else:
            self.front_space = self.perfect_space
            
        if self.back_side_dist is not None and self.back_dist is not None:
            self.back_space = abs(self.back_side_dist - self.back_dist)
        else:
            self.back_space = self.perfect_space
        
        # Sanitize spaces
        self.front_space = self.sanitize_value(self.front_space, limits=(0.01, 5.0))
        self.back_space = self.sanitize_value(self.back_space, limits=(0.01, 5.0))
        
        # Apply correction based on direction
        if self.direction > 0:
            # Moving forward - use front space
            space_error = abs(self.front_space - self.perfect_space)
            space_error = self.sanitize_value(space_error, limits=(0.0, 2.0))
            
            if self.front_space < self.perfect_space:
                theta_deg -= space_error * self.kp_correction
            elif self.front_space > self.perfect_space:
                theta_deg += space_error * self.kp_correction
                
        elif self.direction < 0:
            # Moving backward - use back space
            space_error = abs(self.back_space - self.perfect_space)
            space_error = self.sanitize_value(space_error, limits=(0.0, 2.0))
            
            if self.back_space < self.perfect_space:
                theta_deg += space_error * self.kp_correction
            elif self.back_space > self.perfect_space:
                theta_deg -= space_error * self.kp_correction
        
        return theta_deg

    def compute_pid_output(self, error):
        """PID controller with anti-windup and bounds checking"""
        error = self.sanitize_value(error, limits=(-180.0, 180.0))
        
        current_time = time.time()

        # Calculate time step with bounds
        if self.previous_time is None:
            dt = 0.1
        else:
            dt = current_time - self.previous_time
            dt = max(dt, 0.001)  # Prevent division by zero or negative dt

        # PID calculations with safety checks
        P = self.kp * error
        P = self.sanitize_value(P, limits=(-10.0, 10.0))
        
        # Integral with anti-windup
        self.integral += error * dt
        self.integral = self.sanitize_value(self.integral, limits=(-self.integral_limit, self.integral_limit))
        I = self.ki * self.integral
        I = self.sanitize_value(I, limits=(-10.0, 10.0))
        
        # Derivative with safety checks
        if self.previous_error is not None:
            derivative = (error - self.previous_error) / dt
            derivative = self.sanitize_value(derivative, limits=(-1000.0, 1000.0))
        else:
            derivative = 0.0
            
        D = self.kd * derivative
        D = self.sanitize_value(D, limits=(-10.0, 10.0))
        
        output = P + I + D
        output = self.sanitize_value(output, limits=(-self.output_limits, self.output_limits))

        # Apply output limits with anti-windup
        if abs(output) > self.output_limits:
            output = np.clip(output, -self.output_limits, self.output_limits)
            # Reduce integral to prevent windup
            if abs(self.integral) > 0:
                self.integral *= 0.9

        # Update for next iteration
        self.previous_error = error
        self.previous_time = current_time
        
        self.get_logger().info(f"error: {error:.3f}")
        self.get_logger().info(f"P: {P:.3f}")
        self.get_logger().info(f"I: {I:.3f}")
        self.get_logger().info(f"D: {D:.3f}")
        self.get_logger().info(f"PID output: {output:.3f}")
        self.get_logger().info(f"--------------------------------------")
        
        return -output  # Negative for control convention

    def compute_wheel_velocities(self, omega):
        """Convert linear and angular velocity to left/right wheel speeds"""
        omega = self.sanitize_value(omega, limits=(-2.0, 2.0))
        
        base_velocity = 0.15  # 0.1 * 0.9
        wheel_base = 0.75
        
        # Set velocity direction
        if self.direction > 0:
            linear_vel = base_velocity
            omega_contribution = omega * wheel_base / 2.0
            left_vel = linear_vel - omega_contribution
            right_vel = linear_vel + omega_contribution
        else:
            linear_vel = -base_velocity
            omega_contribution = omega * wheel_base / 2.0
            left_vel = linear_vel + omega_contribution
            right_vel = linear_vel - omega_contribution
        
        # Sanitize final velocities
        left_vel = self.sanitize_value(left_vel, limits=(-1.0, 1.0))
        right_vel = self.sanitize_value(right_vel, limits=(-1.0, 1.0))
            
        if (self.ignore==1):
            left_vel=base_velocity/2.0
            right_vel=base_velocity/2.0
            if (self.direction==-1):
                left_vel*=-1
                right_vel*=-1
        return left_vel, right_vel

    def check_emergency_stop(self):
        """Check if robot should stop due to safety constraints"""
        if self.front_space is None or self.back_space is None:
            return True
            
        available_width = self.robot_width - self.panel_width
        
        emergency_conditions = [
            self.front_space <= self.emergency_space,
            self.back_space <= self.emergency_space,
            (available_width - self.front_space) <= self.emergency_space,
            (available_width - self.back_space) <= self.emergency_space
        ]
        
        return any(emergency_conditions)

    def publish_velocity(self, left_vel, right_vel):
        """Send velocity commands to the robot"""
        # Final safety check
        left_vel = self.sanitize_value(left_vel, limits=(-1.0, 1.0))
        right_vel = self.sanitize_value(right_vel, limits=(-1.0, 1.0))
        
        msg = Float32MultiArray()
        msg.data = [float(left_vel), float(right_vel)]
        self.cmd_pub.publish(msg)

    def reset(self):
        """Reset all controller states"""
        # Reset PID controller
        self.previous_error = 0.0
        self.integral = 0.0
        self.previous_time = None

        # Reset low-pass filter
        self.filtered_yaw_stage1 = 0.0
        self.filtered_yaw_stage2 = 0.0
        self.filtered_yaw_stage3 = 0.0
        self.filter_initialized = False
        
        print("Controllers reset")


def main(args=None):
    rclpy.init(args=args)
    node = LinearNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("Shutting down...")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()