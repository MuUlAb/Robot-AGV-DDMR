#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int16
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped, Quaternion, Twist, PoseWithCovarianceStamped
from sensor_msgs.msg import JointState
import math
import tf2_ros
import numpy as np

class DDMROdometry(Node):
    def __init__(self):
        super().__init__('ddmr_odometry')
        
        # Declare parameters with default values
        self.declare_parameter('wheel_separation', 0.253)
        self.declare_parameter('left_wheel_diameter', 0.1105)
        self.declare_parameter('right_wheel_diameter', 0.1105)
        self.declare_parameter('left_ticks_per_revolution', 893)
        self.declare_parameter('right_ticks_per_revolution', 893)
        self.declare_parameter('publish_frequency', 20.0)
        self.declare_parameter('publish_tf', False)
        self.declare_parameter('odom_frame_id', 'odom')
        self.declare_parameter('base_frame_id', 'base_footprint')
        self.declare_parameter('max_tick_diff', 5000)  # Maximum reasonable tick difference
        
        # Get parameters
        self.wheel_separation = self.get_parameter('wheel_separation').value
        self.left_wheel_diameter = self.get_parameter('left_wheel_diameter').value
        self.right_wheel_diameter = self.get_parameter('right_wheel_diameter').value
        self.left_ticks_per_revolution = self.get_parameter('left_ticks_per_revolution').value
        self.right_ticks_per_revolution = self.get_parameter('right_ticks_per_revolution').value
        self.publish_frequency = self.get_parameter('publish_frequency').value
        self.publish_tf = self.get_parameter('publish_tf').value
        self.odom_frame_id = self.get_parameter('odom_frame_id').value
        self.base_frame_id = self.get_parameter('base_frame_id').value
        self.max_tick_diff = self.get_parameter('max_tick_diff').value
        
        # Calculate meters per tick
        self.left_meters_per_tick = (math.pi * self.left_wheel_diameter) / self.left_ticks_per_revolution
        self.right_meters_per_tick = (math.pi * self.right_wheel_diameter) / self.right_ticks_per_revolution
        
        # Variables for odometry
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.last_left_ticks = 0
        self.last_right_ticks = 0
        self.first_reading = True
        
        # Variables for velocity calculation
        self.last_time = self.get_clock().now()
        self.linear_velocity = 0.0
        self.angular_velocity = 0.0
        
        # Create subscribers
        self.left_sub = self.create_subscription(
            Int16,
            '/encoder/left',
            self.left_ticks_callback,
            10)  # Increased queue size
        self.right_sub = self.create_subscription(
            Int16,
            '/encoder/right',
            self.right_ticks_callback,
            10)  # Increased queue size
        
        # Add subscriber for initial pose
        self.initial_pose_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/initialposes',  # Standard RViz topic name
            self.initial_pose_callback,
            1)
            
        # Create publishers
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.joint_state_pub = self.create_publisher(JointState, 'joint_states', 10)
        
        # Create tf2 broadcaster
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        
        # Store the latest ticks
        self.current_left_ticks = 0
        self.current_right_ticks = 0
        self.new_left_data = False
        self.new_right_data = False
        
        # Data validation
        self.last_encoder_time = self.get_clock().now()
        self.encoder_timeout = 1.0  # seconds
        
        # Create timer for publishing odometry
        timer_period = 1.0 / self.publish_frequency
        self.create_timer(timer_period, self.publish_odometry)
        self.create_timer(timer_period, self.publish_joint_states)
        
        # Improved covariance matrices
        self.pose_covariance = np.diag([0.001, 0.001, 0.001, 0.001, 0.001, 0.01]).flatten()
        self.twist_covariance = np.diag([0.001, 0.001, 0.001, 0.001, 0.001, 0.01]).flatten()
        
        self.get_logger().info('DDMR Odometry node has been started')
        self.get_logger().info(f'Wheel separation: {self.wheel_separation}m')
        self.get_logger().info(f'Publish frequency: {self.publish_frequency}Hz')
        self.get_logger().info(f'Publishing TF: {self.publish_tf}')

    def euler_to_quaternion(self, roll, pitch, yaw):
        """Convert Euler angles to quaternion."""
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)

        q = Quaternion()
        q.w = cr * cp * cy + sr * sp * sy
        q.x = sr * cp * cy - cr * sp * sy
        q.y = cr * sp * cy + sr * cp * sy
        q.z = cr * cp * sy - sr * sp * cy
        
        return q

    def quaternion_to_euler(self, q):
        """Convert quaternion to Euler angles (roll, pitch, yaw)."""
        # Roll (x-axis rotation)
        sinr_cosp = 2 * (q.w * q.x + q.y * q.z)
        cosr_cosp = 1 - 2 * (q.x * q.x + q.y * q.y)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        # Pitch (y-axis rotation)
        sinp = 2 * (q.w * q.y - q.z * q.x)
        if abs(sinp) >= 1:
            pitch = math.copysign(math.pi / 2, sinp)
        else:
            pitch = math.asin(sinp)

        # Yaw (z-axis rotation)
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        return roll, pitch, yaw

    def initial_pose_callback(self, msg):
        """Callback for initial pose message."""
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        
        _, _, self.theta = self.quaternion_to_euler(msg.pose.pose.orientation)
        
        # Reset velocities
        self.linear_velocity = 0.0
        self.angular_velocity = 0.0
        
        # Reset encoder readings
        self.first_reading = True
        
        self.get_logger().info(f'Initial pose set to: x={self.x:.3f}, y={self.y:.3f}, theta={math.degrees(self.theta):.1f}°')

    def handle_tick_overflow(self, current_tick, last_tick):
        """Handle encoder tick overflow for 16-bit signed integers."""
        diff = current_tick - last_tick
        
        # Handle 16-bit signed integer overflow
        if diff > 32767:
            diff -= 65536
        elif diff < -32768:
            diff += 65536
            
        return diff

    def validate_encoder_data(self, left_diff, right_diff):
        """Validate encoder data for reasonable values."""
        if abs(left_diff) > self.max_tick_diff or abs(right_diff) > self.max_tick_diff:
            self.get_logger().warning(f'Large encoder jump detected: L={left_diff}, R={right_diff}')
            return False
        return True

    def left_ticks_callback(self, msg):
        """Callback for left encoder ticks."""
        self.current_left_ticks = msg.data
        self.new_left_data = True
        self.last_encoder_time = self.get_clock().now()

    def right_ticks_callback(self, msg):
        """Callback for right encoder ticks."""
        self.current_right_ticks = msg.data
        self.new_right_data = True
        self.last_encoder_time = self.get_clock().now()

    def publish_joint_states(self):
        """Publish joint states based on encoder ticks."""
        # Calculate wheel rotations in radians
        left_wheel_rotation = 2 * math.pi * (self.current_left_ticks / self.left_ticks_per_revolution)
        right_wheel_rotation = 2 * math.pi * (self.current_right_ticks / self.right_ticks_per_revolution)

        joint_state_msg = JointState()
        joint_state_msg.header.stamp = self.get_clock().now().to_msg()
        joint_state_msg.name = ['left_wheel_joint', 'right_wheel_joint']
        joint_state_msg.position = [left_wheel_rotation, right_wheel_rotation]
        joint_state_msg.velocity = []  # Could add wheel velocities here
        joint_state_msg.effort = []

        self.joint_state_pub.publish(joint_state_msg)

    def publish_odometry(self):
        """Main odometry calculation and publishing function."""
        current_time = self.get_clock().now()
        
        # Check if we have recent encoder data
        if not (self.new_left_data and self.new_right_data):
            return
            
        # Check for encoder timeout
        time_since_encoder = (current_time - self.last_encoder_time).nanoseconds / 1e9
        if time_since_encoder > self.encoder_timeout:
            self.get_logger().warning('Encoder data timeout')
            return

        if self.first_reading:
            self.last_left_ticks = self.current_left_ticks
            self.last_right_ticks = self.current_right_ticks
            self.last_time = current_time
            self.first_reading = False
            return

        # Calculate time difference
        dt = (current_time - self.last_time).nanoseconds / 1e9
        if dt <= 0:
            return

        # Calculate ticks difference with overflow handling
        left_ticks_diff = self.handle_tick_overflow(self.current_left_ticks, self.last_left_ticks)
        right_ticks_diff = self.handle_tick_overflow(self.current_right_ticks, self.last_right_ticks)

        # Validate encoder data
        if not self.validate_encoder_data(left_ticks_diff, right_ticks_diff):
            # Skip this iteration if data seems invalid
            return

        # Convert ticks to distance
        left_distance = left_ticks_diff * self.left_meters_per_tick
        right_distance = right_ticks_diff * self.right_meters_per_tick

        # Calculate center distance and rotation
        distance = (left_distance + right_distance) / 2.0
        rotation = (right_distance - left_distance) / self.wheel_separation

        # Calculate velocities
        self.linear_velocity = distance / dt
        self.angular_velocity = rotation / dt

        # Update pose using improved kinematics
        self.update_pose(distance, rotation)

        # Create quaternion from theta
        q = self.euler_to_quaternion(0, 0, self.theta)

        # Publish transform if enabled
        if self.publish_tf:
            self.publish_transform(current_time, q)

        # Create and publish odometry message
        self.publish_odometry_message(current_time, q)

        # Update last values
        self.last_left_ticks = self.current_left_ticks
        self.last_right_ticks = self.current_right_ticks
        self.last_time = current_time
        self.new_left_data = False
        self.new_right_data = False

    def update_pose(self, distance, rotation):
        """Update robot pose using differential drive kinematics."""
        if abs(rotation) < 1e-6:
            # Straight line motion
            delta_x = distance * math.cos(self.theta)
            delta_y = distance * math.sin(self.theta)
        else:
            # Circular arc motion
            radius = distance / rotation
            delta_x = radius * (math.sin(self.theta + rotation) - math.sin(self.theta))
            delta_y = radius * (math.cos(self.theta) - math.cos(self.theta + rotation))

        self.x += delta_x
        self.y += delta_y
        self.theta += rotation
        
        # Normalize angle to [-pi, pi]
        self.theta = math.atan2(math.sin(self.theta), math.cos(self.theta))

    def publish_transform(self, current_time, quaternion):
        """Publish TF transform."""
        t = TransformStamped()
        t.header.stamp = current_time.to_msg()
        t.header.frame_id = self.odom_frame_id
        t.child_frame_id = self.base_frame_id
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation = quaternion

        self.tf_broadcaster.sendTransform(t)

    def publish_odometry_message(self, current_time, quaternion):
        """Publish odometry message."""
        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = self.odom_frame_id
        odom.child_frame_id = self.base_frame_id

        # Set position
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation = quaternion

        # Set velocity
        odom.twist.twist.linear.x = self.linear_velocity
        odom.twist.twist.linear.y = 0.0
        odom.twist.twist.angular.z = self.angular_velocity

        # Set covariance
        odom.pose.covariance = self.pose_covariance.tolist()
        odom.twist.covariance = self.twist_covariance.tolist()

        self.odom_pub.publish(odom)

def main(args=None):
    rclpy.init(args=args)
    node = DDMROdometry()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
