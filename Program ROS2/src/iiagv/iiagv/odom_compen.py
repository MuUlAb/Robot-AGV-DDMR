#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from geometry_msgs.msg import Pose, Quaternion  # Perbaikan: import dari geometry_msgs.msg
import tf2_ros
from tf2_ros import TransformException
import math
import copy

class OdometryCompensation(Node):
    def __init__(self):
        super().__init__('odom_compen')
        
        # QoS profile for odometry
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # Subscribers
        self.odom_sub = self.create_subscription(
            Odometry, '/odometry/filtered', self.odometry_callback, qos_profile)
        
        self.calibration_sub = self.create_subscription(
            String, '/calibration_status', self.calibration_callback, 10)
        
        # Publisher
        self.odom_pub = self.create_publisher(
            Odometry, '/odometry/compensation', qos_profile)
        
        # TF2 Buffer and Listener
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        # Compensation parameters
        self.calibrated = False
        self.x_offset = 0.0
        self.y_offset = 0.0
        self.yaw_offset = 0.0
        
        # Store latest odometry for calibration
        self.latest_odom = None
        
        self.get_logger().info('Odometry Compensation Node initialized')
        self.get_logger().info('Send "kalibrasi" to /calibration_status to calibrate')
        
    def odometry_callback(self, msg):
        """Process odometry and apply compensation if calibrated"""
        # Store latest odometry message
        self.latest_odom = msg
        
        # Always create output (passthrough or compensated)
        compensated_odom = copy.deepcopy(msg)
        
        if self.calibrated:
            # Apply pre-calculated offset to odometry/filtered
            compensated_odom.pose.pose.position.x = msg.pose.pose.position.x + self.x_offset
            compensated_odom.pose.pose.position.y = msg.pose.pose.position.y + self.y_offset
            
            # Apply yaw offset
            original_yaw = self.quaternion_to_yaw(msg.pose.pose.orientation)
            compensated_yaw = self.normalize_angle(original_yaw + self.yaw_offset)
            compensated_odom.pose.pose.orientation = self.yaw_to_quaternion(compensated_yaw)
        
        # Remove TF frame information - clear frame_id and child_frame_id
        compensated_odom.header.frame_id = ""
        compensated_odom.child_frame_id = ""
        
        # Publish result (passthrough or compensated)
        self.odom_pub.publish(compensated_odom)
        
    def calibration_callback(self, msg):
        """Handle calibration trigger"""
        if msg.data.lower() == "kalibrasi":
            self.get_logger().info('Kalibrasi triggered - calculating offset...')
            self.perform_calibration()
            
    def perform_calibration(self):
        """Calculate offset between base_footprint (TF) and current odometry"""
        try:
            # Get current base_footprint pose from TF (ground truth)
            tf_pose = self.get_tf_pose()
            if tf_pose is None:
                self.get_logger().error('Failed to get TF pose - calibration aborted')
                return
            
            # Use latest odometry data instead of wait_for_message
            if self.latest_odom is None:
                self.get_logger().error('No odometry data available - calibration aborted')
                return
            
            odom_msg = self.latest_odom
            
            # Calculate offset: TF_ground_truth - odometry_current
            self.x_offset = tf_pose.position.x - odom_msg.pose.pose.position.x
            self.y_offset = tf_pose.position.y - odom_msg.pose.pose.position.y
            
            tf_yaw = self.quaternion_to_yaw(tf_pose.orientation)
            odom_yaw = self.quaternion_to_yaw(odom_msg.pose.pose.orientation)
            self.yaw_offset = self.normalize_angle(tf_yaw - odom_yaw)
            
            # Activate compensation
            self.calibrated = True
            
            # Log calibration results
            self.get_logger().info('=== KALIBRASI BERHASIL ===')
            self.get_logger().info(f'Odometry saat ini - X: {odom_msg.pose.pose.position.x:.6f}, '
                                 f'Y: {odom_msg.pose.pose.position.y:.6f}, Yaw: {odom_yaw:.6f}')
            self.get_logger().info(f'TF ground truth   - X: {tf_pose.position.x:.6f}, '
                                 f'Y: {tf_pose.position.y:.6f}, Yaw: {tf_yaw:.6f}')
            self.get_logger().info(f'Offset terhitung  - X: {self.x_offset:.6f}, '
                                 f'Y: {self.y_offset:.6f}, Yaw: {self.yaw_offset:.6f}')
            self.get_logger().info('Kompensasi AKTIF - /odometry/compensation akan sama dengan base_footprint')
            
        except Exception as e:
            self.get_logger().error(f'Kalibrasi gagal: {e}')
            
    def get_tf_pose(self):
        """Get current base_footprint pose from TF"""
        try:
            transform = self.tf_buffer.lookup_transform(
                'map', 'base_footprint', rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.5))
            
            # Convert to Pose
            pose = Pose()
            pose.position.x = transform.transform.translation.x  
            pose.position.y = transform.transform.translation.y
            pose.position.z = transform.transform.translation.z
            pose.orientation = transform.transform.rotation
            return pose
            
        except TransformException as ex:
            self.get_logger().debug(f'TF lookup failed: {ex}')
            return None
    
    def quaternion_to_yaw(self, q):
        """Convert quaternion to yaw"""
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    
    def yaw_to_quaternion(self, yaw):
        """Convert yaw to quaternion"""
        q = Quaternion()  # Sudah diimpor dengan benar
        q.x = q.y = 0.0
        q.z = math.sin(yaw / 2.0)
        q.w = math.cos(yaw / 2.0)
        return q
    
    def normalize_angle(self, angle):
        """Normalize angle to [-pi, pi]"""
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

def main(args=None):
    rclpy.init(args=args)
    node = OdometryCompensation()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
