#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from geometry_msgs.msg import Twist
from std_msgs.msg import String
import threading
import time

class CalibrationDetector(Node):
    def __init__(self):
        super().__init__('calibration_detector')
        
        # Subscribers
        self.planned_path_sub = self.create_subscription(
            Path,
            '/planned_path',
            self.planned_path_callback,
            10
        )
        
        self.cmd_vel_sub = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )
        
        # Publisher untuk output kalibrasi
        self.calibration_pub = self.create_publisher(
            String,
            '/calibration_status',
            10
        )
        
        # State variables
        self.path_received = False
        self.monitoring_cmd_vel = False
        self.cmd_vel_was_non_zero = False
        self.last_cmd_vel = None
        
        # Timer untuk delay publikasi
        self.pending_calibration_timer = None
        
        self.get_logger().info('Calibration Detector Node started')
        
    def planned_path_callback(self, msg):
        """Callback ketika planned_path diterima"""
        self.get_logger().info('Planned path received, starting cmd_vel monitoring')
        self.path_received = True
        self.monitoring_cmd_vel = True
        self.cmd_vel_was_non_zero = False
        
        # Cancel pending calibration jika ada
        if self.pending_calibration_timer is not None:
            self.pending_calibration_timer.cancel()
            self.pending_calibration_timer = None
            self.get_logger().info('Cancelled pending calibration due to new planned path')
        
    def cmd_vel_callback(self, msg):
        """Callback untuk monitoring cmd_vel"""
        if not self.monitoring_cmd_vel:
            return
            
        # Cek apakah semua nilai cmd_vel adalah 0
        is_zero = (
            msg.linear.x == 0.0 and
            msg.linear.y == 0.0 and
            msg.linear.z == 0.0 and
            msg.angular.x == 0.0 and
            msg.angular.y == 0.0 and
            msg.angular.z == 0.0
        )
        
        # Cek apakah ada nilai non-zero
        is_non_zero = (
            msg.linear.x != 0.0 or
            msg.linear.y != 0.0 or
            msg.linear.z != 0.0 or
            msg.angular.x != 0.0 or
            msg.angular.y != 0.0 or
            msg.angular.z != 0.0
        )
        
        if is_non_zero:
            self.cmd_vel_was_non_zero = True
            self.get_logger().debug('cmd_vel non-zero detected')
            
        # Jika cmd_vel sekarang 0 dan sebelumnya pernah non-zero
        if is_zero and self.cmd_vel_was_non_zero:
            self.get_logger().info('cmd_vel returned to zero after non-zero values, scheduling calibration in 10 seconds')
            
            # Cancel timer sebelumnya jika ada
            if self.pending_calibration_timer is not None:
                self.pending_calibration_timer.cancel()
            
            # Buat timer baru untuk delay 10 detik
            self.pending_calibration_timer = threading.Timer(10.0, self.publish_calibration)
            self.pending_calibration_timer.start()
            
            # Reset state untuk monitoring selanjutnya
            self.reset_monitoring_state()
            
        self.last_cmd_vel = msg
    
    def publish_calibration(self):
        """Fungsi untuk publish kalibrasi setelah delay"""
        self.get_logger().info('Publishing calibration after 10 second delay')
        
        # Publish pesan kalibrasi
        calibration_msg = String()
        calibration_msg.data = "kalibrasi"
        self.calibration_pub.publish(calibration_msg)
        
        # Reset timer
        self.pending_calibration_timer = None
        
    def reset_monitoring_state(self):
        """Reset state setelah kalibrasi terdeteksi"""
        self.monitoring_cmd_vel = False
        self.cmd_vel_was_non_zero = False
        self.get_logger().info('Monitoring state reset, waiting for next planned_path')
    
    def destroy_node(self):
        """Override destroy_node untuk cleanup timer"""
        if self.pending_calibration_timer is not None:
            self.pending_calibration_timer.cancel()
            self.pending_calibration_timer = None
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    
    try:
        node = CalibrationDetector()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
