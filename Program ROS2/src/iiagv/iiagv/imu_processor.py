#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Quaternion, Vector3
import math

class IMUProcessor(Node):
    def __init__(self):
        super().__init__('imu_processor')
        
        # Parameter untuk mengontrol arah orientasi
        self.declare_parameter('invert_yaw', True)  # Default: balik arah yaw
        self.declare_parameter('invert_gyro_z', False)  # Default: tidak balik gyro z
        
        self.invert_yaw = self.get_parameter('invert_yaw').get_parameter_value().bool_value
        self.invert_gyro_z = self.get_parameter('invert_gyro_z').get_parameter_value().bool_value
        
        # Subscriber untuk data IMU mentah
        self.raw_imu_sub = self.create_subscription(
            String,
            '/imu/raw',
            self.raw_imu_callback,
            10
        )
        
        # Publisher untuk data IMU terformat
        self.imu_pub = self.create_publisher(Imu, '/imu', 10)
        
        # Frame ID untuk IMU
        self.frame_id = 'imu_link'
        
        # Covariance matrices (3x3 flattened to 9 elements)
        # Covariance untuk orientation (roll, pitch, yaw)
        self.orientation_covariance = [
            0.001, 0.0,   0.0,
            0.0,   0.001, 0.0,
            0.0,   0.0,   0.01   # Yaw memiliki covariance lebih besar karena dari data
        ]
        
        # Covariance untuk angular velocity (x, y, z)
        self.angular_velocity_covariance = [
            0.0,   0.0, 0.0,
            0.0,   0.0, 0.0,
            0.0,   0.0, 0.001   # Hanya gyro z yang tersedia
        ]
        
        # Covariance untuk linear acceleration (x, y, z)
        self.linear_acceleration_covariance = [
            0.001, 0.0,   0.0,
            0.0,   0.001, 0.0,
            0.0,   0.0,   0.001
        ]
        
        # Variabel untuk tracking yaw
        self.last_yaw = 0.0
        self.cumulative_yaw = 0.0
        self.first_yaw = True
        
        self.get_logger().info(f'IMU Processor Node has been started')
        self.get_logger().info(f'Invert yaw: {self.invert_yaw}, Invert gyro Z: {self.invert_gyro_z}')
        
    def euler_to_quaternion(self, roll, pitch, yaw):
        """Convert Euler angles (in radians) to quaternion."""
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
    
    def normalize_angle(self, angle):
        """Normalize angle to [-pi, pi] range."""
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle
    
    def raw_imu_callback(self, msg):
        """Process raw IMU data and publish formatted IMU message."""
        try:
            # Parse data dari string
            data = msg.data.strip()
            
            # Split data berdasarkan koma
            parts = data.split(',')
            
            if len(parts) < 5:
                self.get_logger().warning(f'Data IMU tidak lengkap: {data}')
                return
            
            # Extract data (konversi ke float)
            accel_x = float(parts[0])      # m/s²
            accel_y = float(parts[1])      # m/s²
            accel_z = float(parts[2])      # m/s²
            gyro_z = float(parts[3])       # rad/s
            yaw_degrees = float(parts[4])  # degrees
            
            # Konversi yaw dari degrees ke radians dengan opsi invert
            yaw_rad = math.radians(yaw_degrees)
            if self.invert_yaw:
                yaw_rad = -yaw_rad  # Balik arah yaw jika parameter diset
            
            # Handle yaw wrapping untuk continuous rotation
            if self.first_yaw:
                self.last_yaw = yaw_rad
                self.cumulative_yaw = yaw_rad
                self.first_yaw = False
            else:
                # Deteksi wrapping
                yaw_diff = self.normalize_angle(yaw_rad - self.last_yaw)
                self.cumulative_yaw += yaw_diff
                self.last_yaw = yaw_rad
            
            # Buat IMU message
            imu_msg = Imu()
            
            # Set header
            imu_msg.header.stamp = self.get_clock().now().to_msg()
            imu_msg.header.frame_id = self.frame_id
            
            # Set orientation (dari yaw, asumsi roll=0, pitch=0)
            # Menggunakan cumulative yaw untuk continuous rotation
            imu_msg.orientation = self.euler_to_quaternion(0.0, 0.0, self.cumulative_yaw)
            
            # Set orientation covariance
            imu_msg.orientation_covariance = self.orientation_covariance
            
            # Set angular velocity (hanya gyro z yang tersedia)
            gyro_z_processed = gyro_z
            if self.invert_gyro_z:
                gyro_z_processed = -gyro_z_processed  # Balik arah gyro z jika parameter diset
                
            imu_msg.angular_velocity.x = 0.0
            imu_msg.angular_velocity.y = 0.0
            imu_msg.angular_velocity.z = gyro_z_processed
            
            # Set angular velocity covariance
            imu_msg.angular_velocity_covariance = self.angular_velocity_covariance
            
            # Set linear acceleration
            imu_msg.linear_acceleration.x = accel_x
            imu_msg.linear_acceleration.y = accel_y
            imu_msg.linear_acceleration.z = accel_z
            
            # Set linear acceleration covariance
            imu_msg.linear_acceleration_covariance = self.linear_acceleration_covariance
            
            # Publish IMU message
            self.imu_pub.publish(imu_msg)
            
            # Log data untuk debugging (dengan rate limiting)
            self.get_logger().debug(
                f'IMU Published - Accel: [{accel_x:.3f}, {accel_y:.3f}, {accel_z:.3f}], '
                f'Gyro Z: {gyro_z_processed:.3f}, Yaw: {math.degrees(self.cumulative_yaw):.1f}°'
            )
            
        except ValueError as e:
            self.get_logger().error(f'Error parsing IMU data: {str(e)}')
            self.get_logger().error(f'Raw data: {msg.data}')
        except Exception as e:
            self.get_logger().error(f'Unexpected error in IMU processing: {str(e)}')

def main(args=None):
    rclpy.init(args=args)
    
    imu_processor = IMUProcessor()
    
    try:
        rclpy.spin(imu_processor)
    except KeyboardInterrupt:
        pass
    finally:
        imu_processor.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
