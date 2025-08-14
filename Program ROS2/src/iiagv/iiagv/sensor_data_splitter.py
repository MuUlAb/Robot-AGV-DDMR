#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Int16

class SensorDataSplitter(Node):
    def __init__(self):
        super().__init__('sensor_data_splitter')
        
        # Subscriber untuk data sensor gabungan
        self.subscription = self.create_subscription(
            String,
            '/sensor_data',
            self.sensor_data_callback,
            10
        )
        
        # Publishers untuk masing-masing topic (hanya 3 topic sesuai permintaan)
        self.encoder_left_pub = self.create_publisher(Int16, '/encoder/left', 10)
        self.encoder_right_pub = self.create_publisher(Int16, '/encoder/right', 10)
        self.imu_raw_pub = self.create_publisher(String, '/imu/raw', 10)
        
        self.get_logger().info('Sensor Data Splitter Node has been started')
        self.get_logger().info('Expecting data format: "tick_left,tick_right,accel_x,accel_y,accel_z,gyro_z,yaw"')
        
    def sensor_data_callback(self, msg):
        try:
            # Parse data dari string
            data = msg.data.strip()
            
            # Split data berdasarkan koma
            parts = data.split(',')
            
            if len(parts) < 7:  # Harus ada 7 bagian (2 encoder + 5 IMU data)
                self.get_logger().warning(f'Data tidak lengkap, expected 7 values but got {len(parts)}: {data}')
                return
            
            # Extract encoder data (2 nilai pertama)
            encoder_left_tick = int(parts[0])
            encoder_right_tick = int(parts[1])
            
            # Extract IMU data (5 nilai terakhir: accel_x, accel_y, accel_z, gyro_z, yaw)
            imu_data = ','.join(parts[2:7])  # parts[2] sampai parts[6] (accel_x sampai yaw)
            
            # Publish encoder left
            encoder_left_msg = Int16()
            encoder_left_msg.data = encoder_left_tick
            self.encoder_left_pub.publish(encoder_left_msg)
            
            # Publish encoder right
            encoder_right_msg = Int16()
            encoder_right_msg.data = encoder_right_tick
            self.encoder_right_pub.publish(encoder_right_msg)
            
            # Publish IMU raw data (akselerasi x,y,z + gyroscope z + yaw)
            imu_msg = String()
            imu_msg.data = imu_data
            self.imu_raw_pub.publish(imu_msg)
            
            # Log info untuk debugging
            self.get_logger().debug(f'Published - Left encoder: {encoder_left_tick}, Right encoder: {encoder_right_tick}')
            self.get_logger().debug(f'IMU raw data: {imu_data}')
            
        except ValueError as e:
            self.get_logger().error(f'Error converting encoder values to int: {str(e)}')
            self.get_logger().error(f'Raw data: {msg.data}')
        except Exception as e:
            self.get_logger().error(f'Error parsing sensor data: {str(e)}')
            self.get_logger().error(f'Raw data: {msg.data}')

def main(args=None):
    rclpy.init(args=args)
    
    sensor_splitter = SensorDataSplitter()
    
    try:
        rclpy.spin(sensor_splitter)
    except KeyboardInterrupt:
        pass
    finally:
        sensor_splitter.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
