import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from sensor_msgs.msg import LaserScan
import socket
import threading
import time
import json
import zlib
import struct
import queue


class AGVRobot(Node):
    def __init__(self):
        super().__init__('AGV_Robot')
        
        # Socket untuk komunikasi dengan robot controller (existing)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('192.168.4.2', 54322))
        
        # Socket baru untuk menerima data lidar dari Raspberry Pi - OPTIMIZED
        self.lidar_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.lidar_sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 2097152)  # 2MB buffer
        self.lidar_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.lidar_sock.bind(('192.168.4.2', 9999))
        
        # QoS Profile untuk real-time data - COMPATIBLE
        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,  # Changed to RELIABLE for compatibility
            durability=QoSDurabilityPolicy.VOLATILE,
            depth=10  # Increased for better buffering
        )
        
        # Publishers
        self.publisher_ = self.create_publisher(String, 'sensor_data', 10)
        self.scan_publisher = self.create_publisher(LaserScan, 'scan', qos_profile)
        
        # Subscriber
        self.cmd_vel_subscription = self.create_subscription(
            Twist,
            'cmd_vel',
            self.cmd_vel_callback,
            10
        )
        
        # Timer untuk mengirim perintah setiap 67 ms
        self.timer = self.create_timer(0.067, self.send_command)
        
        # Queue untuk memisahkan receive dan processing
        self.lidar_queue = queue.Queue(maxsize=50)
        
        # Variabel untuk menyimpan perintah dan tracking (existing)
        self.last_command = None
        self.prev_linear = None
        self.prev_angular = None
        self.send_count = 0
        self.is_same_command = False
        
        # VARIABLES FOR ROUNDED VALUES - NEW
        self.prev_linear_rounded = None
        self.prev_angular_rounded = None
        
        # Monitoring variables untuk lidar - FIXED: Initialize all variables
        self.lidar_count = 0
        self.error_count = 0
        self.last_seq_id = 0  # FIXED: This was missing proper initialization
        self.dropped_packets = 0
        
        # TIMESTAMP SYNC VARIABLES - NEW
        self.use_current_time = True  # Use current ROS time instead of LiDAR timestamp
        self.time_offset = 0.0  # Offset to sync with LiDAR time if needed
        
        # Thread untuk menerima data sensor (existing)
        self.thread = threading.Thread(target=self.listen, daemon=True)
        self.thread.start()
        
        # Thread baru untuk menerima data lidar - OPTIMIZED
        self.lidar_receive_thread = threading.Thread(target=self.receive_lidar, daemon=True)
        self.lidar_receive_thread.start()
        
        # Thread untuk memproses data lidar
        self.lidar_process_thread = threading.Thread(target=self.process_lidar, daemon=True)
        self.lidar_process_thread.start()
        
        #self.get_logger().info('AGV Robot node started (TIMESTAMP FIXED + ROUNDED COMMANDS)')
        #self.get_logger().info('Listening for sensor data on port 54322')
        #self.get_logger().info('Listening for lidar data on port 9999')
        #self.get_logger().info('Using current ROS time for LiDAR timestamps')
        self.get_logger().info('Using RELIABLE QoS for compatibility')
        #self.get_logger().info('Command values will be rounded to 2 decimal places')
    
    def listen(self):
        """Thread untuk menerima data sensor dari robot controller"""
        while rclpy.ok():
            try:
                data, addr = self.sock.recvfrom(1024)
                sensor_data = data.decode('utf-8').strip()
                self.publisher_.publish(String(data=sensor_data))
            except UnicodeDecodeError:
                self.get_logger().warning(f"Received invalid sensor data from {addr}")
            except Exception as e:
                self.get_logger().error(f"Sensor data error: {e}")
    
    def receive_lidar(self):
        """Thread untuk menerima data lidar - HANYA RECEIVE"""
        while rclpy.ok():
            try:
                data, addr = self.lidar_sock.recvfrom(2097152)  # 2MB buffer
                
                # Quick IP check
                if addr[0] != '192.168.4.3':
                    continue
                
                receive_time = time.time()
                
                # Put ke queue untuk processing
                try:
                    self.lidar_queue.put_nowait((data, addr, receive_time))
                except queue.Full:
                    # Drop oldest data jika queue penuh
                    try:
                        self.lidar_queue.get_nowait()
                        self.lidar_queue.put_nowait((data, addr, receive_time))
                        self.dropped_packets += 1
                    except queue.Empty:
                        pass
                
            except Exception as e:
                self.error_count += 1
                if self.error_count % 100 == 0:
                    self.get_logger().error(f"Receive error #{self.error_count}: {e}")
    
    def process_lidar(self):
        """Thread untuk memproses data lidar - PROCESSING ONLY"""
        while rclpy.ok():
            try:
                # Ambil data dari queue
                data, addr, receive_time = self.lidar_queue.get(timeout=0.1)
                
                start_process_time = time.time()
                
                # Detect format dan decompress dengan error checking
                compressed = False
                try:
                    # Check if data might be compressed (zlib header)
                    if len(data) > 2 and data[0:2] in [b'\x78\x9c', b'\x78\x01', b'\x78\xda']:
                        original_size = len(data)
                        data = zlib.decompress(data)
                        compressed = True
                        # Validate decompressed size
                        if len(data) > 1000000:  # 1MB limit
                            raise ValueError(f"Decompressed data too large: {len(data)} bytes")
                except zlib.error as e:
                    # Not compressed or corrupted
                    compressed = False
                except Exception as e:
                    self.get_logger().error(f"Decompression error: {e}")
                    continue
                
                # Parse data berdasarkan format dengan error handling
                scan_msg = None
                try:
                    if len(data) > 100 and not data.startswith(b'{'):
                        # Binary format
                        scan_msg = self.parse_binary_data(data)
                    else:
                        # JSON format
                        scan_dict = json.loads(data.decode())
                        scan_msg = self.parse_json_data(scan_dict)
                except json.JSONDecodeError as e:
                    self.get_logger().error(f"JSON decode error: {e}")
                    continue
                except struct.error as e:
                    self.get_logger().error(f"Binary parse error: {e}")
                    continue
                except ValueError as e:
                    self.get_logger().error(f"Data validation error: {e}")
                    continue
                except Exception as e:
                    self.get_logger().error(f"Parse error: {e}")
                    continue
                
                if scan_msg is None:
                    continue
                
                # TIMESTAMP FIX - ALWAYS USE CURRENT ROS TIME
                scan_msg.header.stamp = self.get_clock().now().to_msg()
                scan_msg.header.frame_id = "lidar_link"
                
                # Publish
                self.scan_publisher.publish(scan_msg)
                
                # Update monitoring
                self.lidar_count += 1
                
                # Log setiap 200 messages
                if self.lidar_count % 200 == 0:
                    process_time = (time.time() - start_process_time) * 1000
                    total_latency = (time.time() - receive_time) * 1000
                    queue_size = self.lidar_queue.qsize()
                    
                    self.get_logger().info(
                        f"📡 Lidar #{self.lidar_count}: {len(scan_msg.ranges)} points | "
                        f"Process: {process_time:.2f}ms | "
                        f"Total: {total_latency:.2f}ms | "
                        f"Queue: {queue_size}/50 | "
                        f"Dropped: {self.dropped_packets} | "
                        f"Compressed: {compressed} | "
                        f"Timestamp: CURRENT_TIME"
                    )
                
            except queue.Empty:
                continue
            except Exception as e:
                self.error_count += 1
                if self.error_count % 100 == 0:
                    self.get_logger().error(f"Process error #{self.error_count}: {e}")
    
    def parse_binary_data(self, data):
        """Parse binary format data - TIMESTAMP FIXED"""
        # Minimum size check
        min_header_size = 8 * 8 + 4  # 8 doubles * 8 bytes + 1 int * 4 bytes
        if len(data) < min_header_size + 8:  # +8 for array lengths
            raise ValueError(f"Data too small: {len(data)} bytes, need at least {min_header_size + 8}")
        
        # Unpack header (9 values: 7 doubles + 1 double timestamp + 1 int seq_id)
        header_size = min_header_size
        header_data = data[:header_size]
        
        # Unpack header
        header = struct.unpack('!ddddddddi', header_data)
        offset = header_size
        
        # Extract timestamp dan sequence ID (for monitoring only)
        lidar_timestamp = header[7]  # Keep for reference but don't use
        seq_id = header[8]
        
        # Check untuk dropped packets
        if hasattr(self, 'last_seq_id') and seq_id != self.last_seq_id + 1 and self.last_seq_id != 0:
            dropped = seq_id - self.last_seq_id - 1
            if dropped > 0:
                self.dropped_packets += dropped
        self.last_seq_id = seq_id
        
        # Unpack array lengths with validation
        if offset + 8 > len(data):
            raise ValueError(f"Not enough data for array lengths at offset {offset}")
            
        ranges_len = struct.unpack('!I', data[offset:offset+4])[0]
        offset += 4
        intensities_len = struct.unpack('!I', data[offset:offset+4])[0]  
        offset += 4
        
        # Validate array lengths
        if ranges_len > 10000 or intensities_len > 10000:  # Reasonable limits
            raise ValueError(f"Invalid array lengths: ranges={ranges_len}, intensities={intensities_len}")
        
        # Check if we have enough data for ranges
        ranges_bytes_needed = ranges_len * 4
        if offset + ranges_bytes_needed > len(data):
            raise ValueError(f"Not enough data for ranges: need {ranges_bytes_needed} bytes at offset {offset}, have {len(data)} total")
        
        # Unpack ranges
        ranges_data = struct.unpack('!%df' % ranges_len, data[offset:offset+ranges_bytes_needed])
        offset += ranges_bytes_needed
        
        # Unpack intensities with validation
        intensities_data = []
        if intensities_len > 0:
            intensities_bytes_needed = intensities_len * 4
            if offset + intensities_bytes_needed > len(data):
                self.get_logger().warning(f"Not enough data for intensities, skipping...")
            else:
                intensities_data = struct.unpack('!%df' % intensities_len, data[offset:offset+intensities_bytes_needed])
        
        # Create LaserScan message
        scan_msg = LaserScan()
        scan_msg.angle_min = header[0]
        scan_msg.angle_max = header[1]
        scan_msg.angle_increment = header[2]
        scan_msg.time_increment = header[3]
        scan_msg.scan_time = header[4]
        scan_msg.range_min = header[5]
        scan_msg.range_max = header[6]
        scan_msg.ranges = list(ranges_data)
        scan_msg.intensities = list(intensities_data)
        
        # TIMESTAMP FIX - DON'T USE LIDAR TIMESTAMP
        # Will be set to current ROS time in process_lidar()
        
        return scan_msg
    
    def parse_json_data(self, scan_dict):
        """Parse JSON format data - TIMESTAMP FIXED"""
        scan_msg = LaserScan()
        scan_msg.angle_min = scan_dict['angle_min']
        scan_msg.angle_max = scan_dict['angle_max'] 
        scan_msg.angle_increment = scan_dict['angle_increment']
        scan_msg.time_increment = scan_dict.get('time_increment', 0.0)
        scan_msg.scan_time = scan_dict.get('scan_time', 0.0)
        scan_msg.range_min = scan_dict['range_min']
        scan_msg.range_max = scan_dict['range_max']
        scan_msg.ranges = scan_dict['ranges']
        scan_msg.intensities = scan_dict['intensities']
        
        # TIMESTAMP FIX - DON'T USE LIDAR TIMESTAMP
        # Will be set to current ROS time in process_lidar()
        
        # Track sequence ID untuk detect packet loss
        if 'sequence_id' in scan_dict:
            seq_id = scan_dict['sequence_id']
            if hasattr(self, 'last_seq_id') and seq_id != self.last_seq_id + 1 and self.last_seq_id != 0:
                dropped = seq_id - self.last_seq_id - 1
                if dropped > 0:
                    self.dropped_packets += dropped
            self.last_seq_id = seq_id
        
        return scan_msg
    
    def cmd_vel_callback(self, msg):
        """Callback untuk perintah velocity - MODIFIED TO ROUND VALUES"""
        # Ambil nilai asli
        linear_x = msg.linear.x
        angular_z = msg.angular.z
        
        # ROUND VALUES TO 2 DECIMAL PLACES - NEW FUNCTIONALITY
        linear_x_rounded = round(linear_x, 2)
        angular_z_rounded = round(angular_z, 2)
        
        # Log original vs rounded values (optional, for debugging)
        if abs(linear_x - linear_x_rounded) > 0.001 or abs(angular_z - angular_z_rounded) > 0.001:
            self.get_logger().debug(
                f"🔄 Rounded values: linear {linear_x:.6f} -> {linear_x_rounded:.2f}, "
                f"angular {angular_z:.6f} -> {angular_z_rounded:.2f}"
            )
        
        # Cek apakah nilai ROUNDED sama dengan sebelumnya
        if self.prev_linear_rounded is not None and self.prev_angular_rounded is not None:
            if linear_x_rounded == self.prev_linear_rounded and angular_z_rounded == self.prev_angular_rounded:
                self.is_same_command = True
            else:
                # Reset counter jika nilai berbeda
                self.is_same_command = False
                self.prev_linear_rounded = linear_x_rounded
                self.prev_angular_rounded = angular_z_rounded
                self.send_count = 0
        else:
            # Inisialisasi nilai pertama
            self.prev_linear_rounded = linear_x_rounded
            self.prev_angular_rounded = angular_z_rounded
            self.is_same_command = False
            self.send_count = 0
        
        # Update perintah terakhir dengan nilai yang sudah di-round
        self.last_command = f"c {linear_x_rounded},{angular_z_rounded}"
        
        # Keep original values for reference (optional)
        self.prev_linear = linear_x
        self.prev_angular = angular_z
    
    def send_command(self):
        """Mengirim perintah ke robot controller - UNCHANGED"""
        if self.last_command is None:
            return
        
        # Jika perintah sama dan belum mencapai 2 kali pengiriman
        if self.is_same_command:
            self.send_count += 1
            if self.send_count > 2:
                return
        
        try:
            # Send the rounded command via UDP
            self.sock.sendto(self.last_command.encode('utf-8'), ('192.168.4.1', 12345))
            
            # Log sent command (optional, for debugging)
            self.get_logger().debug(f"📤 Sent: {self.last_command}")
            
        except Exception as e:
            self.get_logger().error(f"Error sending command: {e}")

def main(args=None):
    rclpy.init(args=args)
    agv_robot = AGVRobot()
    try:
        rclpy.spin(agv_robot)
    finally:
        agv_robot.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
