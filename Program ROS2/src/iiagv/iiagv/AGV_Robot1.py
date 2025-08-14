import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
import socket
import threading


class AGVRobot1(Node):
    def __init__(self):
        super().__init__('AGV_Robot1')
        
        # Socket untuk komunikasi dengan robot controller
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('192.168.4.2', 54322))
        
        # Publishers
        self.publisher_ = self.create_publisher(String, 'sensor_data', 10)
        
        # Subscriber
        self.cmd_vel_subscription = self.create_subscription(
            Twist,
            'cmd_vel',
            self.cmd_vel_callback,
            10
        )
        
        # Timer untuk mengirim perintah setiap 67 ms
        self.timer = self.create_timer(0.067, self.send_command)
        
        # Variabel untuk menyimpan perintah dan tracking
        self.last_command = None
        self.prev_linear = None
        self.prev_angular = None
        self.send_count = 0
        self.is_same_command = False
        
        # VARIABLES FOR ROUNDED VALUES
        self.prev_linear_rounded = None
        self.prev_angular_rounded = None
        
        # Thread untuk menerima data sensor
        self.thread = threading.Thread(target=self.listen, daemon=True)
        self.thread.start()
        
        self.get_logger().info('AGV Robot node started (Sensor data only)')
        self.get_logger().info('Listening for sensor data on port 54322')
        self.get_logger().info('Command values will be rounded to 2 decimal places')
    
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
    
    def cmd_vel_callback(self, msg):
        """Callback untuk perintah velocity - MODIFIED TO ROUND VALUES"""
        # Ambil nilai asli
        linear_x = msg.linear.x
        angular_z = msg.angular.z
        
        # ROUND VALUES TO 2 DECIMAL PLACES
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
        """Mengirim perintah ke robot controller"""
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
    agv_robot = AGVRobot1()
    try:
        rclpy.spin(agv_robot)
    finally:
        agv_robot.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
