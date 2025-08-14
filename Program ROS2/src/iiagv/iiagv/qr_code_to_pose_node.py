import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from builtin_interfaces.msg import Time

class QRCodeToPoseNode(Node):
    def __init__(self):
        super().__init__('qr_code_to_pose_node')
        
        # Definisi poses statis sesuai contoh yang diberikan
        self.poses = {
            "1": {
                "position": {"x": 1.5, "y": 1.5, "z": 0.0},
                "orientation": {"x": 0.0, "y": 0.0, "z": 1.0, "w": 0.0}
            },
            "2": {
                "position": {"x": -1.5, "y": 0.4, "z": 0.0},
                "orientation": {"x": 0.0, "y": 0.0, "z": 0.7, "w": 0.7}
            },
            "3": {
                "position": {"x": 1.2, "y": -0.8, "z": 0.0},
                "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}
            }
        }
        
        # Subscriber untuk topik QR Code
        self.subscription = self.create_subscription(
            String,
            '/qr_code_topic',
            self.qr_callback,
            10
        )
        
        # Publisher untuk topik PoseStamped
        self.pose_publisher = self.create_publisher(
            PoseStamped,
            '/target_pose',
            10
        )
        
        self.get_logger().info('QR Code to Pose Node telah diinisialisasi')
    
    def qr_callback(self, msg):
        # Cek apakah pesan adalah "1", "2", atau "3"
        if msg.data in self.poses:
            # Buat pesan PoseStamped
            pose_msg = PoseStamped()
            
            # Set header dengan timestamp aktual
            pose_msg.header.stamp = self.get_clock().now().to_msg()
            pose_msg.header.frame_id = 'map'
            
            # Set posisi
            pose_data = self.poses[msg.data]
            pose_msg.pose.position.x = pose_data["position"]["x"]
            pose_msg.pose.position.y = pose_data["position"]["y"]
            pose_msg.pose.position.z = pose_data["position"]["z"]
            
            # Set orientasi
            pose_msg.pose.orientation.x = pose_data["orientation"]["x"]
            pose_msg.pose.orientation.y = pose_data["orientation"]["y"]
            pose_msg.pose.orientation.z = pose_data["orientation"]["z"]
            pose_msg.pose.orientation.w = pose_data["orientation"]["w"]
            
            # Publikasikan pose
            self.pose_publisher.publish(pose_msg)
            self.get_logger().info(f'Publikasi target pose untuk perintah: {msg.data}')
        else:
            self.get_logger().warn(f'Perintah tidak dikenali: {msg.data}')

def main(args=None):
    rclpy.init(args=args)
    node = QRCodeToPoseNode()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
