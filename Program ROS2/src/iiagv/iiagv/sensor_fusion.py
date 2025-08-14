import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
from message_filters import ApproximateTimeSynchronizer, Subscriber
import math
import numpy as np
from collections import deque

class SensorFusion(Node):
    def __init__(self):
        super().__init__('sensor_fusion')

        # Subscriber dengan message_filters untuk sinkronisasi
        self.odom_sub = Subscriber(self, Odometry, '/odom')
        self.imu_sub = Subscriber(self, Imu, '/imu')
        self.sync = ApproximateTimeSynchronizer([self.odom_sub, self.imu_sub], queue_size=10, slop=0.1)
        self.sync.registerCallback(self.data_callback)

        # Subscriber untuk posisi awal dengan PoseWithCovarianceStamped
        self.initial_pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, 
            '/initialposes', 
            self.initial_pose_callback, 
            10
        )

        # Publisher untuk data hasil fusi
        self.fused_pub = self.create_publisher(Odometry, '/odometry/filtered', 10)

        # Transform Broadcaster untuk /tf
        self.tf_broadcaster = TransformBroadcaster(self)

        # Variabel untuk menyimpan data
        self.fused_yaw = 0.0
        self.robot_x = 0.0
        self.robot_y = 0.0

        # Waktu sebelumnya untuk menghitung delta waktu
        self.last_time = None

        # Parameter kalibrasi yaw
        self.declare_parameter('yaw_calibration_samples', 25)
        self.declare_parameter('enable_yaw_calibration', True)
        self.declare_parameter('auto_calibrate_on_start', True)
        
        # Variabel kalibrasi yaw
        self.yaw_calibration_samples_count = self.get_parameter('yaw_calibration_samples').value
        self.enable_yaw_calibration = self.get_parameter('enable_yaw_calibration').value
        self.auto_calibrate_on_start = self.get_parameter('auto_calibrate_on_start').value
        
        # Kalibrasi yaw offset
        self.yaw_offset = 0.0
        self.yaw_calibrated = False
        self.yaw_calibration_samples = []
        
        # Untuk kalibrasi otomatis saat startup
        self.startup_samples = 0
        self.max_startup_samples = 30
        
        # Untuk menyimpan raw yaw IMU terakhir
        self.last_imu_yaw = 0.0
        
        # Timer untuk status
        self.status_timer = self.create_timer(2.0, self.print_status)
        
        self.get_logger().info("Sensor Fusion Node dimulai")
        if self.auto_calibrate_on_start:
            self.get_logger().info("🔄 Kalibrasi otomatis akan dilakukan pada 30 sample pertama")
            self.get_logger().info("⚠️ TF dan /odometry/filtered tidak akan dipublish sampai kalibrasi selesai")
        else:
            self.get_logger().info("⚠️ Kalibrasi dinonaktifkan - menggunakan data IMU mentah")

    def data_callback(self, odom_msg, imu_msg):
        current_time = self.get_clock().now()
        if self.last_time is None:
            self.last_time = current_time
            return

        # Hitung delta waktu (dalam detik)
        delta_time = (current_time - self.last_time).nanoseconds / 1e9
        self.last_time = current_time

        # Kalibrasi otomatis saat startup
        if self.auto_calibrate_on_start and not self.yaw_calibrated:
            self.collect_startup_calibration_data(imu_msg)
            # TIDAK melakukan proses data sampai kalibrasi selesai
            return

        # Proses data sensor hanya setelah kalibrasi selesai
        self.process_sensor_data(odom_msg, imu_msg, delta_time)

    def collect_startup_calibration_data(self, imu_msg):
        """Kalibrasi otomatis menggunakan sample pertama"""
        current_yaw = self.quaternion_to_yaw(imu_msg.orientation)
        self.yaw_calibration_samples.append(current_yaw)
        self.startup_samples += 1
        
        # Log progress kalibrasi
        if self.startup_samples % 20 == 0:
            self.get_logger().info(f"Kalibrasi progress: {self.startup_samples}/{self.max_startup_samples} samples")
        
        if self.startup_samples >= self.max_startup_samples:
            self.calculate_yaw_offset()
            self.get_logger().info(f"✓ Kalibrasi startup selesai dengan {self.startup_samples} samples")
            self.get_logger().info("Sensor fusion sekarang aktif - mulai publish data")

    def calculate_yaw_offset(self):
        """Menghitung offset yaw untuk kalibrasi"""
        if len(self.yaw_calibration_samples) == 0:
            return
            
        # Hitung rata-rata yaw
        yaw_samples = np.array(self.yaw_calibration_samples)
        
        # Tangani wrap-around untuk yaw menggunakan circular mean
        complex_yaw = np.exp(1j * yaw_samples)
        mean_complex = np.mean(complex_yaw)
        mean_yaw = np.angle(mean_complex)
        
        # Set offset sehingga yaw menjadi 0 (atau nilai yang diinginkan)
        self.yaw_offset = -mean_yaw
        
        self.yaw_calibrated = True
        self.get_logger().info(f"Kalibrasi yaw offset selesai!")
        self.get_logger().info(f"Yaw offset: {math.degrees(self.yaw_offset):.2f} degrees")
        self.get_logger().info(f"Variance: {np.var(yaw_samples):.4f}")

    def process_sensor_data(self, odom_msg, imu_msg, delta_time):
        """Proses data sensor untuk fusion - hanya dipanggil setelah kalibrasi selesai"""
        # Pastikan kalibrasi sudah selesai atau dinonaktifkan
        if self.auto_calibrate_on_start and not self.yaw_calibrated:
            return
            
        # Update orientasi yaw dari IMU
        self.update_yaw(imu_msg)

        # Estimasi pergerakan berdasarkan odometri dan orientasi
        delta_x = odom_msg.twist.twist.linear.x * delta_time
        delta_y = 0.0

        # Hitung posisi baru dengan orientasi saat ini
        self.robot_x += delta_x * math.cos(self.fused_yaw)
        self.robot_y += delta_x * math.sin(self.fused_yaw)

        # Publikasikan data fusi
        self.publish_fused_data(odom_msg)

        # Broadcast transformasi /tf
        self.broadcast_tf()

    def publish_fused_data(self, odom_msg):
        """Publikasikan data hasil fusion"""
        current_time = self.get_clock().now()
        
        fused_odom = Odometry()
        fused_odom.header.stamp = current_time.to_msg()
        fused_odom.header.frame_id = 'odom'
        fused_odom.child_frame_id = 'base_footprint'
        
        # Posisi
        fused_odom.pose.pose.position.x = self.robot_x
        fused_odom.pose.pose.position.y = self.robot_y
        fused_odom.pose.pose.position.z = 0.0

        # Orientasi dari IMU yang sudah dikalibrasi
        fused_orientation = self.quaternion_from_yaw(self.fused_yaw)
        fused_odom.pose.pose.orientation.x = fused_orientation[0]
        fused_odom.pose.pose.orientation.y = fused_orientation[1]
        fused_odom.pose.pose.orientation.z = fused_orientation[2]
        fused_odom.pose.pose.orientation.w = fused_orientation[3]

        # Kecepatan dari odometri
        fused_odom.twist.twist = odom_msg.twist.twist

        # Publikasikan
        self.fused_pub.publish(fused_odom)

    def initial_pose_callback(self, msg):
        """Callback untuk PoseWithCovarianceStamped dari /initialpose"""
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        
        # Ambil yaw dari initial pose
        desired_yaw = self.quaternion_to_yaw(msg.pose.pose.orientation)
        
        # Jika sudah dikalibrasi, kita perlu menyesuaikan offset
        if self.yaw_calibrated:
            # Reset kalibrasi untuk menyesuaikan dengan pose baru
            self.recalibrate_for_new_pose(desired_yaw)
        else:
            # Jika belum dikalibrasi, set langsung
            self.fused_yaw = desired_yaw
        
        # Log informasi covariance jika tersedia
        covariance = msg.pose.covariance
        try:
            if len(covariance) > 0 and any(c != 0.0 for c in covariance):
                self.get_logger().info(f"Pose reset dengan covariance: x={covariance[0]:.3f}, y={covariance[7]:.3f}, yaw={covariance[35]:.3f}")
        except (IndexError, TypeError):
            pass
        
        self.get_logger().info(f"Pose di-reset ke x: {self.robot_x:.3f}, y: {self.robot_y:.3f}, yaw: {math.degrees(self.fused_yaw):.1f}°")
        if self.yaw_calibrated:
            self.get_logger().info(f"Yaw offset disesuaikan ke: {math.degrees(self.yaw_offset):.2f}°")

    def recalibrate_for_new_pose(self, desired_yaw):
        """Sesuaikan kalibrasi untuk pose baru"""
        # Simpan sample terbaru dari IMU untuk referensi
        if hasattr(self, 'last_imu_yaw'):
            # Hitung offset baru berdasarkan desired yaw dan raw IMU
            new_offset = desired_yaw - self.last_imu_yaw
            self.yaw_offset = self.normalize_yaw(new_offset)
            self.fused_yaw = desired_yaw
            self.get_logger().info(f"Kalibrasi disesuaikan untuk pose baru")
        else:
            # Jika tidak ada referensi IMU, reset kalibrasi
            self.reset_calibration()
            self.fused_yaw = desired_yaw
            self.get_logger().info("Reset kalibrasi karena tidak ada referensi IMU")

    def reset_calibration(self):
        """Reset kalibrasi yaw"""
        self.yaw_calibrated = False
        self.yaw_offset = 0.0
        self.yaw_calibration_samples.clear()
        self.startup_samples = 0
        self.get_logger().info("Kalibrasi yaw direset")

    def update_yaw(self, imu_msg):
        """Update yaw dari IMU dengan kalibrasi"""
        raw_yaw = self.quaternion_to_yaw(imu_msg.orientation)
        
        # Simpan raw yaw untuk referensi
        self.last_imu_yaw = raw_yaw
        
        # Terapkan offset yaw jika sudah dikalibrasi
        if self.yaw_calibrated:
            self.fused_yaw = self.normalize_yaw(raw_yaw + self.yaw_offset)
        else:
            self.fused_yaw = raw_yaw

    def normalize_yaw(self, yaw):
        """Normalisasi yaw ke rentang -pi hingga pi"""
        return (yaw + math.pi) % (2 * math.pi) - math.pi

    def quaternion_to_yaw(self, q):
        """Konversi quaternion ke yaw angle"""
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y**2 + q.z**2)
        return math.atan2(siny_cosp, cosy_cosp)

    def quaternion_from_yaw(self, yaw):
        """Konversi yaw angle ke quaternion"""
        half_yaw = yaw / 2.0
        return [0.0, 0.0, math.sin(half_yaw), math.cos(half_yaw)]

    def broadcast_tf(self):
        """Broadcast transform ke /tf"""
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint'

        t.transform.translation.x = self.robot_x
        t.transform.translation.y = self.robot_y
        t.transform.translation.z = 0.0
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = math.sin(self.fused_yaw / 2.0)
        t.transform.rotation.w = math.cos(self.fused_yaw / 2.0)

        self.tf_broadcaster.sendTransform(t)

    def print_status(self):
        """Print status kalibrasi"""
        if not self.yaw_calibrated and self.auto_calibrate_on_start:
            self.get_logger().info(f"🔄 Kalibrasi: {self.startup_samples}/{self.max_startup_samples} samples - Belum publish data")
        elif self.yaw_calibrated:
            self.get_logger().info(f"✓ Status: Kalibrasi selesai, Pose: x={self.robot_x:.2f}, y={self.robot_y:.2f}, yaw={math.degrees(self.fused_yaw):.1f}°")
        else:
            self.get_logger().info("⚠️ Kalibrasi dinonaktifkan - menggunakan data mentah")

    def manual_calibrate(self):
        """Fungsi untuk kalibrasi manual"""
        self.reset_calibration()
        self.get_logger().info("Memulai kalibrasi manual...")

    def force_recalibrate(self):
        """Force recalibration - dapat dipanggil dari luar"""
        self.reset_calibration()
        self.auto_calibrate_on_start = True
        self.get_logger().info("Memulai kalibrasi ulang paksa...")

def main(args=None):
    rclpy.init(args=args)
    node = SensorFusion()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
