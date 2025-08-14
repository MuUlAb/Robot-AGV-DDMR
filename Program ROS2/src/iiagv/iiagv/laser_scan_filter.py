#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import numpy as np
import math


class LaserFilter(Node):
    def __init__(self):
        super().__init__('laser_scan_filter')
        
        # Konfigurasi LiDAR
        # Offset orientasi LiDAR relatif terhadap base_link (dalam derajat)
        # Sesuaikan dengan konfigurasi fisik robot Anda
        self.lidar_orientation_offset = 87.7
        
        # Subscriber untuk topic /scan
        self.scan_subscriber = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )
        
        # Publisher untuk hasil deteksi zona dalam format LaserScan
        self.zone_publisher = self.create_publisher(
            LaserScan,
            '/scan_filtered',
            10
        )
        
        # Konfigurasi zona (dapat diubah sesuai kebutuhan)
        # Format: [start_angle, end_angle, max_distance, enabled]
        # Sudut dalam derajat, jarak dalam meter, enabled: True/False
        self.zone_config = {
            'zone_1': {'start_angle': -45, 'end_angle': 45, 'max_distance': 1.0, 'enabled': True, 'name': 'DEPAN'},      # Depan
            'zone_2': {'start_angle': 45, 'end_angle': 135, 'max_distance': 0.8, 'enabled': False, 'name': 'KIRI'},       # Kiri
            'zone_3': {'start_angle': 135, 'end_angle': 225, 'max_distance': 1.2, 'enabled': False, 'name': 'BELAKANG'},  # Belakang  
            'zone_4': {'start_angle': 225, 'end_angle': 315, 'max_distance': 0.8, 'enabled': False, 'name': 'KANAN'},     # Kanan
            'zone_5': {'start_angle': -15, 'end_angle': 15, 'max_distance': 0.5, 'enabled': False, 'name': 'DEPAN_DEKAT'} # Zona tambahan - depan dekat
        }
        
        # Variabel untuk menyimpan hasil deteksi
        self.zone_detection_results = {}
        self.original_scan = None
        
        # Cache untuk optimasi perhitungan trigonometri
        self._sin_cache = {}
        self._cos_cache = {}
        
        # Timer untuk publish hasil deteksi
        self.timer = self.create_timer(0.1, self.publish_zone_results)
        
        self.get_logger().info('=== IIAGV Robot Scan Zone Detector ===')
        self.get_logger().info('LiDAR Frame: lidar_link')
        self.get_logger().info(f'LiDAR Orientation Offset: {self.lidar_orientation_offset}°')
        self.get_logger().info(f'Total zona: {self.get_zone_count()}')
        self.print_zone_config()
    
    def print_zone_config(self):
        """Menampilkan konfigurasi zona saat startup"""
        self.get_logger().info("=== KONFIGURASI ZONA (Relatif terhadap Robot) ===")
        for zone_id, config in self.zone_config.items():
            status = "AKTIF" if config['enabled'] else "NONAKTIF"
            self.get_logger().info(
                f"{zone_id.upper()} ({config['name']}): "
                f"Sudut {config['start_angle']}° - {config['end_angle']}°, "
                f"Jarak maksimal {config['max_distance']}m, "
                f"Status: {status}"
            )
    
    def list_zones(self):
        """Menampilkan daftar semua zona beserta statusnya"""
        self.get_logger().info("=== DAFTAR ZONA ===")
        for zone_id, config in self.zone_config.items():
            status = "AKTIF" if config['enabled'] else "NONAKTIF"
            self.get_logger().info(
                f"{zone_id}: {config['name']} - "
                f"Range: {config['start_angle']}° to {config['end_angle']}°, "
                f"Max Distance: {config['max_distance']}m, "
                f"Status: {status}"
            )
        
        # Tampilkan ringkasan
        active_zones = sum(1 for config in self.zone_config.values() if config['enabled'])
        total_zones = len(self.zone_config)
        self.get_logger().info(f"Total: {total_zones} zona, Aktif: {active_zones} zona")
    
    def validate_zone_params(self, start_angle, end_angle, max_distance):
        """Validasi parameter zona"""
        if max_distance <= 0:
            raise ValueError("max_distance harus lebih besar dari 0")
        
        if abs(start_angle) > 360 or abs(end_angle) > 360:
            raise ValueError("Sudut harus dalam range -360° hingga 360°")
        
        return True
    
    def update_zone_config(self, zone_id, start_angle=None, end_angle=None, max_distance=None, enabled=None):
        """
        Fungsi untuk mengupdate konfigurasi zona secara runtime
        
        Args:
            zone_id (str): ID zona ('zone_1', 'zone_2', 'zone_3', 'zone_4')
            start_angle (float): Sudut awal dalam derajat
            end_angle (float): Sudut akhir dalam derajat  
            max_distance (float): Jarak maksimal deteksi dalam meter
            enabled (bool): Status aktif/nonaktif zona
        """
        try:
            if zone_id not in self.zone_config:
                self.get_logger().error(f"Zona {zone_id} tidak ditemukan!")
                return False
            
            # Validasi parameter jika ada yang diubah
            if start_angle is not None or end_angle is not None or max_distance is not None:
                test_start = start_angle if start_angle is not None else self.zone_config[zone_id]['start_angle']
                test_end = end_angle if end_angle is not None else self.zone_config[zone_id]['end_angle']
                test_distance = max_distance if max_distance is not None else self.zone_config[zone_id]['max_distance']
                
                self.validate_zone_params(test_start, test_end, test_distance)
            
            # Update parameter
            if start_angle is not None:
                self.zone_config[zone_id]['start_angle'] = start_angle
            if end_angle is not None:
                self.zone_config[zone_id]['end_angle'] = end_angle
            if max_distance is not None:
                self.zone_config[zone_id]['max_distance'] = max_distance
            if enabled is not None:
                self.zone_config[zone_id]['enabled'] = enabled
                status = "diaktifkan" if enabled else "dinonaktifkan"
                self.get_logger().info(f"Zona {zone_id} ({self.zone_config[zone_id]['name']}) {status}!")
            
            self.get_logger().info(f"Zona {zone_id} berhasil diupdate!")
            return True
            
        except ValueError as e:
            self.get_logger().error(f"Error update zona {zone_id}: {str(e)}")
            return False
        except Exception as e:
            self.get_logger().error(f"Unexpected error update zona {zone_id}: {str(e)}")
            return False
    
    def enable_zone(self, zone_id):
        """Mengaktifkan zona tertentu"""
        return self.update_zone_config(zone_id, enabled=True)
    
    def disable_zone(self, zone_id):
        """Menonaktifkan zona tertentu"""
        return self.update_zone_config(zone_id, enabled=False)
    
    def enable_all_zones(self):
        """Mengaktifkan semua zona"""
        success_count = 0
        for zone_id in self.zone_config.keys():
            if self.update_zone_config(zone_id, enabled=True):
                success_count += 1
        
        self.get_logger().info(f"Berhasil mengaktifkan {success_count}/{len(self.zone_config)} zona!")
        return success_count == len(self.zone_config)
    
    def disable_all_zones(self):
        """Menonaktifkan semua zona"""
        success_count = 0
        for zone_id in self.zone_config.keys():
            if self.update_zone_config(zone_id, enabled=False):
                success_count += 1
        
        self.get_logger().info(f"Berhasil menonaktifkan {success_count}/{len(self.zone_config)} zona!")
        return success_count == len(self.zone_config)
    
    def add_zone(self, zone_id, name, start_angle, end_angle, max_distance, enabled=True):
        """
        Menambahkan zona baru secara dinamis
        
        Args:
            zone_id (str): ID zona baru (contoh: 'zone_6')
            name (str): Nama zona (contoh: 'ATAS')
            start_angle (float): Sudut awal dalam derajat
            end_angle (float): Sudut akhir dalam derajat  
            max_distance (float): Jarak maksimal deteksi dalam meter
            enabled (bool): Status aktif/nonaktif zona
        """
        try:
            if zone_id in self.zone_config:
                self.get_logger().error(f"Zona {zone_id} sudah ada! Gunakan update_zone_config untuk mengubah.")
                return False
            
            # Validasi parameter
            self.validate_zone_params(start_angle, end_angle, max_distance)
            
            self.zone_config[zone_id] = {
                'start_angle': start_angle,
                'end_angle': end_angle, 
                'max_distance': max_distance,
                'enabled': enabled,
                'name': name
            }
            self.get_logger().info(f"Zona baru {zone_id} ({name}) berhasil ditambahkan!")
            return True
            
        except ValueError as e:
            self.get_logger().error(f"Error menambah zona {zone_id}: {str(e)}")
            return False
        except Exception as e:
            self.get_logger().error(f"Unexpected error menambah zona {zone_id}: {str(e)}")
            return False
    
    def remove_zone(self, zone_id):
        """Menghapus zona"""
        try:
            if zone_id not in self.zone_config:
                self.get_logger().error(f"Zona {zone_id} tidak ditemukan!")
                return False
            
            zone_name = self.zone_config[zone_id]['name']
            del self.zone_config[zone_id]
            
            # Bersihkan detection results jika ada
            if zone_id in self.zone_detection_results:
                del self.zone_detection_results[zone_id]
            
            self.get_logger().info(f"Zona {zone_id} ({zone_name}) berhasil dihapus!")
            return True
            
        except Exception as e:
            self.get_logger().error(f"Error menghapus zona {zone_id}: {str(e)}")
            return False
    
    def get_zone_status(self):
        """Mengembalikan status semua zona"""
        status = {}
        for zone_id, config in self.zone_config.items():
            status[zone_id] = {
                'name': config['name'],
                'enabled': config['enabled'],
                'start_angle': config['start_angle'],
                'end_angle': config['end_angle'],
                'max_distance': config['max_distance']
            }
        return status
    
    def get_zone_count(self):
        """Mengembalikan jumlah zona"""
        return len(self.zone_config)
    
    def get_active_zone_count(self):
        """Mengembalikan jumlah zona aktif"""
        return sum(1 for config in self.zone_config.values() if config['enabled'])
    
    def angle_normalize(self, angle):
        """Normalisasi sudut ke range -180 hingga 180 derajat"""
        while angle > 180:
            angle -= 360
        while angle <= -180:
            angle += 360
        return angle
    
    def is_angle_in_range(self, angle, start_angle, end_angle):
        """
        Cek apakah sudut berada dalam range yang ditentukan
        Menangani kasus wrap-around (contoh: 170° - -170°)
        """
        # Normalisasi semua sudut
        angle = self.angle_normalize(angle)
        start_angle = self.angle_normalize(start_angle)
        end_angle = self.angle_normalize(end_angle)
        
        if start_angle <= end_angle:
            return start_angle <= angle <= end_angle
        else:  # Wrap around case
            return angle >= start_angle or angle <= end_angle
    
    def _get_cached_trig(self, angle_rad):
        """Cache perhitungan trigonometri untuk optimasi"""
        angle_key = round(angle_rad, 4)  # Precision 4 decimal places
        
        if angle_key not in self._sin_cache:
            self._sin_cache[angle_key] = math.sin(angle_rad)
            self._cos_cache[angle_key] = math.cos(angle_rad)
        
        return self._sin_cache[angle_key], self._cos_cache[angle_key]
    
    def scan_callback(self, msg):
        """Callback untuk memproses data LaserScan"""
        try:
            # Validasi input
            if not msg.ranges:
                self.get_logger().warning("LaserScan message kosong!")
                return
            
            # Simpan scan asli untuk referensi
            self.original_scan = msg
            
            # Reset hasil deteksi
            self.zone_detection_results = {}
            
            # Konversi angle_min dan angle_max ke derajat
            angle_min_deg = math.degrees(msg.angle_min)
            angle_increment_deg = math.degrees(msg.angle_increment)
            
            # Proses setiap zona
            for zone_id, config in self.zone_config.items():
                # Inisialisasi hasil zona
                zone_result = {
                    'name': config['name'],
                    'detected': False,
                    'detection_count': 0,
                    'min_distance': None,
                    'closest_angle': None,
                    'all_detections': [],
                    'config': config.copy(),  # Copy untuk avoid reference issues
                    'enabled': config['enabled']
                }
                
                # Skip zona yang tidak aktif
                if not config['enabled']:
                    self.zone_detection_results[zone_id] = zone_result
                    continue
                
                zone_detections = []
                min_distance = float('inf')
                closest_angle = None
                detection_count = 0
                
                # Iterasi melalui semua reading laser scan
                for i, distance in enumerate(msg.ranges):
                    # Skip jika reading tidak valid
                    if math.isinf(distance) or math.isnan(distance) or distance <= msg.range_min:
                        continue
                    
                    # Hitung sudut untuk reading ini (dalam koordinat LiDAR)
                    current_angle_deg = angle_min_deg + (i * angle_increment_deg)
                    
                    # Konversi ke koordinat robot (kompensasi orientasi LiDAR)
                    robot_angle_deg = current_angle_deg - self.lidar_orientation_offset
                    robot_angle_deg = self.angle_normalize(robot_angle_deg)
                    
                    # Cek apakah sudut berada dalam zona ini (sudah dalam koordinat robot)
                    if self.is_angle_in_range(robot_angle_deg, config['start_angle'], config['end_angle']):
                        # Cek apakah jarak dalam batas deteksi
                        if distance <= config['max_distance']:
                            zone_detections.append({
                                'angle': robot_angle_deg,  # Sudut dalam koordinat robot
                                'lidar_angle': current_angle_deg,  # Sudut asli LiDAR
                                'distance': distance,
                                'index': i
                            })
                            
                            detection_count += 1
                            
                            # Update jarak terdekat
                            if distance < min_distance:
                                min_distance = distance
                                closest_angle = robot_angle_deg  # Gunakan sudut robot
                
                # Update hasil untuk zona ini
                zone_result.update({
                    'detected': len(zone_detections) > 0,
                    'detection_count': detection_count,
                    'min_distance': min_distance if min_distance != float('inf') else None,
                    'closest_angle': closest_angle,
                    'all_detections': zone_detections
                })
                
                self.zone_detection_results[zone_id] = zone_result
                
        except Exception as e:
            self.get_logger().error(f"Error dalam scan_callback: {str(e)}")
    
    def publish_zone_results(self):
        """Publish hasil deteksi zona dalam format LaserScan"""
        try:
            if not self.zone_detection_results or not self.original_scan:
                return
            
            # Buat LaserScan message baru untuk zona
            zone_scan = LaserScan()
            zone_scan.header = self.original_scan.header
            zone_scan.header.frame_id = "lidar_link"  # Sesuai dengan URDF
            
            # Gunakan parameter dari scan asli
            zone_scan.angle_min = self.original_scan.angle_min
            zone_scan.angle_max = self.original_scan.angle_max  
            zone_scan.angle_increment = self.original_scan.angle_increment
            zone_scan.time_increment = self.original_scan.time_increment
            zone_scan.scan_time = self.original_scan.scan_time
            zone_scan.range_min = self.original_scan.range_min
            zone_scan.range_max = self.original_scan.range_max
            
            # Inisialisasi ranges dengan inf (tidak ada deteksi)
            num_ranges = len(self.original_scan.ranges)
            zone_ranges = [float('inf')] * num_ranges
            
            # Isi data ranges berdasarkan zona yang terdeteksi
            for zone_id, result in self.zone_detection_results.items():
                if result['enabled'] and result['detected']:
                    # Untuk setiap deteksi dalam zona ini
                    for detection in result['all_detections']:
                        index = detection['index']
                        distance = detection['distance']
                        
                        # Update range jika ini adalah jarak terdekat di posisi ini
                        if 0 <= index < len(zone_ranges):
                            if zone_ranges[index] == float('inf') or distance < zone_ranges[index]:
                                zone_ranges[index] = distance
            
            # Set ranges ke LaserScan message
            zone_scan.ranges = zone_ranges
            zone_scan.intensities = []  # Kosong untuk sementara
            
            # Publish LaserScan hasil zona
            self.zone_publisher.publish(zone_scan)
            
            # Log informasi deteksi
            detection_info = []
            total_detections = 0
            
            for zone_id, result in self.zone_detection_results.items():
                if result['enabled'] and result['detected']:
                    detection_info.append(
                        f"{result['name']}: {result['detection_count']} objek, "
                        f"terdekat {result['min_distance']:.2f}m di {result['closest_angle']:.1f}°"
                    )
                    total_detections += result['detection_count']
            
            # Log ringkasan jika ada deteksi
            if detection_info:
                self.get_logger().info(f"DETEKSI [{total_detections} total]: {' | '.join(detection_info)}")
                
        except Exception as e:
            self.get_logger().error(f"Error dalam publish_zone_results: {str(e)}")
    
    def get_detection_summary(self):
        """Mengembalikan ringkasan deteksi dalam format dictionary"""
        summary = {
            'total_zones': len(self.zone_config),
            'active_zones': self.get_active_zone_count(),
            'detecting_zones': 0,
            'total_detections': 0,
            'zones': {}
        }
        
        for zone_id, result in self.zone_detection_results.items():
            if result['enabled']:
                if result['detected']:
                    summary['detecting_zones'] += 1
                    summary['total_detections'] += result['detection_count']
                
                summary['zones'][zone_id] = {
                    'name': result['name'],
                    'detected': result['detected'],
                    'count': result['detection_count'],
                    'min_distance': result['min_distance'],
                    'closest_angle': result['closest_angle']
                }
        
        return summary


def main(args=None):
    rclpy.init(args=args)
    
    # Buat node
    node = LaserFilter()
    
    try:
        node.get_logger().info("LaserFilter node siap! Contoh penggunaan:")
        node.get_logger().info("- Lihat semua zona: node.list_zones()")
        node.get_logger().info("- Aktifkan zona: node.enable_zone('zone_2')")
        node.get_logger().info("- Update zona: node.update_zone_config('zone_1', max_distance=2.0)")
        
        # Contoh penggunaan update konfigurasi zona
        # Uncomment dan sesuaikan jika diperlukan
        
        # Mengubah parameter zona
        # node.update_zone_config('zone_1', start_angle=-30, end_angle=30, max_distance=1.5)
        
        # Mengaktifkan/menonaktifkan zona individu
        # node.disable_zone('zone_3')  # Nonaktifkan zona belakang
        # node.enable_zone('zone_3')   # Aktifkan kembali zona belakang
        
        # Menambah zona baru secara dinamis
        # node.add_zone('zone_6', 'ATAS', -30, 30, 2.0)  # Zona baru
        # node.add_zone('zone_7', 'BAWAH', 150, 210, 0.3)  # Zona lain
        
        # Menghapus zona
        # node.remove_zone('zone_5')
        
        # Melihat daftar semua zona
        # node.list_zones()
        
        # Mengaktifkan/menonaktifkan semua zona
        # node.disable_all_zones()     # Nonaktifkan semua zona
        # node.enable_all_zones()      # Aktifkan semua zona
        
        # Cek status zona
        # status = node.get_zone_status()
        # print("Status zona:", status)
        
        rclpy.spin(node)
        
    except KeyboardInterrupt:
        node.get_logger().info('Node dihentikan oleh user')
    
    finally:
        # Cleanup
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
