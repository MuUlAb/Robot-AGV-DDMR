#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Pose, Point, Quaternion
from std_msgs.msg import Header
import numpy as np
import math
from scipy.ndimage import distance_transform_edt
from collections import deque

class CostmapGenerator(Node):
    def __init__(self):
        super().__init__('costmap_generator')
        
        # Subscriber untuk topic /map
        self.map_subscription = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            10)
        
        # Publisher untuk topic /global_costmap
        self.costmap_publisher = self.create_publisher(
            OccupancyGrid,
            '/global_costmap',
            10)
        
        # Parameter untuk robot diameter 80cm (radius 40cm)
        # Perbesar semua parameter untuk robot yang lebih besar
        self.declare_parameter('robot_diameter', 0.40)  # 80cm 0.16 0.35 diameter
        self.declare_parameter('safety_margin', 0.1)   # 15cm 0.1 0.15 safety margin
        self.declare_parameter('inflation_radius', 1.2)  # Diperbesar dari 0.4m ke 1.2m
        self.declare_parameter('cost_scaling_factor', 8.0)  # Dikurangi untuk gradient lebih smooth
        self.declare_parameter('lethal_cost', 254)
        self.declare_parameter('inscribed_cost', 253)
        self.declare_parameter('neutral_cost', 0)
        self.declare_parameter('circumscribed_cost', 240)  # Cost untuk robot circumscribed
        self.declare_parameter('use_fast_algorithm', True)
        self.declare_parameter('min_obstacle_distance', 0.05)  # Minimum distance untuk obstacle detection
        
        # Ambil parameter
        self.robot_diameter = self.get_parameter('robot_diameter').get_parameter_value().double_value
        self.safety_margin = self.get_parameter('safety_margin').get_parameter_value().double_value
        self.inflation_radius = self.get_parameter('inflation_radius').get_parameter_value().double_value
        self.cost_scaling_factor = self.get_parameter('cost_scaling_factor').get_parameter_value().double_value
        self.lethal_cost = self.get_parameter('lethal_cost').get_parameter_value().integer_value
        self.inscribed_cost = self.get_parameter('inscribed_cost').get_parameter_value().integer_value
        self.neutral_cost = self.get_parameter('neutral_cost').get_parameter_value().integer_value
        self.circumscribed_cost = self.get_parameter('circumscribed_cost').get_parameter_value().integer_value
        self.use_fast_algorithm = self.get_parameter('use_fast_algorithm').get_parameter_value().bool_value
        self.min_obstacle_distance = self.get_parameter('min_obstacle_distance').get_parameter_value().double_value
        
        # Hitung radius robot dan zona-zona penting
        self.robot_radius = self.robot_diameter / 2.0  # 40cm
        self.inscribed_radius = self.robot_radius  # 40cm - radius robot sebenarnya
        self.circumscribed_radius = self.robot_radius * math.sqrt(2)  # ~56.6cm - untuk rotasi
        self.safe_radius = self.circumscribed_radius + self.safety_margin  # ~71.6cm - dengan safety margin
        
        # Cache untuk lookup table cost
        self.cost_lookup_table = None
        self.last_resolution = None
        
        # Logging info
        self.get_logger().info('=== Large Robot Costmap Generator Started ===')
        self.get_logger().info(f'Robot diameter: {self.robot_diameter}m ({self.robot_diameter*100:.0f}cm)')
        self.get_logger().info(f'Robot radius: {self.robot_radius}m ({self.robot_radius*100:.0f}cm)')
        self.get_logger().info(f'Inscribed radius: {self.inscribed_radius}m ({self.inscribed_radius*100:.0f}cm)')
        self.get_logger().info(f'Circumscribed radius: {self.circumscribed_radius:.3f}m ({self.circumscribed_radius*100:.1f}cm)')
        self.get_logger().info(f'Safe radius: {self.safe_radius:.3f}m ({self.safe_radius*100:.1f}cm)')
        self.get_logger().info(f'Inflation radius: {self.inflation_radius}m ({self.inflation_radius*100:.0f}cm)')
        self.get_logger().info(f'Safety margin: {self.safety_margin}m ({self.safety_margin*100:.0f}cm)')
        self.get_logger().info(f'Fast algorithm: {self.use_fast_algorithm}')
        
    def map_callback(self, msg):
        """Callback untuk memproses map dan menggenerate costmap"""
        try:
            start_time = self.get_clock().now()
            
            # Konversi data map ke numpy array
            width = msg.info.width
            height = msg.info.height
            resolution = msg.info.resolution
            
            # Validasi apakah resolution cukup untuk robot besar
            min_required_resolution = self.robot_diameter / 20.0  # Minimal 20 pixels per diameter
            if resolution > min_required_resolution:
                self.get_logger().warn(f'Map resolution ({resolution}m) might be too coarse for robot diameter ({self.robot_diameter}m). Recommended: <{min_required_resolution:.3f}m')
            
            # Reshape data ke 2D array
            map_data = np.array(msg.data, dtype=np.int8)
            map_2d = map_data.reshape((height, width))
            
            # Generate costmap dengan algoritma yang dipilih
            if self.use_fast_algorithm:
                costmap_2d = self.generate_costmap_fast(map_2d, resolution)
            else:
                costmap_2d = self.generate_costmap_wavefront(map_2d, resolution)
            
            # Tambahkan post-processing untuk robot besar
            costmap_2d = self.post_process_large_robot(costmap_2d, resolution)
            
            # Buat pesan costmap
            costmap_msg = self.create_costmap_message(costmap_2d, msg.info, msg.header)
            
            # Publish costmap
            self.costmap_publisher.publish(costmap_msg)
            
            # Log statistik
            obstacle_pixels = np.sum(costmap_2d >= self.lethal_cost)
            high_cost_pixels = np.sum(costmap_2d >= self.circumscribed_cost)
            free_pixels = np.sum(costmap_2d == self.neutral_cost)
            total_pixels = width * height
            
            # Log waktu komputasi dan statistik
            end_time = self.get_clock().now()
            duration = (end_time - start_time).nanoseconds / 1e6  # ms
            
            self.get_logger().info(
                f'Costmap generated in {duration:.1f}ms | '
                f'Obstacles: {obstacle_pixels/total_pixels*100:.1f}% | '
                f'High-cost: {high_cost_pixels/total_pixels*100:.1f}% | '
                f'Free: {free_pixels/total_pixels*100:.1f}%'
            )
            
        except Exception as e:
            self.get_logger().error(f'Error dalam memproses map: {str(e)}')
    
    def generate_costmap_fast(self, map_2d, resolution):
        """Generate costmap menggunakan Distance Transform untuk robot besar"""
        height, width = map_2d.shape
        
        # Buat binary mask untuk obstacle dan unknown
        obstacles = (map_2d == 100) | (map_2d == -1)
        free_space = ~obstacles
        
        # Hitung distance transform untuk free space
        distances_pixels = distance_transform_edt(free_space)
        distances_meters = distances_pixels * resolution
        
        # Inisialisasi costmap
        costmap = np.full((height, width), self.lethal_cost, dtype=np.uint8)
        
        # Update cost lookup table jika resolution berubah
        if self.last_resolution != resolution:
            self.update_cost_lookup_table(resolution)
            self.last_resolution = resolution
        
        # Vectorized cost assignment untuk area dalam inflation radius
        free_mask = free_space & (distances_meters <= self.inflation_radius)
        if np.any(free_mask):
            # Gunakan lookup table untuk performa maksimal
            distance_indices = np.round(distances_meters[free_mask] / resolution).astype(int)
            distance_indices = np.clip(distance_indices, 0, len(self.cost_lookup_table) - 1)
            costmap[free_mask] = self.cost_lookup_table[distance_indices]
        
        # Area di luar inflation radius = neutral cost
        far_free_mask = free_space & (distances_meters > self.inflation_radius)
        costmap[far_free_mask] = self.neutral_cost
        
        return costmap
    
    def generate_costmap_wavefront(self, map_2d, resolution):
        """Generate costmap menggunakan Wavefront Algorithm untuk robot besar"""
        height, width = map_2d.shape
        costmap = np.full((height, width), self.lethal_cost, dtype=np.uint8)
        
        # Radius dalam pixels
        inflation_radius_pixels = int(math.ceil(self.inflation_radius / resolution))
        
        # Temukan obstacle
        obstacles = np.where((map_2d == 100) | (map_2d == -1))
        obstacle_set = set(zip(obstacles[0], obstacles[1]))
        
        # BFS queue untuk wavefront
        queue = deque()
        visited = np.zeros((height, width), dtype=bool)
        
        # Mulai dari semua obstacle
        for y, x in zip(obstacles[0], obstacles[1]):
            queue.append((x, y, 0))  # x, y, distance
            visited[y, x] = True
        
        # Directions untuk 8-connectivity
        directions = [(-1,-1), (-1,0), (-1,1), (0,-1), (0,1), (1,-1), (1,0), (1,1)]
        
        while queue:
            x, y, dist = queue.popleft()
            
            if dist > inflation_radius_pixels:
                continue
                
            # Hitung cost berdasarkan jarak
            distance_meters = dist * resolution
            cost = self.calculate_cost(distance_meters)
            
            if (y, x) not in obstacle_set:  # Jangan overwrite obstacle
                costmap[y, x] = min(costmap[y, x], cost)
            
            # Expand ke neighbor
            for dx, dy in directions:
                nx, ny = x + dx, y + dy
                if (0 <= nx < width and 0 <= ny < height and 
                    not visited[ny, nx]):
                    queue.append((nx, ny, dist + 1))
                    visited[ny, nx] = True
        
        # Set neutral cost untuk area yang tidak terpengaruh inflasi
        unvisited_free = ~visited & (map_2d == 0)
        costmap[unvisited_free] = self.neutral_cost
        
        return costmap
    
    def update_cost_lookup_table(self, resolution):
        """Update lookup table untuk cost berdasarkan jarak - disesuaikan untuk robot besar"""
        max_pixels = int(self.inflation_radius / resolution) + 1
        self.cost_lookup_table = np.zeros(max_pixels + 1, dtype=np.uint8)
        
        for i in range(max_pixels + 1):
            distance_meters = i * resolution
            self.cost_lookup_table[i] = self.calculate_cost(distance_meters)
    
    def calculate_cost(self, distance_meters):
        """Hitung cost berdasarkan jarak dalam meter - disesuaikan untuk robot diameter 80cm"""
        if distance_meters <= self.min_obstacle_distance:
            return self.lethal_cost
        
        # Zona-zona cost berdasarkan ukuran robot
        if distance_meters <= self.inscribed_radius:
            # Dalam radius robot - lethal cost
            return self.lethal_cost
        elif distance_meters <= self.circumscribed_radius:
            # Dalam radius rotasi robot - inscribed cost
            return self.inscribed_cost
        elif distance_meters <= self.safe_radius:
            # Dalam zona safety margin - circumscribed cost
            return self.circumscribed_cost
        elif distance_meters >= self.inflation_radius:
            # Di luar inflation radius - neutral cost
            return self.neutral_cost
        else:
            # Zona transisi dengan exponential decay
            normalized_distance = (distance_meters - self.safe_radius) / (self.inflation_radius - self.safe_radius)
            factor = math.exp(-self.cost_scaling_factor * normalized_distance)
            cost = int((self.circumscribed_cost - self.neutral_cost) * factor + self.neutral_cost)
            return max(cost, self.neutral_cost + 1)
    
    def post_process_large_robot(self, costmap, resolution):
        """Post-processing khusus untuk robot besar"""
        # Deteksi koridor sempit yang tidak bisa dilalui robot
        narrow_passages = self.detect_narrow_passages(costmap, resolution)
        
        # Tandai koridor sempit sebagai high cost
        costmap[narrow_passages] = self.inscribed_cost
        
        # Smooth cost transitions untuk robot besar
        costmap = self.smooth_cost_transitions(costmap)
        
        return costmap
    
    def detect_narrow_passages(self, costmap, resolution):
        """Deteksi koridor yang terlalu sempit untuk robot diameter 80cm"""
        height, width = costmap.shape
        min_passage_width_pixels = int(math.ceil((self.robot_diameter + 0.1) / resolution))  # +10cm buffer
        
        narrow_mask = np.zeros((height, width), dtype=bool)
        
        # Check horizontal passages
        for y in range(height):
            free_spaces = costmap[y, :] <= self.circumscribed_cost
            if np.any(free_spaces):
                # Find continuous free segments
                segments = self.find_continuous_segments(free_spaces)
                for start, end in segments:
                    if (end - start) < min_passage_width_pixels:
                        narrow_mask[y, start:end] = True
        
        # Check vertical passages
        for x in range(width):
            free_spaces = costmap[:, x] <= self.circumscribed_cost
            if np.any(free_spaces):
                segments = self.find_continuous_segments(free_spaces)
                for start, end in segments:
                    if (end - start) < min_passage_width_pixels:
                        narrow_mask[start:end, x] = True
        
        return narrow_mask
    
    def find_continuous_segments(self, boolean_array):
        """Temukan segmen continuous True dalam boolean array"""
        segments = []
        start = None
        
        for i, val in enumerate(boolean_array):
            if val and start is None:
                start = i
            elif not val and start is not None:
                segments.append((start, i))
                start = None
        
        if start is not None:
            segments.append((start, len(boolean_array)))
        
        return segments
    
    def smooth_cost_transitions(self, costmap):
        """Smooth transisi cost untuk robot besar"""
        # Gunakan median filter untuk smooth transitions
        from scipy.ndimage import median_filter
        
        # Hanya smooth area dengan cost menengah
        medium_cost_mask = (costmap > self.neutral_cost) & (costmap < self.inscribed_cost)
        
        if np.any(medium_cost_mask):
            smoothed_region = median_filter(costmap, size=3)
            costmap[medium_cost_mask] = smoothed_region[medium_cost_mask]
        
        return costmap
    
    def create_costmap_message(self, costmap_2d, map_info, header):
        """Buat pesan ROS2 OccupancyGrid untuk costmap"""
        costmap_msg = OccupancyGrid()
        
        costmap_msg.header = Header()
        costmap_msg.header.stamp = self.get_clock().now().to_msg()
        costmap_msg.header.frame_id = header.frame_id
        
        costmap_msg.info = map_info
        
        # Flatten dan convert ke list
        costmap_1d = costmap_2d.flatten()
        costmap_msg.data = costmap_1d.astype(np.int8).tolist()
        
        return costmap_msg

def main(args=None):
    rclpy.init(args=args)
    
    try:
        costmap_generator = CostmapGenerator()
        
        # Log robot specifications saat startup
        costmap_generator.get_logger().info("=== ROBOT SPECIFICATIONS ===")
        costmap_generator.get_logger().info(f"Diameter: {costmap_generator.robot_diameter*100:.0f}cm")
        costmap_generator.get_logger().info(f"Minimum corridor width: {(costmap_generator.robot_diameter + 0.1)*100:.0f}cm")
        costmap_generator.get_logger().info(f"Recommended map resolution: <{costmap_generator.robot_diameter/20:.3f}m")
        costmap_generator.get_logger().info("=============================")
        
        rclpy.spin(costmap_generator)
        
    except KeyboardInterrupt:
        pass
    
    except Exception as e:
        print(f'Error: {e}')
    
    finally:
        if 'costmap_generator' in locals():
            costmap_generator.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
