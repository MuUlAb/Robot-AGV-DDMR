#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros import TransformListener, Buffer
import tf2_geometry_msgs
import numpy as np
from collections import deque
import threading

class TrajectoryPathPublisher(Node):
    def __init__(self):
        super().__init__('trajectory_path_publisher')
        
        # Parameters
        self.declare_parameter('max_path_points', 1000)
        self.declare_parameter('min_distance_threshold', 0.05)  # minimum distance to add new point (meters)
        self.declare_parameter('publish_rate', 1.0)  # Hz
        self.declare_parameter('odom_path_topic', '/trajectory_path_odom')
        self.declare_parameter('map_path_topic', '/trajectory_path_map')  # Changed from base_footprint to map
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('map_frame', 'map')  # Changed from base_footprint to map
        self.declare_parameter('base_footprint_frame', 'base_footprint')  # Added for reference
        self.declare_parameter('transform_timeout', 1.0)  # seconds
        
        # Get parameters
        self.max_path_points = self.get_parameter('max_path_points').get_parameter_value().integer_value
        self.min_distance_threshold = self.get_parameter('min_distance_threshold').get_parameter_value().double_value
        self.publish_rate = self.get_parameter('publish_rate').get_parameter_value().double_value
        self.odom_path_topic = self.get_parameter('odom_path_topic').get_parameter_value().string_value
        self.map_path_topic = self.get_parameter('map_path_topic').get_parameter_value().string_value
        self.odom_frame = self.get_parameter('odom_frame').get_parameter_value().string_value
        self.map_frame = self.get_parameter('map_frame').get_parameter_value().string_value
        self.base_footprint_frame = self.get_parameter('base_footprint_frame').get_parameter_value().string_value
        self.transform_timeout = self.get_parameter('transform_timeout').get_parameter_value().double_value
        
        # TF2 setup
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # Data storage for both trajectories
        self.odom_trajectory_points = deque(maxlen=self.max_path_points)
        self.map_trajectory_points = deque(maxlen=self.max_path_points)  # Changed from base_footprint to map
        
        # Last positions for distance checking
        self.last_odom_position = None
        self.last_map_position = None  # Changed from base_footprint to map
        
        # Threading lock for data safety
        self.data_lock = threading.Lock()
        
        # Subscriber to odometry
        self.odom_subscriber = self.create_subscription(
            Odometry,
            '/odometry/compensation',
            self.odometry_callback,
            10
        )
        
        # Publishers for both paths
        self.odom_path_publisher = self.create_publisher(
            Path,
            self.odom_path_topic,
            10
        )
        
        self.map_path_publisher = self.create_publisher(  # Changed from base_footprint to map
            Path,
            self.map_path_topic,
            10
        )
        
        # Timer for publishing paths
        self.publish_timer = self.create_timer(
            1.0 / self.publish_rate, 
            self.publish_paths
        )
        
        # Path message templates
        self.odom_path_msg = Path()
        self.odom_path_msg.header.frame_id = self.odom_frame
        
        self.map_path_msg = Path()  # Changed from base_footprint to map
        self.map_path_msg.header.frame_id = self.map_frame
        
        # Statistics for both trajectories
        self.odom_stats = {
            'total_distance_traveled': 0.0,
            'points_added': 0,
            'points_skipped': 0
        }
        
        self.map_stats = {  # Changed from base_footprint to map
            'total_distance_traveled': 0.0,
            'points_added': 0,
            'points_skipped': 0
        }
        
        # Transform statistics
        self.transform_success_count = 0
        self.transform_failure_count = 0
        
        # Timer to check TF frames after a short delay
        self.create_timer(2.0, self.check_tf_frames_once)
        
        self.get_logger().info('SLAM Trajectory Path Publisher Node initialized')
        self.get_logger().info(f'Parameters:')
        self.get_logger().info(f'  - Max path points: {self.max_path_points}')
        self.get_logger().info(f'  - Min distance threshold: {self.min_distance_threshold} m')
        self.get_logger().info(f'  - Publish rate: {self.publish_rate} Hz')
        self.get_logger().info(f'  - Odom frame: {self.odom_frame}')
        self.get_logger().info(f'  - Map frame: {self.map_frame}')
        self.get_logger().info(f'  - Base footprint frame: {self.base_footprint_frame}')
        self.get_logger().info(f'Topics:')
        self.get_logger().info(f'  - Subscribing to: /odometry/compensation')
        self.get_logger().info(f'  - Publishing odom path to: {self.odom_path_topic}')
        self.get_logger().info(f'  - Publishing map path to: {self.map_path_topic}')
        self.get_logger().info(f'Expected TF tree: {self.map_frame} -> {self.odom_frame} -> {self.base_footprint_frame} -> base_link')
    
    def check_tf_frames_once(self):
        """Check TF frames once after initialization"""
        try:
            # Check if map -> odom transform exists
            if self.tf_buffer.can_transform(
                self.map_frame,
                self.odom_frame,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=1.0)
            ):
                self.get_logger().info(f'✅ Transform available: {self.odom_frame} -> {self.map_frame}')
            else:
                self.get_logger().warn(f'❌ Transform NOT available: {self.odom_frame} -> {self.map_frame}')
                self.get_logger().warn('Make sure SLAM Toolbox is running and publishing map->odom transform')
            
            # Check if odom -> base_footprint transform exists  
            if self.tf_buffer.can_transform(
                self.odom_frame,
                self.base_footprint_frame,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=1.0)
            ):
                self.get_logger().info(f'✅ Transform available: {self.base_footprint_frame} -> {self.odom_frame}')
            else:
                self.get_logger().warn(f'❌ Transform NOT available: {self.base_footprint_frame} -> {self.odom_frame}')
                self.get_logger().warn('Make sure robot_state_publisher is running')
                
        except Exception as e:
            self.get_logger().error(f'Error checking TF frames: {str(e)}')
    
    def odometry_callback(self, msg):
        """Callback untuk data odometry"""
        with self.data_lock:
            # Process odometry trajectory (original frame)
            odom_position = {
                'x': msg.pose.pose.position.x,
                'y': msg.pose.pose.position.y,
                'z': msg.pose.pose.position.z,
                'qx': msg.pose.pose.orientation.x,
                'qy': msg.pose.pose.orientation.y,
                'qz': msg.pose.pose.orientation.z,
                'qw': msg.pose.pose.orientation.w,
                'timestamp': msg.header.stamp
            }
            
            self.process_odom_trajectory(odom_position)
            
            # Process map trajectory (transformed from base_footprint to map)
            self.process_map_trajectory(msg)
    
    def process_odom_trajectory(self, position):
        """Process trajectory in odom frame"""
        # Check if this is the first point
        if self.last_odom_position is None:
            self.add_odom_trajectory_point(position)
            self.last_odom_position = position
            self.get_logger().info('First odom trajectory point added')
            return
        
        # Calculate distance from last point
        distance = self.calculate_distance(self.last_odom_position, position)
        
        # Only add point if distance is above threshold
        if distance >= self.min_distance_threshold:
            self.add_odom_trajectory_point(position)
            self.odom_stats['total_distance_traveled'] += distance
            self.last_odom_position = position
            self.odom_stats['points_added'] += 1
            
            # Log progress periodically
            if self.odom_stats['points_added'] % 50 == 0:
                self.get_logger().info(
                    f'Odom trajectory points: {len(self.odom_trajectory_points)}, '
                    f'Distance: {self.odom_stats["total_distance_traveled"]:.2f} m'
                )
        else:
            self.odom_stats['points_skipped'] += 1
    
    def process_map_trajectory(self, odom_msg):
        """Process trajectory transformed from base_footprint to map frame"""
        try:
            # Create PoseStamped for base_footprint (robot position)
            # We'll use the odom message but set frame to base_footprint
            base_footprint_pose = PoseStamped()
            base_footprint_pose.header.stamp = odom_msg.header.stamp
            base_footprint_pose.header.frame_id = self.base_footprint_frame
            
            # For base_footprint, position is always (0,0,0) in its own frame
            # But we want the pose of base_footprint in map frame
            base_footprint_pose.pose.position.x = 0.0
            base_footprint_pose.pose.position.y = 0.0
            base_footprint_pose.pose.position.z = 0.0
            base_footprint_pose.pose.orientation.x = 0.0
            base_footprint_pose.pose.orientation.y = 0.0
            base_footprint_pose.pose.orientation.z = 0.0
            base_footprint_pose.pose.orientation.w = 1.0
            
            # Transform base_footprint position to map frame
            transform_timeout = rclpy.duration.Duration(seconds=self.transform_timeout)
            transformed_pose = self.tf_buffer.transform(
                base_footprint_pose, 
                self.map_frame, 
                timeout=transform_timeout
            )
            
            self.transform_success_count += 1
            
            # Debug: Log first few successful transforms
            if self.transform_success_count <= 3:
                self.get_logger().info(
                    f'🗺️ Transform successful #{self.transform_success_count}: '
                    f'base_footprint -> map: ({transformed_pose.pose.position.x:.3f}, {transformed_pose.pose.position.y:.3f})'
                )
            
            # Convert to position dict
            map_position = {
                'x': transformed_pose.pose.position.x,
                'y': transformed_pose.pose.position.y,
                'z': transformed_pose.pose.position.z,
                'qx': transformed_pose.pose.orientation.x,
                'qy': transformed_pose.pose.orientation.y,
                'qz': transformed_pose.pose.orientation.z,
                'qw': transformed_pose.pose.orientation.w,
                'timestamp': transformed_pose.header.stamp
            }
            
            # Check if this is the first point
            if self.last_map_position is None:
                self.add_map_trajectory_point(map_position)
                self.last_map_position = map_position
                self.get_logger().info('First map trajectory point added')
                return
            
            # Calculate distance from last point
            distance = self.calculate_distance(self.last_map_position, map_position)
            
            # Debug: Log first few distance calculations
            if self.map_stats['points_added'] < 3:
                self.get_logger().info(
                    f'🗺️ Map distance calculated: {distance:.6f} m (threshold: {self.min_distance_threshold} m)'
                )
            
            # Only add point if distance is above threshold
            if distance >= self.min_distance_threshold:
                self.add_map_trajectory_point(map_position)
                self.map_stats['total_distance_traveled'] += distance
                self.last_map_position = map_position
                self.map_stats['points_added'] += 1
                
                # Log progress periodically
                if self.map_stats['points_added'] % 50 == 0:
                    self.get_logger().info(
                        f'Map trajectory points: {len(self.map_trajectory_points)}, '
                        f'Distance: {self.map_stats["total_distance_traveled"]:.2f} m'
                    )
            else:
                self.map_stats['points_skipped'] += 1
                
        except Exception as e:
            self.transform_failure_count += 1
            if self.transform_failure_count % 10 == 1:  # Log every 10th failure to avoid spam
                self.get_logger().warn(
                    f'Failed to transform base_footprint to {self.map_frame}: {str(e)} '
                    f'(Failures: {self.transform_failure_count})'
                )
                if 'map' in str(e).lower():
                    self.get_logger().warn('💡 Make sure SLAM Toolbox is running and publishing map->odom transform')
    
    def calculate_distance(self, pos1, pos2):
        """Calculate Euclidean distance between two positions"""
        dx = pos2['x'] - pos1['x']
        dy = pos2['y'] - pos1['y']
        dz = pos2['z'] - pos1['z']
        return np.sqrt(dx*dx + dy*dy + dz*dz)
    
    def add_odom_trajectory_point(self, position):
        """Add a new point to the odom trajectory"""
        pose_stamped = PoseStamped()
        pose_stamped.header.stamp = position['timestamp']
        pose_stamped.header.frame_id = self.odom_frame
        
        # Set position
        pose_stamped.pose.position.x = position['x']
        pose_stamped.pose.position.y = position['y']
        pose_stamped.pose.position.z = position['z']
        
        # Set orientation
        pose_stamped.pose.orientation.x = position['qx']
        pose_stamped.pose.orientation.y = position['qy']
        pose_stamped.pose.orientation.z = position['qz']
        pose_stamped.pose.orientation.w = position['qw']
        
        # Add to trajectory
        self.odom_trajectory_points.append(pose_stamped)
    
    def add_map_trajectory_point(self, position):
        """Add a new point to the map trajectory"""
        pose_stamped = PoseStamped()
        pose_stamped.header.stamp = position['timestamp']
        pose_stamped.header.frame_id = self.map_frame
        
        # Set position
        pose_stamped.pose.position.x = position['x']
        pose_stamped.pose.position.y = position['y']
        pose_stamped.pose.position.z = position['z']
        
        # Set orientation
        pose_stamped.pose.orientation.x = position['qx']
        pose_stamped.pose.orientation.y = position['qy']
        pose_stamped.pose.orientation.z = position['qz']
        pose_stamped.pose.orientation.w = position['qw']
        
        # Add to trajectory
        self.map_trajectory_points.append(pose_stamped)
    
    def publish_paths(self):
        """Publish both trajectory paths"""
        with self.data_lock:
            current_time = self.get_clock().now().to_msg()
            
            # Publish odom path
            if len(self.odom_trajectory_points) > 0:
                self.odom_path_msg.header.stamp = current_time
                self.odom_path_msg.poses = list(self.odom_trajectory_points)
                self.odom_path_publisher.publish(self.odom_path_msg)
            
            # Publish map path
            if len(self.map_trajectory_points) > 0:
                self.map_path_msg.header.stamp = current_time
                self.map_path_msg.poses = list(self.map_trajectory_points)
                self.map_path_publisher.publish(self.map_path_msg)
    
    def get_combined_statistics(self):
        """Get statistics for both trajectories"""
        with self.data_lock:
            stats = {
                'odom': {
                    'total_points': len(self.odom_trajectory_points),
                    'points_added': self.odom_stats['points_added'],
                    'points_skipped': self.odom_stats['points_skipped'],
                    'total_distance': self.odom_stats['total_distance_traveled'],
                    'frame': self.odom_frame
                },
                'map': {  # Changed from base_footprint to map
                    'total_points': len(self.map_trajectory_points),
                    'points_added': self.map_stats['points_added'],
                    'points_skipped': self.map_stats['points_skipped'],
                    'total_distance': self.map_stats['total_distance_traveled'],
                    'frame': self.map_frame
                },
                'transform': {
                    'success_count': self.transform_success_count,
                    'failure_count': self.transform_failure_count,
                    'success_rate': (self.transform_success_count / 
                                   max(1, self.transform_success_count + self.transform_failure_count)) * 100
                },
                'max_capacity': self.max_path_points
            }
            return stats
    
    def print_statistics(self):
        """Print comprehensive statistics for both trajectories"""
        stats = self.get_combined_statistics()
        
        print("\n" + "="*60)
        print("SLAM TRAJECTORY PATH STATISTICS")
        print("="*60)
        
        print(f"🔄 TRANSFORM STATISTICS:")
        print(f"   Transform Success: {stats['transform']['success_count']}")
        print(f"   Transform Failures: {stats['transform']['failure_count']}")
        print(f"   Success Rate: {stats['transform']['success_rate']:.1f}%")
        
        # Statistics for both trajectories
        for traj_name in ['odom', 'map']:  # Changed from base_footprint to map
            traj_stats = stats[traj_name]
            
            print(f"\n📊 {traj_name.upper()} TRAJECTORY ({traj_stats['frame']} frame):")
            print(f"   Total Points: {traj_stats['total_points']}")
            print(f"   Points Added: {traj_stats['points_added']}")
            print(f"   Points Skipped: {traj_stats['points_skipped']}")
            print(f"   Total Distance: {traj_stats['total_distance']:.3f} m")
        
        print(f"\n📋 GENERAL INFO:")
        print(f"   Max Capacity: {stats['max_capacity']} points per trajectory")
        print(f"   Distance Threshold: {self.min_distance_threshold} m")
        print(f"   Expected TF Tree: {self.map_frame} -> {self.odom_frame} -> {self.base_footprint_frame} -> base_link")
        
        print("="*60)

def main(args=None):
    rclpy.init(args=args)
    
    try:
        node = TrajectoryPathPublisher()
        
        print("\n🚀 SLAM Trajectory Path Publisher Node Started!")
        print(f"📡 Subscribing to: /odometry/compensation")
        print(f"📤 Publishing odom path to: {node.odom_path_topic}")
        print(f"📤 Publishing map path to: {node.map_path_topic}")
        print(f"🔄 TF Chain: {node.map_frame} -> {node.odom_frame} -> {node.base_footprint_frame}")
        print("🗺️ Building SLAM trajectory paths...")
        print("📊 Press Ctrl+C to stop and show statistics")
        
        rclpy.spin(node)
        
    except KeyboardInterrupt:
        print("\n🛑 Stopping node...")
        
        if 'node' in locals():
            node.print_statistics()
            
    finally:
        if 'node' in locals():
            node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
