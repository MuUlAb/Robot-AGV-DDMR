#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

import numpy as np
import math
import time
from collections import deque
import heapq
from threading import Lock
import tf_transformations

# ROS2 Messages
from nav_msgs.msg import Path, OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Header

class DynamicPath(Node):
    def __init__(self):
        super().__init__('dynamic_path')
        
        # Parameters
        self.declare_parameter('robot_width', 0.4)
        self.declare_parameter('recovery_use_original_path', True)
        self.declare_parameter('costmap_safe_threshold', 200)  # Lowered for better detection
        self.declare_parameter('replan_min_interval', 0.3)     # Faster response
        self.declare_parameter('replan_max_interval', 1.5)
        self.declare_parameter('critical_distance_factor', 1.2) # Increased safety margin
        self.declare_parameter('obstacle_inflation_radius', 0.3) # New: obstacle inflation
        self.declare_parameter('scan_max_range', 2.0)          # New: limit scan range
        
        # Load parameters
        self.robot_width = self.get_parameter('robot_width').value
        self.recovery_use_original = self.get_parameter('recovery_use_original_path').value
        self.base_cost_threshold = self.get_parameter('costmap_safe_threshold').value
        self.min_replan_interval = self.get_parameter('replan_min_interval').value
        self.max_replan_interval = self.get_parameter('replan_max_interval').value
        self.critical_distance_factor = self.get_parameter('critical_distance_factor').value
        self.obstacle_inflation_radius = self.get_parameter('obstacle_inflation_radius').value
        self.scan_max_range = self.get_parameter('scan_max_range').value
        
        # Calculate robot-specific parameters
        self.robot_radius = self.robot_width / 2.0
        self.critical_distance = self.robot_radius * self.critical_distance_factor
        self.cost_threshold = self._calculate_adaptive_threshold()
        
        # LiDAR configuration from URDF
        self.lidar_rotation_offset = 1.53  # radian
        
        # State variables
        self.current_planned_path = None
        self.current_costmap = None
        self.current_odometry = None
        self.last_replan_time = 0.0
        self.current_obstacle_state = None
        self.path_published = False
        self.last_scan_msg = None  # Store last scan for costmap update
        
        # Pre-processed costmap data
        self.costmap_array = None
        self.costmap_resolution = None
        self.costmap_origin = None
        self.robot_footprint = None
        self.original_costmap_array = None  # Backup of original costmap
        
        # Thread safety
        self.data_lock = Lock()
        
        # Callback group for concurrent processing
        self.callback_group = ReentrantCallbackGroup()
        
        # Publishers
        self.path_publisher = self.create_publisher(
            Path, '/path', 10
        )
        
        # DEBUG: Publishers for visualization
        self.debug_costmap_pub = self.create_publisher(
            OccupancyGrid, '/debug_costmap', 10
        )
        
        # Subscribers
        self.planned_path_sub = self.create_subscription(
            Path, '/planned_path', self.planned_path_callback, 10,
            callback_group=self.callback_group
        )
        
        self.costmap_sub = self.create_subscription(
            OccupancyGrid, '/global_costmap', self.costmap_callback, 10,
            callback_group=self.callback_group
        )
        
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10,
            callback_group=self.callback_group
        )
        
        self.odom_sub = self.create_subscription(
            Odometry, '/odometry/compensation', self.odometry_callback, 10,
            callback_group=self.callback_group
        )
        
        self.get_logger().info(f'Enhanced Dynamic Path Planner initialized')
        self.get_logger().info(f'Robot width: {self.robot_width}m, Critical distance: {self.critical_distance:.2f}m')
        self.get_logger().info(f'Cost threshold: {self.cost_threshold}, Inflation radius: {self.obstacle_inflation_radius}m')
    
    def _calculate_adaptive_threshold(self):
        """Calculate adaptive cost threshold based on robot width - More conservative"""
        width_factor = self.robot_width / 0.4  # Normalize to 40cm baseline
        
        if width_factor <= 0.75:      # Small robot (≤30cm)
            return max(180, self.base_cost_threshold - 20)  # More sensitive
        elif width_factor >= 1.5:     # Large robot (≥60cm)
            return max(150, self.base_cost_threshold - 50)  # Much more sensitive
        else:
            return max(160, self.base_cost_threshold - 40)  # Conservative default
    
    def planned_path_callback(self, msg):
        """Handle new planned path - evaluate obstacles before publishing"""
        with self.data_lock:
            self.current_planned_path = msg
            self.path_published = False
            
        self.get_logger().info(f'New planned path received with {len(msg.poses)} waypoints')
        
        # Reset costmap to original state when new path arrives
        self._reset_costmap_to_original()
        
        # Evaluate and publish path
        self._evaluate_and_publish_path()
    
    def costmap_callback(self, msg):
        """Cache costmap for efficient A* planning"""
        with self.data_lock:
            self.current_costmap = msg
            self._preprocess_costmap()
        
        self.get_logger().debug('Costmap updated and preprocessed')
    
    def odometry_callback(self, msg):
        """Update robot position"""
        with self.data_lock:
            self.current_odometry = msg
    
    def scan_callback(self, msg):
        """Process obstacle detection and update costmap in real-time"""
        # Store scan data for costmap updates
        self.last_scan_msg = msg
        
        # Enhanced obstacle analysis
        obstacle_state = self._analyze_obstacles_enhanced(msg)
        
        with self.data_lock:
            self.current_obstacle_state = obstacle_state
            
        # Log obstacle detection dengan detail lebih lengkap
        if obstacle_state['has_obstacles']:
            self.get_logger().info(
                f'🚨 Obstacles detected: {len(obstacle_state["threats"])} threats, '
                f'min_distance: {obstacle_state["min_distance"]:.2f}m, '
                f'critical: {obstacle_state["is_critical"]}, '
                f'closest_position: ({obstacle_state["closest_obstacle"]["x"]:.2f}, {obstacle_state["closest_obstacle"]["y"]:.2f})'
            )
        
        # Update costmap dengan obstacle data real-time
        if obstacle_state['has_obstacles']:
            self._update_costmap_with_obstacles(obstacle_state['threats'])
        
        # Immediate path evaluation
        self._evaluate_and_publish_path()
    
    def _evaluate_and_publish_path(self):
        """Central logic untuk evaluate dan publish path yang tepat"""
        with self.data_lock:
            # Check apakah semua data tersedia
            if self.current_planned_path is None:
                return
            
            # Enhanced logic dengan better decision making
            if self.current_obstacle_state is None or not self.current_obstacle_state['has_obstacles']:
                # Tidak ada obstacle - publish planned path
                self._publish_planned_path()
            else:
                # Ada obstacle - enhanced decision logic
                current_time = time.time()
                
                # Check severity dan timing
                if self._should_replan_enhanced(current_time):
                    self.last_replan_time = current_time
                    severity = "CRITICAL" if self.current_obstacle_state['is_critical'] else "NORMAL"
                    self._execute_replanning(f"OBSTACLE_DETECTED_{severity}")
                elif not self.path_published:
                    # Jika belum publish path apapun, publish planned path sebagai fallback
                    self._publish_planned_path()
    
    def _publish_planned_path(self):
        """Publish planned path dan set flag"""
        if self.current_planned_path is not None:
            self.path_publisher.publish(self.current_planned_path)
            self.path_published = True
            self.get_logger().debug('✅ Published planned path (no obstacles)')
    
    def _should_replan_enhanced(self, current_time):
        """Enhanced replan decision logic dengan severity consideration"""
        time_since_last = current_time - self.last_replan_time
        
        # Emergency: immediate replan untuk critical obstacles
        if self.current_obstacle_state['is_critical']:
            self.get_logger().info('🔥 Emergency replan triggered (critical obstacle)')
            return True
        
        # High priority: close obstacles dengan shorter interval
        if self.current_obstacle_state['min_distance'] < self.robot_radius * 2:
            if time_since_last >= self.min_replan_interval * 0.5:  # Half interval untuk urgent
                self.get_logger().info('⚡ Urgent replan triggered (close obstacle)')
                return True
        
        # Normal: respect minimum interval
        if time_since_last >= self.min_replan_interval:
            self.get_logger().info('📍 Standard replan triggered (min interval passed)')
            return True
        
        # Tidak perlu replan sekarang
        return False
    
    def _analyze_obstacles_enhanced(self, scan_msg):
        """Enhanced obstacle analysis dengan better coordinate handling"""
        if not scan_msg.ranges:
            return self._empty_obstacle_state()
        
        robot_pos = self._get_robot_position()
        robot_yaw = self._get_robot_yaw()
        
        if robot_pos is None:
            return self._empty_obstacle_state()
        
        threats = []
        min_distance = float('inf')
        closest_obstacle = None
        
        for i, range_val in enumerate(scan_msg.ranges):
            # Enhanced range validation
            if (math.isnan(range_val) or math.isinf(range_val) or 
                range_val <= 0.1 or range_val > self.scan_max_range):
                continue
            
            # Proper coordinate transformation
            lidar_angle = scan_msg.angle_min + i * scan_msg.angle_increment
            
            # Transform ke world coordinates dengan proper robot orientation
            world_angle = robot_yaw + lidar_angle - self.lidar_rotation_offset
            
            # Calculate obstacle position in world frame
            obs_x = robot_pos[0] + range_val * math.cos(world_angle)
            obs_y = robot_pos[1] + range_val * math.sin(world_angle)
            
            # Enhanced threat assessment
            if self._is_obstacle_threatening_enhanced(obs_x, obs_y, robot_pos, range_val):
                threat = {
                    'distance': range_val,
                    'world_pos': (obs_x, obs_y),
                    'angle': world_angle,
                    'lidar_angle': lidar_angle,
                    'threat_level': self._calculate_threat_level(range_val)
                }
                threats.append(threat)
                
                if range_val < min_distance:
                    min_distance = range_val
                    closest_obstacle = {'x': obs_x, 'y': obs_y, 'distance': range_val}
        
        has_obstacles = len(threats) > 0
        is_critical = min_distance < self.critical_distance if has_obstacles else False
        
        return {
            'has_obstacles': has_obstacles,
            'min_distance': min_distance,
            'threats': threats,
            'is_critical': is_critical,
            'closest_obstacle': closest_obstacle or {'x': 0, 'y': 0, 'distance': float('inf')},
            'threat_count': len(threats)
        }
    
    def _empty_obstacle_state(self):
        """Return empty obstacle state"""
        return {
            'has_obstacles': False, 
            'min_distance': float('inf'), 
            'threats': [], 
            'is_critical': False,
            'closest_obstacle': {'x': 0, 'y': 0, 'distance': float('inf')},
            'threat_count': 0
        }
    
    def _is_obstacle_threatening_enhanced(self, obs_x, obs_y, robot_pos, distance):
        """Enhanced threat assessment dengan better geometry"""
        # Distance check
        if distance > self.scan_max_range:
            return False
        
        # Calculate relative position
        rel_x = obs_x - robot_pos[0]
        rel_y = obs_y - robot_pos[1]
        
        # Distance dari robot center
        robot_distance = math.sqrt(rel_x*rel_x + rel_y*rel_y)
        
        # Threat zone: expanded robot radius dengan safety margin
        threat_radius = self.robot_radius + self.obstacle_inflation_radius
        
        # Check if dalam threat zone
        if robot_distance <= threat_radius:
            return True
        
        # Check if obstacle dalam projected path (simplified)
        # Ini bisa di-enhance dengan actual path checking
        robot_yaw = self._get_robot_yaw()
        if robot_yaw is not None:
            # Check if obstacle di depan robot dalam cone
            angle_to_obstacle = math.atan2(rel_y, rel_x)
            angle_diff = abs(self._normalize_angle(angle_to_obstacle - robot_yaw))
            
            # Threat cone: ±45 degrees di depan robot dalam jarak tertentu
            if angle_diff < math.pi/4 and robot_distance < threat_radius * 2:
                return True
        
        return False
    
    def _calculate_threat_level(self, distance):
        """Calculate threat level berdasarkan distance"""
        if distance < self.critical_distance:
            return 'CRITICAL'
        elif distance < self.robot_radius * 2:
            return 'HIGH'
        elif distance < self.robot_radius * 3:
            return 'MEDIUM'
        else:
            return 'LOW'
    
    def _get_robot_yaw(self):
        """Extract robot yaw dari odometry"""
        if self.current_odometry is None:
            return None
        
        orientation = self.current_odometry.pose.pose.orientation
        quaternion = [orientation.x, orientation.y, orientation.z, orientation.w]
        euler = tf_transformations.euler_from_quaternion(quaternion)
        return euler[2]  # yaw
    
    def _normalize_angle(self, angle):
        """Normalize angle ke [-pi, pi]"""
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle
    
    def _update_costmap_with_obstacles(self, threats):
        """Update costmap dengan obstacle data real-time - KEY FIX"""
        if self.costmap_array is None or not threats:
            return
        
        # Reset ke original costmap dulu
        if self.original_costmap_array is not None:
            self.costmap_array = self.original_costmap_array.copy()
        
        height, width = self.costmap_array.shape
        updated_cells = 0
        
        for threat in threats:
            obs_x, obs_y = threat['world_pos']
            
            # Convert ke grid coordinates
            grid_x, grid_y = self._world_to_grid(obs_x, obs_y)
            
            # Inflate obstacle dengan radius
            inflation_cells = int(self.obstacle_inflation_radius / self.costmap_resolution)
            
            for dx in range(-inflation_cells, inflation_cells + 1):
                for dy in range(-inflation_cells, inflation_cells + 1):
                    cell_x, cell_y = grid_x + dx, grid_y + dy
                    
                    # Check bounds
                    if not (0 <= cell_x < width and 0 <= cell_y < height):
                        continue
                    
                    # Calculate distance untuk graduated cost
                    cell_distance = math.sqrt(dx*dx + dy*dy)
                    
                    if cell_distance <= inflation_cells:
                        # Set high cost berdasarkan distance
                        if cell_distance <= inflation_cells * 0.5:
                            new_cost = 254  # Lethal obstacle
                        else:
                            # Graduated cost
                            cost_factor = 1.0 - (cell_distance / inflation_cells)
                            new_cost = int(200 + cost_factor * 54)  # 200-254 range
                        
                        # Update only if higher cost
                        current_cost = self.costmap_array[cell_y, cell_x]
                        if current_cost >= 0 and new_cost > current_cost:
                            self.costmap_array[cell_y, cell_x] = new_cost
                            updated_cells += 1
        
        if updated_cells > 0:
            self.get_logger().info(f'🗺️  Updated {updated_cells} costmap cells with obstacle data')
            
            # Publish debug costmap
            self._publish_debug_costmap()
    
    def _reset_costmap_to_original(self):
        """Reset costmap ke state original"""
        if self.original_costmap_array is not None and self.costmap_array is not None:
            self.costmap_array = self.original_costmap_array.copy()
            self.get_logger().debug('🔄 Reset costmap to original state')
    
    def _publish_debug_costmap(self):
        """Publish debug costmap untuk visualization"""
        if self.current_costmap is None or self.costmap_array is None:
            return
        
        debug_costmap = OccupancyGrid()
        debug_costmap.header = self.current_costmap.header
        debug_costmap.info = self.current_costmap.info
        
        # Convert numpy array back to list
        debug_costmap.data = self.costmap_array.flatten().astype(int).tolist()
        
        self.debug_costmap_pub.publish(debug_costmap)
    
    def _execute_replanning(self, reason):
        """Execute A* re-planning dengan enhanced obstacle awareness"""
        if not self._can_replan():
            self.get_logger().warn('❌ Cannot replan - missing required data, applying recovery')
            self._apply_recovery_behavior()
            return
        
        self.get_logger().info(f'🔄 Executing re-planning: {reason}')
        
        # Extract start and goal
        start_pos = self._get_robot_position()
        goal_pos = self._get_goal_position()
        
        if start_pos is None or goal_pos is None:
            self.get_logger().error('❌ Cannot extract start or goal position')
            self._apply_recovery_behavior()
            return
        
        # Log planning details
        self.get_logger().info(f'📍 Planning from ({start_pos[0]:.2f}, {start_pos[1]:.2f}) to ({goal_pos[0]:.2f}, {goal_pos[1]:.2f})')
        
        # Execute A* planning dengan updated costmap
        new_path = self._plan_path_astar_enhanced(start_pos, goal_pos)
        
        if new_path is not None:
            self.path_publisher.publish(new_path)
            self.path_published = True
            self.get_logger().info(f'✅ New path published with {len(new_path.poses)} waypoints')
        else:
            self.get_logger().warn('❌ A* planning failed - applying recovery')
            self._apply_recovery_behavior()
    
    def _can_replan(self):
        """Check if all required data is available for re-planning"""
        return (self.current_costmap is not None and 
                self.current_odometry is not None and 
                self.current_planned_path is not None and
                self.costmap_array is not None)
    
    def _get_robot_position(self):
        """Extract robot position from odometry"""
        if self.current_odometry is None:
            return None
        
        pos = self.current_odometry.pose.pose.position
        return (pos.x, pos.y)
    
    def _get_goal_position(self):
        """Extract goal from last waypoint of planned path"""
        if self.current_planned_path is None or not self.current_planned_path.poses:
            return None
        
        goal_pose = self.current_planned_path.poses[-1].pose.position
        return (goal_pose.x, goal_pose.y)
    
    def _preprocess_costmap(self):
        """Pre-process costmap for efficient A* access"""
        if self.current_costmap is None:
            return
        
        # Convert to numpy array for efficient processing
        width = self.current_costmap.info.width
        height = self.current_costmap.info.height
        
        self.costmap_array = np.array(self.current_costmap.data).reshape((height, width))
        
        # Store original costmap untuk reset
        self.original_costmap_array = self.costmap_array.copy()
        
        self.costmap_resolution = self.current_costmap.info.resolution
        self.costmap_origin = (
            self.current_costmap.info.origin.position.x,
            self.current_costmap.info.origin.position.y
        )
        
        # Enhanced robot footprint dengan safety margin
        robot_radius_cells = int(self.robot_radius / self.costmap_resolution)
        safety_margin_cells = int(0.1 / self.costmap_resolution)  # 10cm extra safety
        self.robot_footprint = self._generate_robot_footprint_enhanced(robot_radius_cells + safety_margin_cells)
        
        self.get_logger().info(f'🗺️  Costmap preprocessed: {width}x{height}, robot footprint: {len(self.robot_footprint)} cells')
    
    def _generate_robot_footprint_enhanced(self, radius_cells):
        """Generate enhanced circular footprint dengan safety margin"""
        footprint = []
        for dx in range(-radius_cells, radius_cells + 1):
            for dy in range(-radius_cells, radius_cells + 1):
                distance = math.sqrt(dx*dx + dy*dy)
                if distance <= radius_cells:
                    footprint.append((dx, dy))
        
        self.get_logger().debug(f'🤖 Generated robot footprint: radius={radius_cells} cells, total={len(footprint)} cells')
        return footprint
    
    def _world_to_grid(self, world_x, world_y):
        """Convert world coordinates to grid coordinates"""
        grid_x = int((world_x - self.costmap_origin[0]) / self.costmap_resolution)
        grid_y = int((world_y - self.costmap_origin[1]) / self.costmap_resolution)
        return grid_x, grid_y
    
    def _grid_to_world(self, grid_x, grid_y):
        """Convert grid coordinates to world coordinates"""
        world_x = grid_x * self.costmap_resolution + self.costmap_origin[0]
        world_y = grid_y * self.costmap_resolution + self.costmap_origin[1]
        return world_x, world_y
    
    def _is_valid_grid(self, grid_x, grid_y):
        """Check if grid coordinates are valid"""
        if self.costmap_array is None:
            return False
        height, width = self.costmap_array.shape
        return 0 <= grid_x < width and 0 <= grid_y < height
    
    def _is_cell_safe_enhanced(self, grid_x, grid_y):
        """Enhanced safety check dengan detailed logging"""
        if self.costmap_array is None:
            return False
            
        height, width = self.costmap_array.shape
        
        # Check all cells in robot footprint
        for dx, dy in self.robot_footprint:
            cell_x, cell_y = grid_x + dx, grid_y + dy
            
            # Check bounds
            if not (0 <= cell_x < width and 0 <= cell_y < height):
                self.get_logger().debug(f'🚫 Cell ({cell_x},{cell_y}) out of bounds')
                return False
            
            # Check cost - handle unknown cells (-1) as obstacles
            cell_cost = self.costmap_array[cell_y, cell_x]
            
            if cell_cost < 0:  # Unknown cell
                self.get_logger().debug(f'🚫 Unknown cell at ({cell_x},{cell_y})')
                return False
            elif cell_cost >= self.cost_threshold:
                self.get_logger().debug(f'🚫 Unsafe cell at ({cell_x},{cell_y}): cost={cell_cost}, threshold={self.cost_threshold}')
                return False
        
        return True
    
    def _plan_path_astar_enhanced(self, start_pos, goal_pos):
        """Enhanced A* path planning dengan better heuristics"""
        # Convert to grid coordinates
        start_grid = self._world_to_grid(start_pos[0], start_pos[1])
        goal_grid = self._world_to_grid(goal_pos[0], goal_pos[1])
        
        self.get_logger().info(f'🎯 A* planning from grid {start_grid} to {goal_grid}')
        
        # Check if start and goal are valid
        if not self._is_cell_safe_enhanced(start_grid[0], start_grid[1]):
            self.get_logger().warn('⚠️  Start position is not safe')
            # Try to find nearby safe cell
            start_grid = self._find_nearest_safe_cell(start_grid[0], start_grid[1])
            if start_grid is None:
                return None
            
        if not self._is_cell_safe_enhanced(goal_grid[0], goal_grid[1]):
            self.get_logger().warn('⚠️  Goal position is not safe')
            # Try to find nearby safe cell
            goal_grid = self._find_nearest_safe_cell(goal_grid[0], goal_grid[1])
            if goal_grid is None:
                return None
        
        # Enhanced A* algorithm
        open_set = [(0, start_grid)]
        came_from = {}
        g_score = {start_grid: 0}
        f_score = {start_grid: self._heuristic_enhanced(start_grid, goal_grid)}
        closed_set = set()
        
        nodes_explored = 0
        max_nodes = 15000  # Increased limit
        
        while open_set and nodes_explored < max_nodes:
            current = heapq.heappop(open_set)[1]
            nodes_explored += 1
            
            if current == goal_grid:
                # Reconstruct path
                path = self._reconstruct_path_enhanced(came_from, current)
                self.get_logger().info(f'✅ A* success: {nodes_explored} nodes explored, path length: {len(path.poses)}')
                return path
            
            closed_set.add(current)
            
            # Explore neighbors (8-connected dengan diagonal cost)
            neighbors = [(-1,-1), (-1,0), (-1,1), (0,-1), (0,1), (1,-1), (1,0), (1,1)]
            
            for dx, dy in neighbors:
                neighbor = (current[0] + dx, current[1] + dy)
                
                if neighbor in closed_set:
                    continue
                
                if not self._is_cell_safe_enhanced(neighbor[0], neighbor[1]):
                    continue
                
                # Enhanced movement cost dengan diagonal penalty
                if dx != 0 and dy != 0:  # Diagonal movement
                    move_cost = math.sqrt(2) * 1.1  # Slight penalty untuk diagonal
                else:  # Straight movement
                    move_cost = 1.0
                
                # Add cost dari costmap
                cell_cost = self.costmap_array[neighbor[1], neighbor[0]]
                if cell_cost > 0:
                    cost_factor = cell_cost / 254.0  # Normalize ke [0,1]
                    move_cost += cost_factor * 2.0  # Add up to 2x cost untuk high-cost areas
                
                tentative_g = g_score[current] + move_cost
                
                if neighbor not in g_score or tentative_g < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f_score[neighbor] = tentative_g + self._heuristic_enhanced(neighbor, goal_grid)
                    
                    if not any(neighbor == item[1] for item in open_set):
                        heapq.heappush(open_set, (f_score[neighbor], neighbor))
        
        self.get_logger().warn(f'❌ A* failed: {nodes_explored} nodes explored, max: {max_nodes}')
        return None  # No path found
    
    def _find_nearest_safe_cell(self, grid_x, grid_y, max_radius=10):
        """Find nearest safe cell dalam radius tertentu"""
        for radius in range(1, max_radius + 1):
            for dx in range(-radius, radius + 1):
                for dy in range(-radius, radius + 1):
                    if abs(dx) == radius or abs(dy) == radius:  # Only check perimeter
                        candidate = (grid_x + dx, grid_y + dy)
                        if self._is_cell_safe_enhanced(candidate[0], candidate[1]):
                            self.get_logger().info(f'🎯 Found safe cell at {candidate} (radius {radius})')
                            return candidate
        return None
    
    def _heuristic_enhanced(self, pos1, pos2):
        """Enhanced heuristic untuk A* - Euclidean dengan obstacle awareness"""
        # Basic Euclidean distance
        dx = pos1[0] - pos2[0]
        dy = pos1[1] - pos2[1]
        base_distance = math.sqrt(dx*dx + dy*dy)
        
        # Add slight bias towards diagonal movement efficiency
        return base_distance * 1.001
    
    def _reconstruct_path_enhanced(self, came_from, current):
        """Enhanced path reconstruction dengan smoothing"""
        path_grid = [current]
        while current in came_from:
            current = came_from[current]
            path_grid.append(current)
        
        path_grid.reverse()
        
        # Simple path smoothing - remove unnecessary waypoints
        smoothed_path = self._smooth_path(path_grid)
        
        # Convert to ROS Path message
        path_msg = Path()
        path_msg.header = Header()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = self.current_costmap.header.frame_id
        
        for i, grid_pos in enumerate(smoothed_path):
            pose_stamped = PoseStamped()
            pose_stamped.header = path_msg.header
            
            world_pos = self._grid_to_world(grid_pos[0], grid_pos[1])
            pose_stamped.pose.position.x = world_pos[0]
            pose_stamped.pose.position.y = world_pos[1]
            pose_stamped.pose.position.z = 0.0
            
            # Calculate orientation based on direction to next waypoint
            if i < len(smoothed_path) - 1:
                next_pos = self._grid_to_world(smoothed_path[i+1][0], smoothed_path[i+1][1])
                dx = next_pos[0] - world_pos[0]
                dy = next_pos[1] - world_pos[1]
                yaw = math.atan2(dy, dx)
                
                # Convert yaw to quaternion
                quat = tf_transformations.quaternion_from_euler(0, 0, yaw)
                pose_stamped.pose.orientation.x = quat[0]
                pose_stamped.pose.orientation.y = quat[1]
                pose_stamped.pose.orientation.z = quat[2]
                pose_stamped.pose.orientation.w = quat[3]
            else:
                # Last waypoint - keep previous orientation or default
                pose_stamped.pose.orientation.w = 1.0
            
            path_msg.poses.append(pose_stamped)
        
        self.get_logger().info(f'📍 Path reconstructed: {len(path_grid)} -> {len(smoothed_path)} waypoints after smoothing')
        return path_msg
    
    def _smooth_path(self, path_grid):
        """Simple path smoothing to remove unnecessary waypoints"""
        if len(path_grid) <= 2:
            return path_grid
        
        smoothed = [path_grid[0]]  # Always keep start
        
        i = 0
        while i < len(path_grid) - 1:
            # Look ahead untuk find furthest reachable point
            furthest = i + 1
            
            for j in range(i + 2, min(i + 10, len(path_grid))):  # Check up to 10 steps ahead
                if self._is_line_clear(path_grid[i], path_grid[j]):
                    furthest = j
                else:
                    break
            
            # Add furthest reachable point
            if furthest > i + 1:
                smoothed.append(path_grid[furthest])
                i = furthest
            else:
                smoothed.append(path_grid[i + 1])
                i += 1
        
        return smoothed
    
    def _is_line_clear(self, start_grid, end_grid):
        """Check if line between two grid points is clear (Bresenham's line algorithm)"""
        x0, y0 = start_grid
        x1, y1 = end_grid
        
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        
        x, y = x0, y0
        
        x_inc = 1 if x1 > x0 else -1
        y_inc = 1 if y1 > y0 else -1
        
        error = dx - dy
        
        for _ in range(dx + dy):
            # Check if current cell is safe
            if not self._is_cell_safe_enhanced(x, y):
                return False
            
            if x == x1 and y == y1:
                break
            
            if error > 0:
                x += x_inc
                error -= dy
            else:
                y += y_inc
                error += dx
        
        return True
    
    def _apply_recovery_behavior(self):
        """Enhanced recovery behavior dengan better decision making"""
        self.get_logger().warn('🚨 Applying recovery behavior')
        
        if self.recovery_use_original:
            # Use original planned path with warning
            if self.current_planned_path is not None:
                self.path_publisher.publish(self.current_planned_path)
                self.path_published = True
                self.get_logger().info('🔄 Recovery: Using original planned path (WARNING: May contain obstacles)')
            else:
                self._emergency_stop()
        else:
            # Emergency stop
            self._emergency_stop()
    
    def _emergency_stop(self):
        """Emergency stop - publish single waypoint at current position"""
        if self.current_odometry is not None:
            stop_path = Path()
            stop_path.header = Header()
            stop_path.header.stamp = self.get_clock().now().to_msg()
            stop_path.header.frame_id = "map"
            
            pose_stamped = PoseStamped()
            pose_stamped.header = stop_path.header
            pose_stamped.pose = self.current_odometry.pose.pose
            
            stop_path.poses.append(pose_stamped)
            self.path_publisher.publish(stop_path)
            self.path_published = True
            self.get_logger().warn('🛑 Emergency stop: Robot stopped at current position')
        else:
            self.get_logger().error('❌ Cannot perform emergency stop - no odometry data')

def main(args=None):
    rclpy.init(args=args)
    
    node = DynamicPath()
    executor = MultiThreadedExecutor()
    
    try:
        rclpy.spin(node, executor=executor)
    except KeyboardInterrupt:
        node.get_logger().info('🔚 Shutting down Dynamic Path Planner')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
