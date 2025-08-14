#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
import numpy as np
import heapq
import threading
import time
from collections import deque
import math
from numba import jit, types
from numba.typed import Dict
import cProfile
import pstats

# ROS2 messages
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped, Point, Quaternion
from tf2_ros import Buffer, TransformListener
import tf2_geometry_msgs
from tf_transformations import euler_from_quaternion, quaternion_from_euler

# Numba optimized functions (unchanged)
@jit(nopython=True, cache=True)
def fast_heuristic(ax, ay, bx, by):
    """Numba optimized heuristic function"""
    dx = ax - bx
    dy = ay - by
    return math.sqrt(dx*dx + dy*dy)

@jit(nopython=True, cache=True)
def is_valid_cell_fast(costmap_data, x, y, width, height, allow_obstacle=False):
    """Numba optimized cell validation"""
    if x < 0 or x >= width or y < 0 or y >= height:
        return False
    
    cost = costmap_data[y * width + x]
    
    if allow_obstacle:
        return cost >= 0
    
    return cost >= 0 and cost < 80

@jit(nopython=True, cache=True)
def bresenham_line_check(costmap_data, x0, y0, x1, y1, width, height):
    """Numba optimized line of sight check using Bresenham's algorithm"""
    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    
    if dx == 0 and dy == 0:
        return True
    
    if max(dx, dy) > 20:
        return False
    
    x = x0
    y = y0
    
    x_inc = 1 if x1 > x0 else -1
    y_inc = 1 if y1 > y0 else -1
    
    error = dx - dy
    
    while x != x1 or y != y1:
        if not is_valid_cell_fast(costmap_data, x, y, width, height, False):
            return False
        
        error2 = error * 2
        if error2 > -dy:
            error -= dy
            x += x_inc
        if error2 < dx:
            error += dx
            y += y_inc
    
    return True

@jit(nopython=True, cache=True)
def calculate_waypoint_distances(path_points):
    """Numba optimized distance calculation"""
    distances = np.zeros(len(path_points) - 1)
    for i in range(len(path_points) - 1):
        dx = path_points[i+1][0] - path_points[i][0]
        dy = path_points[i+1][1] - path_points[i][1]
        distances[i] = math.sqrt(dx*dx + dy*dy)
    return distances

class AStarPathPlanner(Node):
    def __init__(self):
        super().__init__('astar_path_planner')
        
        # QoS profiles untuk efisiensi
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # TF setup
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # Subscribers
        self.costmap_sub = self.create_subscription(
            OccupancyGrid,
            '/global_costmap',
            self.costmap_callback,
            qos_profile
        )
        
        self.goal_sub = self.create_subscription(
            PoseStamped,
            '/goal_pose',
            self.goal_callback,
            qos_profile
        )
        
        # Publisher
        self.path_pub = self.create_publisher(Path, '/planned_path', 10)
        
        # Variables
        self.costmap = None
        self.costmap_data_flat = None
        self.current_goal = None
        self.map_frame = 'map'
        self.robot_frame = 'base_footprint'
        
        # Path planning parameters (optimized)
        self.inflation_radius = 3
        self.max_planning_time = 30.0
        self.max_nodes = 6000
        
        # Waypoint density parameters
        self.waypoint_spacing = 0.1
        self.min_waypoint_spacing = 0.05
        self.max_waypoint_spacing = 0.3
        self.enable_waypoint_densification = True
        
        # Enhanced caching
        self.last_robot_position = None
        self.path_cache = {}
        self.costmap_hash = None
        self.geometry_cache = {}
        
        # FIX 1: Proper threading with atomic flag and lock
        self.planning_lock = threading.RLock()
        self.planning_active = threading.Event()  # Atomic flag
        self.planning_count = 0
        self.last_successful_path = None
        
        # Pre-computed directions with costs
        self.directions = np.array([
            (0, 1, 1.0), (0, -1, 1.0), (1, 0, 1.0), (-1, 0, 1.0),
            (1, 1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (-1, -1, 1.414)
        ])
        
        # Distance thresholds
        self.replan_threshold = 0.8
        self.goal_tolerance = 0.1
        
        # Adaptive timer
        self.planning_timer = self.create_timer(0.4, self.timer_callback)
        self.last_planning_time = 0
        
        # Performance monitoring
        self.enable_profiling = False
        self.planning_times = deque(maxlen=100)
        
        # Parameters
        self.declare_parameter('waypoint_spacing', self.waypoint_spacing)
        self.declare_parameter('enable_densification', self.enable_waypoint_densification)
        self.declare_parameter('enable_profiling', self.enable_profiling)
        
        # FIX 2: Remove problematic object pooling
        # self.pose_pool = []  # Removed to prevent data corruption
        
        self.get_logger().info("Fixed A* Path Planner initialized")
    
    def update_parameters(self):
        """Update parameters from ROS2 parameter server"""
        self.waypoint_spacing = self.get_parameter('waypoint_spacing').value
        self.enable_waypoint_densification = self.get_parameter('enable_densification').value
        self.enable_profiling = self.get_parameter('enable_profiling').value
    
    def timer_callback(self):
        """Fixed timer callback with proper threading"""
        current_time = time.time()
        self.update_parameters()
        
        time_since_last = current_time - self.last_planning_time
        if time_since_last < 0.2:
            return
            
        if (self.current_goal is not None and 
            self.costmap is not None and 
            not self.planning_active.is_set()):  # FIX: Use atomic flag
            
            robot_pose = self.get_robot_pose()
            if robot_pose and self.should_replan(robot_pose):
                self.trigger_planning()
    
    def should_replan(self, robot_pose):
        """Optimized replanning check"""
        if self.last_robot_position is None:
            return True
        
        dx = robot_pose.pose.position.x - self.last_robot_position[0]
        dy = robot_pose.pose.position.y - self.last_robot_position[1]
        distance_sq = dx*dx + dy*dy
        
        return distance_sq > (self.replan_threshold * self.replan_threshold)
    
    def trigger_planning(self):
        """FIX 3: Proper thread management"""
        if self.planning_active.is_set():
            return  # Already planning
        
        def planning_worker():
            try:
                if self.enable_profiling:
                    profiler = cProfile.Profile()
                    profiler.enable()
                    self.plan_path()
                    profiler.disable()
                else:
                    self.plan_path()
            except Exception as e:
                self.get_logger().error(f"Planning thread error: {e}")
            finally:
                self.planning_active.clear()  # Always clear flag
        
        if not self.planning_active.is_set():
            self.planning_active.set()
            thread = threading.Thread(target=planning_worker, daemon=True)
            thread.start()
    
    def costmap_callback(self, msg):
        """Optimized costmap callback"""
        msg_hash = hash((msg.header.stamp.sec, len(msg.data), 
                        msg.info.width, msg.info.height))
        if msg_hash == self.costmap_hash:
            return
            
        self.costmap = msg
        self.costmap_hash = msg_hash
        
        if len(msg.data) > 0:
            self.costmap_data_flat = np.array(msg.data, dtype=np.int8)
        else:
            self.costmap_data_flat = None
        
        self.path_cache.clear()
        self.geometry_cache.clear()
    
    def goal_callback(self, msg):
        """Optimized goal callback"""
        with self.planning_lock:
            if self.current_goal is not None:
                dx = msg.pose.position.x - self.current_goal.pose.position.x
                dy = msg.pose.position.y - self.current_goal.pose.position.y
                if (dx*dx + dy*dy) < (self.goal_tolerance * self.goal_tolerance):
                    return
            
            self.current_goal = msg
            self.path_cache.clear()
        
        self.get_logger().info(f"New goal: [{msg.pose.position.x:.2f}, {msg.pose.position.y:.2f}]")
        
        if self.costmap is not None:
            self.trigger_planning()
    
    def get_robot_pose(self):
        """Fixed robot pose retrieval without pooling"""
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.robot_frame,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.05)
            )
            
            # FIX: Create new pose object instead of pooling
            pose = PoseStamped()
            pose.header.frame_id = self.map_frame
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x = transform.transform.translation.x
            pose.pose.position.y = transform.transform.translation.y
            pose.pose.position.z = transform.transform.translation.z
            pose.pose.orientation = transform.transform.rotation
            
            self.last_robot_position = (pose.pose.position.x, pose.pose.position.y)
            return pose
            
        except Exception as e:
            self.get_logger().debug(f"TF lookup failed: {e}")
            return None
    
    def world_to_grid(self, x, y):
        """Cached world to grid conversion"""
        if self.costmap is None:
            return None, None
        
        cache_key = (round(x, 3), round(y, 3))
        if cache_key in self.geometry_cache:
            return self.geometry_cache[cache_key]
        
        info = self.costmap.info
        grid_x = int((x - info.origin.position.x) / info.resolution)
        grid_y = int((y - info.origin.position.y) / info.resolution)
        
        result = (grid_x, grid_y)
        
        if len(self.geometry_cache) < 1000:
            self.geometry_cache[cache_key] = result
        
        return result
    
    def grid_to_world(self, grid_x, grid_y):
        """Optimized grid to world conversion"""
        if self.costmap is None:
            return None, None
        
        info = self.costmap.info
        x = grid_x * info.resolution + info.origin.position.x
        y = grid_y * info.resolution + info.origin.position.y
        
        return x, y
    
    def is_valid_cell(self, x, y, allow_start_in_obstacle=False):
        """Optimized cell validation using numba"""
        if self.costmap_data_flat is None or self.costmap is None:
            return False
        
        return is_valid_cell_fast(
            self.costmap_data_flat, x, y,
            self.costmap.info.width, self.costmap.info.height,
            allow_start_in_obstacle
        )
    
    def find_nearest_free_cell(self, start_x, start_y, max_search_radius=6):
        """Optimized nearest free cell search"""
        if self.is_valid_cell(start_x, start_y):
            return start_x, start_y
        
        queue = deque([(start_x, start_y, 0)])
        visited = {(start_x, start_y)}
        
        while queue:
            x, y, dist = queue.popleft()
            
            if dist > max_search_radius:
                break
            
            if self.is_valid_cell(x, y):
                if dist > 0:
                    return x, y
            
            for dx, dy, _ in self.directions[:4]:
                nx, ny = x + dx, y + dy
                if (nx, ny) not in visited:
                    visited.add((nx, ny))
                    queue.append((nx, ny, dist + 1))
        
        return start_x, start_y
    
    def get_neighbors_fast(self, x, y, is_start_node=False):
        """Optimized neighbor generation"""
        neighbors = []
        
        for dx, dy, cost in self.directions:
            nx, ny = x + int(dx), y + int(dy)
            
            if self.is_valid_cell(nx, ny, allow_start_in_obstacle=is_start_node):
                neighbors.append(((nx, ny), cost))
        
        return neighbors
    
    def astar_search_optimized(self, start, goal):
        """Highly optimized A* implementation"""
        if start == goal:
            return [start]
        
        cache_key = (start, goal, self.costmap_hash)
        if cache_key in self.path_cache:
            return self.path_cache[cache_key]
        
        if not self.is_valid_cell(goal[0], goal[1]):
            return None
        
        open_set = [(0, 0, start)]
        open_dict = {start: 0}
        closed_set = set()
        came_from = {}
        g_score = {start: 0}
        
        nodes_explored = 0
        start_time = time.time()
        goal_x, goal_y = goal
        
        while open_set and nodes_explored < self.max_nodes:
            if time.time() - start_time > self.max_planning_time:
                break
            
            current_f, current_g, current = heapq.heappop(open_set)
            
            if current in open_dict and open_dict[current] > current_f:
                continue
            open_dict.pop(current, None)
            
            if current == goal:
                path = []
                while current in came_from:
                    path.append(current)
                    current = came_from[current]
                path.append(start)
                path.reverse()
                
                if len(self.path_cache) < 100:
                    self.path_cache[cache_key] = path
                
                return path
            
            closed_set.add(current)
            nodes_explored += 1
            
            current_x, current_y = current
            is_start_node = (current == start)
            
            for (nx, ny), move_cost in self.get_neighbors_fast(current_x, current_y, is_start_node):
                neighbor = (nx, ny)
                
                if neighbor in closed_set:
                    continue
                
                tentative_g = current_g + move_cost
                
                if not self.is_valid_cell(current_x, current_y):
                    tentative_g += 2
                
                if neighbor not in g_score or tentative_g < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    
                    h_score = fast_heuristic(nx, ny, goal_x, goal_y)
                    f_score = tentative_g + h_score
                    
                    if neighbor not in open_dict or f_score < open_dict[neighbor]:
                        heapq.heappush(open_set, (f_score, tentative_g, neighbor))
                        open_dict[neighbor] = f_score
        
        return None
    
    def smooth_path_optimized(self, path):
        """FIX 4: Less aggressive path smoothing to preserve waypoints"""
        if len(path) <= 2:
            return path
        
        smoothed = [path[0]]
        i = 1
        
        while i < len(path) - 1:
            current = smoothed[-1]
            furthest = i
            
            # FIX: Reduced lookahead and ensure key waypoints preserved
            max_lookahead = min(i + 5, len(path))  # Reduced from 8 to 5
            
            for j in range(i + 1, max_lookahead):
                if self.line_of_sight_fast(current, path[j]):
                    furthest = j
                else:
                    break
            
            # FIX: Don't skip too many waypoints at once
            if furthest - i > 3:
                furthest = i + 3
            
            smoothed.append(path[furthest])
            i = furthest if furthest > i else i + 1
        
        if smoothed[-1] != path[-1]:
            smoothed.append(path[-1])
        
        return smoothed
    
    def line_of_sight_fast(self, p1, p2):
        """Fast line of sight check using numba"""
        if self.costmap_data_flat is None:
            return False
        
        return bresenham_line_check(
            self.costmap_data_flat,
            p1[0], p1[1], p2[0], p2[1],
            self.costmap.info.width, self.costmap.info.height
        )
    
    def densify_waypoints_vectorized(self, path_world):
        """FIX 5: Fixed waypoint densification to preserve all important points"""
        if not self.enable_waypoint_densification or len(path_world) <= 1:
            return path_world
        
        path_array = np.array(path_world)
        diffs = np.diff(path_array, axis=0)
        distances = np.linalg.norm(diffs, axis=1)
        
        needs_densification = distances > self.max_waypoint_spacing
        
        if not np.any(needs_densification):
            return path_world
        
        densified_points = [path_world[0]]
        
        for i in range(len(path_world) - 1):
            current_point = path_array[i]
            next_point = path_array[i + 1]
            distance = distances[i]
            
            if needs_densification[i]:
                num_intermediate = min(int(distance / self.waypoint_spacing), 12)  # Reduced from 15
                
                if num_intermediate > 0:
                    ratios = np.linspace(0, 1, num_intermediate + 2)[1:-1]
                    intermediate_points = current_point + ratios[:, np.newaxis] * (next_point - current_point)
                    
                    # FIX: More conservative minimum spacing check
                    for j, point in enumerate(intermediate_points):
                        if len(densified_points) > 0:
                            last_point = np.array(densified_points[-1])
                            dist_to_last = np.linalg.norm(point - last_point)
                            # FIX: Use smaller minimum spacing and ensure we don't skip critical points
                            if dist_to_last >= self.min_waypoint_spacing * 0.8:
                                densified_points.append(tuple(point))
                            elif j == len(intermediate_points) - 1:  # Always add the last intermediate point
                                densified_points.append(tuple(point))
                        else:
                            densified_points.append(tuple(point))
            
            # Always add the next waypoint
            densified_points.append(path_world[i + 1])
        
        return densified_points
    
    def plan_path(self):
        """Optimized main planning function"""
        if self.current_goal is None or self.costmap is None:
            return
        
        try:
            start_time = time.time()
            self.last_planning_time = start_time
            
            robot_pose = self.get_robot_pose()
            if robot_pose is None:
                return
            
            local_goal = self.current_goal
            
            start_grid = self.world_to_grid(
                robot_pose.pose.position.x,
                robot_pose.pose.position.y
            )
            
            goal_grid = self.world_to_grid(
                local_goal.pose.position.x,
                local_goal.pose.position.y
            )
            
            if None in [start_grid[0], start_grid[1], goal_grid[0], goal_grid[1]]:
                return
            
            dx = start_grid[0] - goal_grid[0]
            dy = start_grid[1] - goal_grid[1]
            distance_sq = dx*dx + dy*dy
            
            if distance_sq < 4:
                self.publish_single_point_path(local_goal)
                return
            
            path_grid = self.astar_search_optimized(start_grid, goal_grid)
            
            if path_grid is None:
                if self.last_successful_path:
                    self.publish_path_from_world_coords(
                        self.last_successful_path, 
                        local_goal.header.frame_id
                    )
                else:
                    self.publish_empty_path()
                return
            
            # FIX: Apply fixes in sequence
            path_grid = self.smooth_path_optimized(path_grid)
            
            path_world = []
            for grid_point in path_grid:
                world_coords = self.grid_to_world(grid_point[0], grid_point[1])
                if world_coords[0] is not None and world_coords[1] is not None:
                    path_world.append(world_coords)
            
            if len(path_world) > 1:
                path_world = self.densify_waypoints_vectorized(path_world)
            
            self.last_successful_path = path_world
            self.publish_path_optimized(path_world, local_goal.header.frame_id)
            
            planning_time = time.time() - start_time
            self.planning_times.append(planning_time)
            
            if len(self.planning_times) % 20 == 0:
                avg_time = sum(self.planning_times) / len(self.planning_times)
                self.get_logger().info(f"Avg planning time: {avg_time:.3f}s")
            
        except Exception as e:
            self.get_logger().error(f"Planning error: {e}")
    
    def publish_path_optimized(self, path_world, frame_id):
        """FIX 6: Fixed path publishing without object pooling"""
        if not path_world:
            return
        
        path_msg = Path()
        path_msg.header.frame_id = frame_id
        path_msg.header.stamp = self.get_clock().now().to_msg()
        
        path_msg.poses = []
        
        for i, (world_x, world_y) in enumerate(path_world):
            # FIX: Always create new pose objects
            pose_stamped = PoseStamped()
            pose_stamped.header.frame_id = frame_id
            pose_stamped.header.stamp = path_msg.header.stamp
            
            pose_stamped.pose.position.x = world_x
            pose_stamped.pose.position.y = world_y
            pose_stamped.pose.position.z = 0.0
            
            if i < len(path_world) - 1:
                next_x, next_y = path_world[i + 1]
                dx = next_x - world_x
                dy = next_y - world_y
                
                if dx*dx + dy*dy > 1e-12:
                    yaw = math.atan2(dy, dx)
                    half_yaw = yaw * 0.5
                    pose_stamped.pose.orientation.x = 0.0
                    pose_stamped.pose.orientation.y = 0.0
                    pose_stamped.pose.orientation.z = math.sin(half_yaw)
                    pose_stamped.pose.orientation.w = math.cos(half_yaw)
                else:
                    pose_stamped.pose.orientation.w = 1.0
            else:
                if self.current_goal:
                    pose_stamped.pose.orientation = self.current_goal.pose.orientation
                else:
                    pose_stamped.pose.orientation.w = 1.0
            
            path_msg.poses.append(pose_stamped)
        
        self.path_pub.publish(path_msg)
    
    def publish_empty_path(self):
        """Optimized empty path publishing"""
        path_msg = Path()
        path_msg.header.frame_id = self.map_frame
        path_msg.header.stamp = self.get_clock().now().to_msg()
        self.path_pub.publish(path_msg)
    
    def publish_single_point_path(self, goal):
        """Fixed single point path publishing"""
        path_msg = Path()
        path_msg.header.frame_id = goal.header.frame_id
        path_msg.header.stamp = self.get_clock().now().to_msg()
        
        # FIX: Create new pose instead of pooling
        pose_stamped = PoseStamped()
        pose_stamped.header = goal.header
        pose_stamped.pose = goal.pose
        path_msg.poses = [pose_stamped]
        
        self.path_pub.publish(path_msg)

    def publish_path_from_world_coords(self, path_world, frame_id):
        """Helper method for publishing cached path"""
        self.publish_path_optimized(path_world, frame_id)


def main(args=None):
    rclpy.init(args=args)
    
    try:
        planner = AStarPathPlanner()
        
        executor = rclpy.executors.MultiThreadedExecutor(num_threads=3)
        executor.add_node(planner)
        
        planner.get_logger().info("Fixed A* Path Planner ready!")
        planner.get_logger().info(f"Waypoint spacing: {planner.waypoint_spacing:.2f}m")
        
        executor.spin()
        
    except KeyboardInterrupt:
        pass
    except Exception as e:
        if 'planner' in locals():
            planner.get_logger().error(f"Main error: {e}")
    finally:
        if 'planner' in locals():
            try:
                planner.destroy_node()
            except:
                pass
        try:
            rclpy.shutdown()
        except:
            pass


if __name__ == '__main__':
    main()
