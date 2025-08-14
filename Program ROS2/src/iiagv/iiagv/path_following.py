#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import Twist, PoseStamped
import math
from typing import Tuple, Optional
from dataclasses import dataclass
from enum import Enum

class NavigationState(Enum):
    """Navigation state enumeration"""
    IDLE = "IDLE"
    ALIGNING = "ALIGNING" 
    FOLLOWING = "FOLLOWING"
    AT_GOAL = "AT_GOAL"
    FINISHED = "FINISHED"

@dataclass
class ControlState:
    """Unified control state"""
    position: Tuple[float, float] = (0.0, 0.0)
    heading: float = 0.0
    linear_velocity: float = 0.0
    angular_velocity: float = 0.0
    
    # PID control memory
    prev_angular_error: float = 0.0
    integral_angular_error: float = 0.0
    prev_linear_cmd: float = 0.0
    prev_angular_cmd: float = 0.0
    prev_target_heading: Optional[float] = None

class PathFollowing(Node):
    def __init__(self):
        super().__init__('path_following')
        
        # Initialize core parameters - Tuned for DDMR
        self._init_ddmr_parameters()
        
        # Simplified state management
        self.current_pose = None
        self.current_velocity = None
        self.planned_path = None
        self.path_total_length = 0.0
        
        # Unified control state
        self.control_state = ControlState()
        self.last_time = None
        self.dt_history = []  # For smooth time delta
        
        # Goal and finish handling
        self.goal_reached = False
        self.goal_reached_time = None
        self.navigation_finished = False
        self.finish_confirmation_start = None
        
        # Navigation state machine
        self.navigation_state = NavigationState.IDLE
        self.alignment_start_time = None
        
        # Pre-allocated objects for efficiency
        self._stop_cmd = Twist()
        
        # Initialize communication
        self._init_communication()
        
        # Timer with optimized frequency for DDMR
        self.timer = self.create_timer(0.05, self.navigation_callback)  # 20Hz for better DDMR control
        
        self.get_logger().info('DDMR Navigation Node initialized - Optimized for differential drive robots!')
    
    def _init_ddmr_parameters(self):
        """Initialize parameters optimized for DDMR (Differential Drive Mobile Robot)"""
        
        # DDMR Velocity limits - Conservative for stability
        self.declare_parameter('max_linear_velocity', 0.3)      # Reduced for DDMR stability
        self.declare_parameter('max_angular_velocity', 1.2)     # Typical DDMR angular limit
        
        # PID parameters - Tuned specifically for DDMR characteristics
        self.declare_parameter('angular_kp', 1.2)               # Higher P for responsive turning
        self.declare_parameter('angular_ki', 0.05)              # Moderate I to handle steady-state error
        self.declare_parameter('angular_kd', 0.25)              # Higher D for stability
        
        # Path following - Optimized for DDMR wheelbase and dynamics
        self.declare_parameter('lookahead_distance', 0.5)       # Shorter for better tracking
        self.declare_parameter('min_lookahead_distance', 0.1)   # Minimum for tight turns
        
        # Alignment - More precise for DDMR
        self.declare_parameter('alignment_threshold', 0.25)     # Tighter alignment (about 14 degrees)
        self.declare_parameter('alignment_angular_velocity', 0.8) # Conservative alignment speed
        
        # Goal handling - Appropriate for typical DDMR applications
        self.declare_parameter('goal_tolerance', 0.1)           # Tighter tolerance for precision
        self.declare_parameter('goal_stop_time', 0.8)           # Faster confirmation
        self.declare_parameter('finish_confirmation_time', 1.5) # Reasonable confirmation time
        self.declare_parameter('finish_velocity_threshold', 0.02) # Very low threshold for stopped state
        
        # Smoothing - Enhanced for DDMR to prevent wheel slippage
        self.declare_parameter('velocity_smooth_factor', 0.85)  # Higher smoothing for DDMR
        self.declare_parameter('heading_change_limit', 0.3)     # More conservative heading changes
        
        # DDMR-specific parameters
        self.declare_parameter('wheel_separation', 0.253)         # Typical DDMR wheelbase
        self.declare_parameter('max_wheel_acceleration', 2.0)   # Wheel acceleration limit
        self.declare_parameter('min_turning_radius', 0.15)      # Minimum turning radius
        
        # Get parameter values
        self.max_linear_vel = self.get_parameter('max_linear_velocity').value
        self.max_angular_vel = self.get_parameter('max_angular_velocity').value
        
        self.kp = self.get_parameter('angular_kp').value
        self.ki = self.get_parameter('angular_ki').value
        self.kd = self.get_parameter('angular_kd').value
        
        self.lookahead_distance = self.get_parameter('lookahead_distance').value
        self.min_lookahead = self.get_parameter('min_lookahead_distance').value
        
        self.alignment_threshold = self.get_parameter('alignment_threshold').value
        self.alignment_angular_vel = self.get_parameter('alignment_angular_velocity').value
        
        self.goal_tolerance = self.get_parameter('goal_tolerance').value
        self.goal_stop_time = self.get_parameter('goal_stop_time').value
        self.finish_confirmation_time = self.get_parameter('finish_confirmation_time').value
        self.finish_velocity_threshold = self.get_parameter('finish_velocity_threshold').value
        
        self.velocity_smooth_factor = self.get_parameter('velocity_smooth_factor').value
        self.heading_change_limit = self.get_parameter('heading_change_limit').value
        
        # DDMR-specific parameters
        self.wheel_separation = self.get_parameter('wheel_separation').value
        self.max_wheel_accel = self.get_parameter('max_wheel_acceleration').value
        self.min_turning_radius = self.get_parameter('min_turning_radius').value
    
    def _init_communication(self):
        """Initialize ROS communication"""
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        
        # Optimized QoS profiles
        odom_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        path_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # Subscribers
        self.odom_sub = self.create_subscription(
            Odometry, '/odometry/compensation', self.odometry_callback, odom_qos)
        self.path_sub = self.create_subscription(
            Path, '/planned_path', self.path_callback, path_qos)
        
        # Publishers - Only cmd_vel for DDMR
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
    
    def odometry_callback(self, msg: Odometry):
        """Update robot state from odometry"""
        self.current_pose = msg.pose.pose
        self.current_velocity = msg.twist.twist
        
        # Update control state
        self.control_state.position = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        self.control_state.heading = self._quaternion_to_yaw(msg.pose.pose.orientation)
        self.control_state.linear_velocity = math.sqrt(
            msg.twist.twist.linear.x**2 + msg.twist.twist.linear.y**2)
        self.control_state.angular_velocity = msg.twist.twist.angular.z
    
    def path_callback(self, msg: Path):
        """Handle new path"""
        self.planned_path = msg
        if len(msg.poses) > 0:
            self.path_total_length = self._calculate_path_length(msg)
            self._reset_navigation_state()
            self.get_logger().info(f'New path received: {len(msg.poses)} waypoints, {self.path_total_length:.2f}m')
    
    def _calculate_path_length(self, path: Path) -> float:
        """Simple path length calculation"""
        if len(path.poses) < 2:
            return 0.0
        
        total_length = 0.0
        for i in range(len(path.poses) - 1):
            p1 = path.poses[i].pose.position
            p2 = path.poses[i + 1].pose.position
            total_length += math.sqrt((p2.x - p1.x)**2 + (p2.y - p1.y)**2)
        
        return total_length
    
    def _reset_navigation_state(self):
        """Reset navigation state"""
        self.control_state.prev_angular_error = 0.0
        self.control_state.integral_angular_error = 0.0
        self.control_state.prev_linear_cmd = 0.0
        self.control_state.prev_angular_cmd = 0.0
        self.control_state.prev_target_heading = None
        
        self.goal_reached = False
        self.goal_reached_time = None
        self.navigation_finished = False
        self.finish_confirmation_start = None
        
        self.navigation_state = NavigationState.IDLE
        self.alignment_start_time = None
        self.last_time = None
        self.dt_history = []
    
    @staticmethod
    def _quaternion_to_yaw(q) -> float:
        """Convert quaternion to yaw angle"""
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 
                         1 - 2 * (q.y * q.y + q.z * q.z))
    
    @staticmethod 
    def _normalize_angle(angle: float) -> float:
        """Normalize angle to [-pi, pi]"""
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle
    
    def _distance_to_goal(self) -> float:
        """Calculate distance to goal"""
        if self.planned_path is None or len(self.planned_path.poses) == 0:
            return float('inf')
        
        goal_pos = self.planned_path.poses[-1].pose.position
        dx = goal_pos.x - self.control_state.position[0]
        dy = goal_pos.y - self.control_state.position[1]
        return math.sqrt(dx*dx + dy*dy)
    
    def _get_initial_path_direction(self) -> Optional[float]:
        """Get initial path direction for alignment"""
        if self.planned_path is None or len(self.planned_path.poses) < 2:
            return None
        
        # Use first segment or goal direction - more robust
        if len(self.planned_path.poses) >= 2:
            p1 = self.planned_path.poses[0].pose.position
            p2 = self.planned_path.poses[1].pose.position
            return math.atan2(p2.y - p1.y, p2.x - p1.x)
        
        # Fallback to goal direction
        goal_pos = self.planned_path.poses[-1].pose.position
        return math.atan2(goal_pos.y - self.control_state.position[1], 
                         goal_pos.x - self.control_state.position[0])
    
    def _is_aligned_with_path(self) -> bool:
        """Check if robot is aligned with initial path direction"""
        initial_direction = self._get_initial_path_direction()
        if initial_direction is None:
            return True
        
        heading_error = abs(self._normalize_angle(initial_direction - self.control_state.heading))
        return heading_error <= self.alignment_threshold
    
    def _find_lookahead_point_robust(self) -> Optional[Tuple[float, float]]:
        """ROBUST lookahead point calculation optimized for DDMR"""
        if self.planned_path is None or len(self.planned_path.poses) < 2:
            return None
        
        robot_x, robot_y = self.control_state.position
        distance_to_goal = self._distance_to_goal()
        
        # DDMR-optimized lookahead distances
        lookahead_attempts = [
            self.lookahead_distance,
            self.lookahead_distance * 0.75,
            self.min_lookahead,
            self.min_lookahead * 0.7,
        ]
        
        for attempt_distance in lookahead_attempts:
            # Adaptive lookahead based on distance to goal and DDMR characteristics
            if distance_to_goal < 1.0:  # Shorter distance for DDMR
                adaptive_lookahead = max(self.min_lookahead * 0.6, attempt_distance * 0.5)
            else:
                adaptive_lookahead = attempt_distance
            
            # Find closest point on path
            min_dist_sq = float('inf')
            closest_idx = 0
            
            for i, pose_stamped in enumerate(self.planned_path.poses):
                pos = pose_stamped.pose.position
                dist_sq = (pos.x - robot_x)**2 + (pos.y - robot_y)**2
                if dist_sq < min_dist_sq:
                    min_dist_sq = dist_sq
                    closest_idx = i
            
            # Search for lookahead point from closest index
            cumulative_dist = 0.0
            for i in range(closest_idx, len(self.planned_path.poses) - 1):
                p1 = self.planned_path.poses[i].pose.position
                p2 = self.planned_path.poses[i + 1].pose.position
                
                segment_length = math.sqrt((p2.x - p1.x)**2 + (p2.y - p1.y)**2)
                
                if cumulative_dist + segment_length >= adaptive_lookahead:
                    # Interpolate along segment
                    remaining_dist = adaptive_lookahead - cumulative_dist
                    ratio = remaining_dist / segment_length if segment_length > 0 else 0
                    
                    lookahead_x = p1.x + ratio * (p2.x - p1.x)
                    lookahead_y = p1.y + ratio * (p2.y - p1.y)
                    return (lookahead_x, lookahead_y)
                
                cumulative_dist += segment_length
        
        # FINAL FALLBACK: Use next waypoint or goal directly
        if closest_idx + 1 < len(self.planned_path.poses):
            next_waypoint = self.planned_path.poses[closest_idx + 1].pose.position
            return (next_waypoint.x, next_waypoint.y)
        
        # ULTIMATE FALLBACK: Use goal position
        goal_pos = self.planned_path.poses[-1].pose.position
        return (goal_pos.x, goal_pos.y)
    
    def _get_target_heading_robust(self) -> Optional[float]:
        """ROBUST target heading with DDMR-optimized smoothing"""
        lookahead_point = self._find_lookahead_point_robust()
        
        if lookahead_point is None:
            self.get_logger().warn("Lookahead point is None - using goal direction")
            if self.planned_path and len(self.planned_path.poses) > 0:
                goal_pos = self.planned_path.poses[-1].pose.position
                robot_x, robot_y = self.control_state.position
                return math.atan2(goal_pos.y - robot_y, goal_pos.x - robot_x)
            return None
        
        robot_x, robot_y = self.control_state.position
        dx = lookahead_point[0] - robot_x
        dy = lookahead_point[1] - robot_y
        target_heading = math.atan2(dy, dx)
        
        # DDMR-optimized heading change smoothing
        if self.control_state.prev_target_heading is not None:
            heading_change = self._normalize_angle(target_heading - self.control_state.prev_target_heading)
            
            # More conservative heading limits for DDMR stability
            distance_to_goal = self._distance_to_goal()
            if distance_to_goal > 1.5:
                effective_limit = self.heading_change_limit * 1.1
            elif distance_to_goal < 0.4:
                effective_limit = self.heading_change_limit * 0.5  # Very conservative near goal
            else:
                effective_limit = self.heading_change_limit
            
            if abs(heading_change) > effective_limit:
                target_heading = self.control_state.prev_target_heading + \
                               math.copysign(effective_limit, heading_change)
        
        self.control_state.prev_target_heading = target_heading
        return target_heading
    
    def _get_smooth_dt(self, current_time: float) -> float:
        """Get smoothed time delta optimized for DDMR control frequency"""
        if self.last_time is None:
            return 0.05  # 20Hz default
        
        dt_raw = current_time - self.last_time
        dt_raw = max(dt_raw, 0.01)   # Minimum 10ms for DDMR
        dt_raw = min(dt_raw, 0.15)   # Maximum 150ms
        
        # Maintain history for smoothing
        self.dt_history.append(dt_raw)
        if len(self.dt_history) > 4:  # Shorter history for faster response
            self.dt_history.pop(0)
        
        # Use exponential moving average
        if len(self.dt_history) == 1:
            return dt_raw
        
        weights = [0.3, 0.4, 0.6, 0.8][:len(self.dt_history)]
        weighted_sum = sum(dt * w for dt, w in zip(self.dt_history, weights))
        return weighted_sum / sum(weights)
    
    def _calculate_ddmr_control(self, target_heading: float, dt: float) -> Tuple[float, float]:
        """Calculate DDMR-optimized PID control"""
        heading_error = self._normalize_angle(target_heading - self.control_state.heading)
        
        # PID calculation optimized for DDMR
        proportional = self.kp * heading_error
        
        # Integral with enhanced windup protection for DDMR
        self.control_state.integral_angular_error += heading_error * dt
        max_integral = 0.3 / (self.ki + 1e-6)  # Reduced for DDMR stability
        self.control_state.integral_angular_error = max(-max_integral, 
                                                      min(max_integral, self.control_state.integral_angular_error))
        integral = self.ki * self.control_state.integral_angular_error
        
        # Derivative with smoothing
        derivative = self.kd * (heading_error - self.control_state.prev_angular_error) / dt
        self.control_state.prev_angular_error = heading_error
        
        # Angular velocity with DDMR limits
        angular_vel = proportional + integral + derivative
        angular_vel = max(-self.max_angular_vel, min(self.max_angular_vel, angular_vel))
        
        # DDMR-optimized linear velocity calculation
        distance_to_goal = self._distance_to_goal()
        
        # Turn factor - more aggressive for DDMR characteristics
        turn_factor = max(0.3, 1.0 - 0.6 * abs(heading_error) / math.pi)
        
        # Distance factor - optimized for DDMR applications
        if distance_to_goal < 1.0:  # Shorter deceleration distance
            distance_factor = max(0.2, 0.25 + 0.75 * (distance_to_goal / 1.0) ** 0.5)
        else:
            distance_factor = 1.0
        
        # DDMR turning radius constraint
        if abs(angular_vel) > 0.1:  # When turning
            max_linear_for_turn = min(self.max_linear_vel, 
                                    self.min_turning_radius * abs(angular_vel))
            base_linear_vel = min(self.max_linear_vel * turn_factor * distance_factor,
                                max_linear_for_turn)
        else:
            base_linear_vel = self.max_linear_vel * turn_factor * distance_factor
        
        # Enhanced velocity smoothing for DDMR
        smooth_factor = self.velocity_smooth_factor
        linear_vel = smooth_factor * self.control_state.prev_linear_cmd + (1 - smooth_factor) * base_linear_vel
        angular_vel = smooth_factor * self.control_state.prev_angular_cmd + (1 - smooth_factor) * angular_vel
        
        # Ensure minimum forward motion when following path (DDMR-specific)
        if distance_to_goal > self.goal_tolerance and linear_vel < 0.03:
            linear_vel = 0.03  # Minimum forward speed for DDMR
        
        # DDMR wheel velocity limits check
        left_wheel_vel = (linear_vel - angular_vel * self.wheel_separation / 2.0)
        right_wheel_vel = (linear_vel + angular_vel * self.wheel_separation / 2.0)
        
        max_wheel_vel = max(abs(left_wheel_vel), abs(right_wheel_vel))
        if max_wheel_vel > self.max_linear_vel:
            scale_factor = self.max_linear_vel / max_wheel_vel
            linear_vel *= scale_factor
            angular_vel *= scale_factor
        
        # Update previous commands
        self.control_state.prev_linear_cmd = linear_vel
        self.control_state.prev_angular_cmd = angular_vel
        
        return linear_vel, angular_vel
    
    def _check_navigation_finished(self) -> bool:
        """Check if navigation is finished - DDMR optimized"""
        if not self.goal_reached:
            return False
        
        # Check if DDMR is stationary
        if self.control_state.linear_velocity > self.finish_velocity_threshold:
            self.finish_confirmation_start = None
            return False
        
        current_time = self.get_clock().now()
        
        # Start confirmation timer
        if self.finish_confirmation_start is None:
            self.finish_confirmation_start = current_time
            return False
        
        # Check confirmation time
        time_elapsed = (current_time - self.finish_confirmation_start).nanoseconds / 1e9
        if time_elapsed < self.finish_confirmation_time:
            return False
        
        # Check if still at goal
        if self._distance_to_goal() > self.goal_tolerance:
            self.finish_confirmation_start = None
            return False
        
        return True
    
    def navigation_callback(self):
        """Main DDMR navigation control loop - Smooth and optimized"""
        # Early exit conditions
        if (self.current_pose is None or self.planned_path is None or 
            len(self.planned_path.poses) == 0):
            self.cmd_vel_pub.publish(self._stop_cmd)
            self.navigation_state = NavigationState.IDLE
            return
        
        current_time = self.get_clock().now().nanoseconds / 1e9
        
        # Check if navigation finished
        if self._check_navigation_finished():
            if not self.navigation_finished:
                self.navigation_finished = True
                self.navigation_state = NavigationState.FINISHED
                self.get_logger().info("🎯 DDMR Navigation completed successfully!")
            
            self.cmd_vel_pub.publish(self._stop_cmd)
            return
        
        # Check if at goal
        distance_to_goal = self._distance_to_goal()
        if distance_to_goal <= self.goal_tolerance:
            if not self.goal_reached:
                self.goal_reached = True
                self.goal_reached_time = self.get_clock().now()
                self.navigation_state = NavigationState.AT_GOAL
                self.get_logger().info(f'DDMR reached goal at {distance_to_goal:.3f}m')
            
            self.cmd_vel_pub.publish(self._stop_cmd)
            return
        
        # State machine
        if self.navigation_state == NavigationState.IDLE:
            if self._is_aligned_with_path():
                self.navigation_state = NavigationState.FOLLOWING
                self.get_logger().info("🚀 DDMR started path following")
            else:
                self.navigation_state = NavigationState.ALIGNING
                self.alignment_start_time = self.get_clock().now()
        
        elif self.navigation_state == NavigationState.ALIGNING:
            # Check alignment timeout
            if self.alignment_start_time:
                duration = (self.get_clock().now() - self.alignment_start_time).nanoseconds / 1e9
                if duration > 6.0:  # Shorter timeout for DDMR
                    self.navigation_state = NavigationState.FOLLOWING
                    self.get_logger().info("⏰ DDMR alignment timeout - starting path following")
            
            if self._is_aligned_with_path():
                self.navigation_state = NavigationState.FOLLOWING
                self.get_logger().info("✅ DDMR aligned - starting path following")
            else:
                # Perform alignment
                initial_direction = self._get_initial_path_direction()
                if initial_direction is not None:
                    heading_error = self._normalize_angle(initial_direction - self.control_state.heading)
                    angular_vel = math.copysign(self.alignment_angular_vel, heading_error)
                    angular_vel = max(-self.max_angular_vel, min(self.max_angular_vel, angular_vel))
                    
                    cmd = Twist()
                    cmd.angular.z = angular_vel
                    self.cmd_vel_pub.publish(cmd)
                return
        
        # DDMR Path following - ROBUST VERSION
        if self.navigation_state == NavigationState.FOLLOWING:
            # Get target heading with robust fallbacks
            target_heading = self._get_target_heading_robust()
            
            if target_heading is None:
                self.get_logger().error("❌ Critical: No target heading available!")
                self.cmd_vel_pub.publish(self._stop_cmd)
                return
            
            # Calculate smooth time delta
            dt = self._get_smooth_dt(current_time)
            self.last_time = current_time
            
            # Calculate DDMR-optimized control commands
            linear_vel, angular_vel = self._calculate_ddmr_control(target_heading, dt)
            
            # Publish commands - DDMR continues moving smoothly
            cmd = Twist()
            cmd.linear.x = linear_vel
            cmd.angular.z = angular_vel
            self.cmd_vel_pub.publish(cmd)
            
            # Debug logging for DDMR monitoring
            if distance_to_goal < 0.4:
                self.get_logger().debug(f"DDMR near goal: dist={distance_to_goal:.3f}m, "
                                      f"vel=({linear_vel:.3f}, {angular_vel:.3f})")

def main(args=None):
    rclpy.init(args=args)
    
    try:
        node = PathFollowing()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if 'node' in locals():
            # Stop DDMR on shutdown
            node.cmd_vel_pub.publish(node._stop_cmd)
            node.get_logger().info('DDMR Navigation Node shutting down')
            node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
