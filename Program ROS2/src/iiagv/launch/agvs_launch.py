from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import launch_ros.actions
import os
import yaml
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
import pathlib
import launch.actions
from launch.actions import DeclareLaunchArgument

def generate_launch_description():
    pkg_share = get_package_share_directory('iiagv')
    
    # URDF file path
    urdf_file_path = '/home/muulab/Dokumen/ROS2/ros2_ws_agv/src/iiagv/urdf/iiagvv.urdf'
    
    # Load URDF file content
    with open(urdf_file_path, 'r') as urdf_file:
        robot_description = urdf_file.read()
    
    # Parameters
    use_sim_time = LaunchConfiguration('use_sim_time')
    slam_params_file = LaunchConfiguration('slam_params_file')
    
    declare_use_sim_time_argument = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation/Gazebo clock')
    
    declare_slam_params_file_cmd = DeclareLaunchArgument(
        'slam_params_file',
        default_value=os.path.join(pkg_share, 'config', 'slam_localization.yaml'),
        description='Full path to the ROS2 parameters file to use for the slam_toolbox node')
    
    # Robot State Publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': use_sim_time}],
    )
    
    # SLAM toolbox untuk localization
    slam_toolbox_node = Node(
        parameters=[
          slam_params_file,
          {'use_sim_time': use_sim_time}
        ],
        package='slam_toolbox',
        executable='localization_slam_toolbox_node',
        name='slam_toolbox',
        output='screen'
    )
    
    # Robot nodes
    agv_robot_node = Node(
        package='iiagv',
        executable='AGV_Robot',
        name='AGV_Robot',
        parameters=[{'use_sim_time': use_sim_time}]
    )
    
    sensor_splitter_node = Node(
        package='iiagv',
        executable='sensor_data_splitter',
        name='sensor_data_splitter',
        parameters=[{'use_sim_time': use_sim_time}]
    )
    
    ddmr_odometry_node = Node(
        package='iiagv',
        executable='ddmr_odometry',
        name='ddmr_odometry',
        parameters=[{'use_sim_time': use_sim_time}]
    )
    
    imu_processor_node = Node(
        package='iiagv',
        executable='imu_processor',
        name='imu_processor',
        parameters=[{'use_sim_time': use_sim_time}]
    )
    
    odom_fusion_node = Node(
        package='iiagv',
        executable='sensor_fusion',
        name='sensor_fusion',
        parameters=[{'use_sim_time': use_sim_time}]
    )
    
    costmap_generator_node = Node(
        package='iiagv',
        executable='costmap_generator',
        name='costmap_generator',
        parameters=[{'use_sim_time': use_sim_time}]
    )
    
    path_planning_node = Node(
        package='iiagv',
        executable='astar_path_planner',
        name='astar_path_planner',
        parameters=[{'use_sim_time': use_sim_time}]
    )
    
    scan_filter_node = Node(
        package='iiagv',
        executable='laser_scan_filter',
        name='laser_scan_filter',
        parameters=[{'use_sim_time': use_sim_time}]
    )
    
    dynamic_navigation_node = Node(
        package='iiagv',
        executable='path_following',
        name='path_following',
        parameters=[{'use_sim_time': use_sim_time}]
    )
    
    calibrat_detect_node = Node(
        package='iiagv',
        executable='calibration_detector',
        name='calibration_detector',
        parameters=[{'use_sim_time': use_sim_time}]
    )
    
    odom_compen_node = Node(
        package='iiagv',
        executable='odom_compen',
        name='odom_compen',
        parameters=[{'use_sim_time': use_sim_time}]
    )
    
    trajectory_node = Node(
        package='iiagv',
        executable='trajectory_path_publisher',
        name='trajectory_path_publisher',
        parameters=[{'use_sim_time': use_sim_time}]
    )
    
    return LaunchDescription([
        declare_use_sim_time_argument,
        declare_slam_params_file_cmd,
        
        # Robot description
        robot_state_publisher_node,
        
        # Core robot nodes
        agv_robot_node,
        sensor_splitter_node,
        ddmr_odometry_node,
        imu_processor_node,
        odom_fusion_node,
        costmap_generator_node,
        path_planning_node,
        scan_filter_node,
        dynamic_navigation_node,
        calibrat_detect_node,
        odom_compen_node,
        trajectory_node,
        
        # Navigation nodes
        slam_toolbox_node,
    ])
