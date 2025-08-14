from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import launch_ros.actions
import os
import yaml
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
import pathlib
import launch.actions
from launch.actions import DeclareLaunchArgument, ExecuteProcess

def generate_launch_description():
    pkg_share = get_package_share_directory('iiagv')
    urdf_file_path = '/home/muulab/Dokumen/ROS2/ros2_ws_agv/src/iiagv/urdf/iiagvv.urdf'

    # Load URDF file content
    with open(urdf_file_path, 'r') as urdf_file:
        robot_description = urdf_file.read()
    
    # Declare arguments
    slam_params_file = LaunchConfiguration('slam_params_file')
    slam_params_arg = DeclareLaunchArgument(
        'slam_params_file',
        default_value=os.path.join(pkg_share, 'config', 'slam_mapping.yaml'),
        description='Full path to the ROS2 parameters file to use for SLAM Toolbox'
    )

    # SLAM Toolbox node
    slam_toolbox_node = Node(
        parameters=[slam_params_file, {'use_sim_time': False}],
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen'
    )
    
    return LaunchDescription([
        slam_params_arg,
        slam_toolbox_node,
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='iiagv',
            executable='AGV_Robot',
            name='AGV_Robot'
        ),
        Node(
            package='iiagv',
            executable='sensor_data_splitter',
            name='sensor_data_splitter'
        ),
        Node(
            package='iiagv',
            executable='ddmr_odometry',
            name='ddmr_odometry'
        ),
        Node(
            package='iiagv',
            executable='imu_processor',
            name='imu_processor'
        ),
        Node(
            package='iiagv',
            executable='sensor_fusion',
            name='sensor_fusion'
        ),   
        Node(
            package='iiagv',
            executable='laser_scan_filter',
            name='laser_scan_filter'
        ),    
    ])
