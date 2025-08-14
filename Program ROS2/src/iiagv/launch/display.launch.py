from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess  # Import ExecuteProcess


def generate_launch_description():
    #urdf_file_path = '/home/muulab/Dokumen/ROS2/ros2_ws_agv/src/iiagv/urdf/iiagvv.urdf'


    # Load URDF file content
    #with open(urdf_file_path, 'r') as urdf_file:
    #    robot_description = urdf_file.read()

    return LaunchDescription([
        #Node(
        #    package='robot_state_publisher',
        #    executable='robot_state_publisher',
        #    name='robot_state_publisher',
        #    output='screen',
        #    parameters=[{'robot_description': robot_description}],
        #),
        ExecuteProcess(
        cmd=['rviz2', '-d', '/home/muulab/Dokumen/ROS2/ros2_ws_agv/src/iiagv/rviz/iiagv2.rviz'],
        output='screen',
    	),
    ])
