from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'iiagv'

# Safely get map files
map_files = []
if os.path.exists('maps'):
    map_files = glob('maps/*.yaml') + glob('maps/*.pgm')

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'maps'), map_files),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='muulab',
    maintainer_email='muulab@todo.todo',
    description='TODO: Package description',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
        	'AGV_Robot = iiagv.AGV_Robot:main',
        	#'AGV_Robot1 = iiagv.AGV_Robot1:main',
        	'sensor_data_splitter = iiagv.sensor_data_splitter:main',
        	'ddmr_odometry = iiagv.ddmr_odometry:main',
        	'imu_processor = iiagv.imu_processor:main',
        	'sensor_fusion = iiagv.sensor_fusion:main',
        	'costmap_generator = iiagv.costmap_generator:main',
        	'astar_path_planner = iiagv.astar_path_planner:main',
        	'laser_scan_filter = iiagv.laser_scan_filter:main',
        	'path_following = iiagv.path_following:main',
        	'odom_compen = iiagv.odom_compen:main',
        	'calibration_detector = iiagv.calibration_detector:main',
        	'dynamic_path = iiagv.dynamic_path:main',
        	
        	'lidar_costmap = iiagv.lidar_costmap:main',
        	'trajectory_path_publisher = iiagv.trajectory_path_publisher:main',
        ],
    },
)
