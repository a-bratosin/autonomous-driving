import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Control in cascada, totul local pe Jetson.

        [Jetson]  lidar --> (optional) slam/rf2o
                  mpc_node --/cmd_vel--> esp32_bridge --USB serial-->
        [ESP32]   cinematica inversa deja facuta pe Jetson
                  PID de viteza x4 --> drivere motoare
                  Pinpoint (I2C) --> pose + twist --> inapoi pe serial

    Jetson-ul nu mai atinge GPIO sau I2C deloc. Containerul nu mai are nevoie
    de --privileged, nici de jetson-io, nici de Jetson.GPIO.
    """

    config = os.path.join(
        get_package_share_directory('robot_bringup'), 'config', 'robot.yaml'
    )

    use_lidar = LaunchConfiguration('use_lidar')
    lidar_port = LaunchConfiguration('lidar_port')

    sllidar_launch = os.path.join(
        get_package_share_directory('sllidar_ros2'),
        'launch', 'sllidar_a1_launch.py',
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_lidar', default_value='false'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/rplidar'),

        Node(
            package='robot_core',
            executable='esp32_bridge',
            name='esp32_bridge',
            output='screen',
            parameters=[config],
        ),

        Node(
            package='mpc_controller',
            executable='mpc_node',
            name='mpc_node',
            output='screen',
            parameters=[config],
        ),

        # Lidarul e implicit oprit. Pinpoint-ul da deja pose fuzionata la rata
        # mare; rf2o e tot odometrie (scan-matching), deci si el driftaza -
        # nu e o referinta absoluta. Porneste-l cand treci la SLAM sau
        # localizare pe harta, nu inainte.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(sllidar_launch),
            launch_arguments={'serial_port': lidar_port}.items(),
            condition=IfCondition(use_lidar),
        ),
    ])
