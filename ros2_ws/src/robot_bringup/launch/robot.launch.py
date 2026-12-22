import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Control in cascada: MPC pe Jetson, urmarirea planului pe ESP32.

        [Jetson]  mpc_node --/mpc/plan--> esp32_bridge --USB, cadre PLAN 10 Hz-->
        [ESP32]   basic_for200hz.ino, modul stream: plan -> 200 Hz, corectie PD dupa
                  Pinpoint, PIDF pe fiecare roata
                  --cadre TELE 50 Hz--> esp32_bridge --/odom--> mpc_node

    Exemplu:
        ros2 launch robot_bringup robot.launch.py traj:=elipsa traj_args:='[60.0, 35.0, 1.0, 1.0]' v:=30.0
    """

    config = os.path.join(get_package_share_directory('robot_bringup'), 'config', 'robot.yaml')

    traj = LaunchConfiguration('traj')
    traj_args = LaunchConfiguration('traj_args')
    v = LaunchConfiguration('v')
    log_dir = LaunchConfiguration('log_dir')
    run_name = LaunchConfiguration('run')
    use_lidar = LaunchConfiguration('use_lidar')

    def log_path(suffix):
        return PythonExpression(["'' if '", log_dir, "' == '' else '", log_dir, "/' + '", run_name,
                                 "' + '", suffix, "'"])

    sllidar_launch = PathJoinSubstitution([
        FindPackageShare('sllidar_ros2'), 'launch', 'sllidar_a1_launch.py'
    ])

    lidar_on = PythonExpression(["'", use_lidar, "'.lower() == 'true'"])
    mpc = Node(
        package='mpc_controller', executable='mpc_node', name='mpc_node',
        output='screen',
        parameters=[config, {'traj': traj,
                             'traj_args': ParameterValue(traj_args, value_type=None),
                             'v': ParameterValue(v, value_type=float),
                             'log_file': log_path('_mpc.csv'),
                             'v_max': ParameterValue(LaunchConfiguration('v_max'), value_type=float),
                             'rpm_max': ParameterValue(LaunchConfiguration('rpm_max'), value_type=float),
                             # v2: cu lidarul, MPC-ul ocoleste obstacole
                             'n_obs': ParameterValue(PythonExpression(['3 if ', lidar_on, ' else 0']),
                                                     value_type=int)}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('traj', default_value='elipsa'),
        DeclareLaunchArgument('traj_args', default_value='[60.0, 35.0, 1.0, 0.0]'),
        DeclareLaunchArgument('v', default_value='30.0'),
        DeclareLaunchArgument('v_max', default_value='0.6'),     # m/s pe axa, limita MPC-ului
        DeclareLaunchArgument('rpm_max', default_value='190.0'), # RPM, limita rotilor in plan
        DeclareLaunchArgument('port', default_value='/dev/esp32'),
        DeclareLaunchArgument('log_dir', default_value='/root/ros2_ws/loguri'),
        DeclareLaunchArgument('run', default_value='mpc'),
        DeclareLaunchArgument('use_lidar', default_value='false'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/rplidar'),

        Node(
            package='robot_core', executable='esp32_bridge', name='esp32_bridge',
            output='screen',
            parameters=[config, {'port': LaunchConfiguration('port'),
                                 'log_file': log_path('_tele.csv'),
                                 'use_safety': ParameterValue(lidar_on, value_type=bool)}],
        ),
        mpc,
        # Cand MPC-ul termina (gata / oprit), se opreste tot; puntea trimite STOP si "x".
        RegisterEventHandler(OnProcessExit(target_action=mpc,
                                           on_exit=[EmitEvent(event=Shutdown(reason='mpc terminat'))])),

        # v2: lidarul (RPLIDAR A1, 115200 baud) + obstacolele pentru MPC + siguranta
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(sllidar_launch),
            launch_arguments={'serial_port': LaunchConfiguration('lidar_port'),
                              'serial_baudrate': '115200', 'frame_id': 'laser'}.items(),
            condition=IfCondition(use_lidar),
        ),
        Node(
            package='mpc_controller', executable='obstacle_node', name='obstacle_node',
            output='screen', condition=IfCondition(use_lidar),
            parameters=[config, {'log_file': log_path('_obs.csv')}],
        ),
    ])
