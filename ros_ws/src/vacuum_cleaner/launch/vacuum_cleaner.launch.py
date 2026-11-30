"""
bringup.launch.py
-----------------
Starts all nodes and the Nav2 lifecycle manager. The manager configures and
activates nodes; behaviour_server controls a *separate* operational mode.

Tip: This example is didactic. Replace the stub logic inside each node with
real robot logic while keeping the same topic/service contracts.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.parameter_descriptions import ParameterValue
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    cfg = os.path.join(
        get_package_share_directory('vacuum_cleaner'),
        'config',
        'nav2_params.yaml'
    )

    pkg_dir = get_package_share_directory('vacuum_cleaner')
    nav2_launch = os.path.join(
        get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')

    return LaunchDescription([
        DeclareLaunchArgument(
            'sim_port', default_value='23000',
            description='Porta da ZeroMQ Remote API do CoppeliaSim'),
        DeclareLaunchArgument(
            'map', default_value=os.path.join(pkg_dir, 'maps', 'casa.yaml'),
            description='Mapa salvo usado só para sortear as bananas no chão livre'),
        DeclareLaunchArgument(
            'cleaning_sensors', default_value='map',
            description='Onde a limpeza acha as paredes: map (padrão; o proximitySensor '
                        'saiu da cena: raios no mapa), lidar ou proximity (desativado)'),
        DeclareLaunchArgument(
            'bananas', default_value='15',
            description='Bananas espalhadas pelo chão para o robô aspirar (0 desliga)'),
        Node(package='vacuum_cleaner', executable='debris_server', name='debris_server',
             output='screen',
             condition=IfCondition(PythonExpression([LaunchConfiguration('bananas'), ' > 0'])),
             parameters=[{'sim_port': ParameterValue(LaunchConfiguration('sim_port'), value_type=int),
                          'count': ParameterValue(LaunchConfiguration('bananas'), value_type=int),
                          'map': LaunchConfiguration('map')}]),
        # O robô recebe a saída do mux: o teleop tem prioridade sobre o resto.
        Node(package='vacuum_cleaner', executable='myrobot_server', name='myrobot', output='screen',
             remappings=[('/myRobot/cmd_vel', '/myRobot/cmd_vel_mux')],
             parameters=[{'sim_port': ParameterValue(
                 LaunchConfiguration('sim_port'), value_type=int)}]),
        Node(package='vacuum_cleaner', executable='cmd_vel_mux', name='cmd_vel_mux', output='screen'),
        Node(package='vacuum_cleaner', executable='behaviour_server', name='behaviour_server', output='screen',
             parameters=[cfg]),
        Node(package='vacuum_cleaner', executable='autodocking_server', name='autodocking_server',
             output='screen', parameters=[cfg]),
        # Varredura em faixas: segue o relógio da simulação, como o original.
        Node(package='vacuum_cleaner', executable='cleaning_server', name='cleaning_server', output='screen',
             parameters=[{'use_sim_time': True,
                          'sensors': LaunchConfiguration('cleaning_sensors')}]),
        Node(package='vacuum_cleaner', executable='charging_server', name='charging_server', output='screen'),
        Node(package='vacuum_cleaner', executable='charged_server', name='charged_server', output='screen'),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager',
            output='screen',
            parameters=[cfg],
        ),
        Node(
            package='slam_toolbox',
            executable='localization_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[
                os.path.join(pkg_dir, 'config', 'mapper_params_localization.yaml'),
                {'use_sim_time': True,
                 'map_file_name': os.path.join(pkg_dir, 'maps', 'casa_slam')}],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_launch),
            launch_arguments={
                'params_file': cfg,
                'use_sim_time': 'true',
                'autostart': 'true',
            }.items(),
        ),
    ])
