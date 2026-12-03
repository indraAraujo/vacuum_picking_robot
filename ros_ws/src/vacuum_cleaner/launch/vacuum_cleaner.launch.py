import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from vacuum_cleaner.distro_params import params_file


def generate_launch_description():
    pkg_dir = get_package_share_directory('vacuum_cleaner')
    # nav2_params.yaml (Humble), com as diferenças do Jazzy por cima se for ele.
    cfg = params_file(os.path.join(pkg_dir, 'config', 'nav2_params.yaml'))
    nav2_launch = os.path.join(
        get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')
    slam_launch = os.path.join(
        get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')
    port = ParameterValue(LaunchConfiguration('sim_port'), value_type=int)
    sim_time = {'use_sim_time': True}
    voice = LaunchConfiguration('voice')

    return LaunchDescription([
        DeclareLaunchArgument(
            'sim_port', default_value='23000',
            description='Porta da ZeroMQ Remote API do CoppeliaSim'),
        DeclareLaunchArgument(
            'map', default_value=os.path.join(pkg_dir, 'maps', 'casa.yaml'),
            description='Mapa salvo da casa (cômodos, varredura, cobertura, bananas)'),
        DeclareLaunchArgument(
            'bananas', default_value='8',
            description='Bananas pegáveis espalhadas pelo chão'),
        DeclareLaunchArgument(
            'voice', default_value='mic',
            description='Comandos de voz: mic (microfone, Vosk), console (teclado) ou none'),
        DeclareLaunchArgument(
            'wake_word', default_value='aspirador',
            description='Palavra de ativação dos comandos de voz'),

        # ---------------------------------------------------------- a base
        # O robô recebe a saída do mux: o teleop tem prioridade sobre o resto.
        Node(package='vacuum_cleaner', executable='myrobot_server', name='myrobot',
             output='screen', remappings=[('/myRobot/cmd_vel', '/myRobot/cmd_vel_mux')],
             parameters=[{'sim_port': port}]),
        Node(package='vacuum_cleaner', executable='cmd_vel_mux', name='cmd_vel_mux',
             output='screen'),

        # ------------------------------------------------- braço e bananas
        # A ponte do picking_robot só com o braço, a garra e o Kinect.
        Node(package='picking_robot', executable='bridge', name='picking_bridge',
             output='screen', parameters=[{'sim_port': port, 'base': False}]),
        Node(package='picking_robot', executable='world', name='world', output='screen',
             parameters=[sim_time, {
                 'sim_port': port,
                 'count': ParameterValue(LaunchConfiguration('bananas'), value_type=int),
                 'map': LaunchConfiguration('map'),
                 'map_topic': '/house_map',
                 'publish_truth': False}]),       # as bananas vêm do Kinect
        Node(package='picking_robot', executable='vision', name='vision', output='screen',
             parameters=[sim_time]),
        Node(package='picking_robot', executable='picker', name='picker', output='screen',
             parameters=[sim_time, {'autostart': False, 'search': False,
                                    'map': LaunchConfiguration('map')}]),

        # ------------------------------------------------- comportamento
        Node(package='vacuum_cleaner', executable='behaviour_server', name='behaviour_server',
             output='screen', parameters=[cfg, {
                 'wake_word': LaunchConfiguration('wake_word')}]),
        Node(package='vacuum_cleaner', executable='autodocking_server',
             name='autodocking_server', output='screen', parameters=[cfg]),
        Node(package='vacuum_cleaner', executable='cleaning_server', name='cleaning_server',
             output='screen',
             parameters=[sim_time, {'sensors': 'map', 'map_topic': '/house_map'}]),
        Node(package='vacuum_cleaner', executable='coverage_tracker', name='coverage_tracker',
             output='screen', parameters=[sim_time, {'map': LaunchConfiguration('map')}]),
        Node(package='vacuum_cleaner', executable='charging_server', name='charging_server',
             output='screen'),
        Node(package='vacuum_cleaner', executable='charged_server', name='charged_server',
             output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager', output='screen', parameters=[cfg]),

        # ------------------------------------------------------------ voz
        Node(package='human_interaction', namespace='myRobot', executable='voice_listener',
             name='voice_listener', output='screen',
             condition=IfCondition(PythonExpression(["'", voice, "' == 'mic'"]))),
        Node(package='human_interaction', namespace='myRobot', executable='command_console',
             name='command_console', output='screen', emulate_tty=True,
             condition=IfCondition(PythonExpression(["'", voice, "' == 'console'"]))),
        Node(package='human_interaction', namespace='myRobot', executable='command_parser',
             name='command_parser', output='screen',
             condition=IfCondition(PythonExpression(["'", voice, "' != 'none'"])),
             parameters=[{'wake_word': LaunchConfiguration('wake_word')}]),

        # ------------------------------------------------- SLAM e Nav2
        # A TF base_link -> laser_link (o scan dos quatro sensores de visão) é
        # publicada pelo myrobot_server. O frame map do SLAM começa na origem
        # da odometria (map_origin do myrobot_server), o mesmo do casa.yaml.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(slam_launch),
            launch_arguments={
                'slam_params_file': os.path.join(
                    pkg_dir, 'config', 'mapper_params_online_async.yaml'),
                'use_sim_time': 'true',
            }.items(),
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
