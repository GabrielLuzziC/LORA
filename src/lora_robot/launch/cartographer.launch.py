#!/usr/bin/env python3
import os
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _get_clean_gui_env():
    """Remove variáveis injetadas pelo VS Code Snap (core20) que quebram o RViz2 no Ubuntu 22.04."""
    env = dict(os.environ)
    snap_vars = [
        'GTK_PATH',
        'GTK_EXE_PREFIX',
        'GTK_IM_MODULE_FILE',
        'GIO_MODULE_DIR',
        'GIO_EXTRA_MODULES',
        'GSETTINGS_SCHEMA_DIR',
        'GDK_PIXBUF_MODULE_FILE',
        'GDK_PIXBUF_MODULEDIR',
        'LOCPATH',
        'QT_QPA_PLATFORMTHEME',
    ]
    for k in snap_vars:
        env.pop(k, None)

    for path_var in ('LD_LIBRARY_PATH', 'XDG_DATA_DIRS', 'XDG_CONFIG_DIRS'):
        if path_var in env:
            env[path_var] = ':'.join(
                p for p in env[path_var].split(':') if '/snap/' not in p
            )
    return env


def generate_launch_description():
    pkg_lora_robot = get_package_share_directory('lora_robot')
    cartographer_config_dir = os.path.join(pkg_lora_robot, 'config')
    default_rviz_config = os.path.join(pkg_lora_robot, 'config', 'lora_slam.rviz')

    # Auto-detecta o nome do executável de occupancy grid do cartographer_ros no ROS 2 Humble
    occ_grid_exec = 'cartographer_occupancy_grid_node'
    try:
        carto_prefix = get_package_prefix('cartographer_ros')
        cand_1 = os.path.join(carto_prefix, 'lib', 'cartographer_ros', 'cartographer_occupancy_grid_node')
        cand_2 = os.path.join(carto_prefix, 'lib', 'cartographer_ros', 'occupancy_grid_node')
        if not os.path.exists(cand_1) and os.path.exists(cand_2):
            occ_grid_exec = 'occupancy_grid_node'
    except Exception:
        pass

    # Argumentos
    pi_ip_arg = DeclareLaunchArgument(
        'pi_ip',
        default_value='192.168.1.133',
        description='Endereco IP do Raspberry Pi'
    )

    auto_socat_arg = DeclareLaunchArgument(
        'auto_socat',
        default_value='true',
        description='Se True e /tmp/ttyLiDAR nao existir, abre o socat automaticamente'
    )

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Se True, abre o RViz2 pre-configurado'
    )

    scan_topic_arg = DeclareLaunchArgument(
        'scan_topic',
        default_value='/scan_front',
        description='Topico LaserScan usado pelo Cartographer (/scan_front ou /scan)'
    )

    resolution_arg = DeclareLaunchArgument(
        'resolution',
        default_value='0.03',
        description='Resolucao da celula do mapa em metros (padrao 0.03 = 3cm)'
    )

    pi_ip = LaunchConfiguration('pi_ip')
    auto_socat = LaunchConfiguration('auto_socat')
    use_rviz = LaunchConfiguration('use_rviz')
    scan_topic = LaunchConfiguration('scan_topic')
    resolution = LaunchConfiguration('resolution')

    # 1. Bringup Base do Robô (socat inteligente + LiDAR LD14P + Filtro 180° + Ponte /odom)
    bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_lora_robot, 'launch', 'bringup.launch.py')
        ),
        launch_arguments={
            'pi_ip': pi_ip,
            'auto_socat': auto_socat,
            'use_map': 'false',
        }.items()
    )

    # 2. Nó Principal do Google Cartographer (2D SLAM com Correlative Scan Matcher + Pose Graph)
    cartographer_node = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        parameters=[{'use_sim_time': False}],
        arguments=[
            '-configuration_directory', cartographer_config_dir,
            '-configuration_basename', 'lora_2d.lua',
        ],
        remappings=[
            ('scan', scan_topic),
            ('odom', '/odom'),
        ]
    )

    # 3. Conversor de Submaps do Cartographer para OccupancyGrid (/map)
    occupancy_grid_node = Node(
        package='cartographer_ros',
        executable=occ_grid_exec,
        name='cartographer_occupancy_grid_node',
        output='screen',
        parameters=[{'use_sim_time': False}],
        arguments=[
            '-resolution', resolution,
            '-publish_period_sec', '0.5',
        ]
    )

    # 4. Visualização no RViz2 (com ambiente limpo de bibliotecas Snap core20)
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        env=_get_clean_gui_env(),
        arguments=['-d', default_rviz_config],
        condition=IfCondition(use_rviz)
    )

    return LaunchDescription([
        pi_ip_arg,
        auto_socat_arg,
        use_rviz_arg,
        scan_topic_arg,
        resolution_arg,
        bringup_launch,
        cartographer_node,
        occupancy_grid_node,
        rviz_node,
    ])
