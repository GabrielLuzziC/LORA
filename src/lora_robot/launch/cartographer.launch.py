#!/usr/bin/env python3
"""
Mapeamento com Cartographer: bringup + cartographer_node + occupancy grid (/map) + RViz2.

Uso: ros2 launch lora_robot cartographer.launch.py pi_ip:=<ip do Pi> [use_rviz:=false]
Salvar o mapa ANTES de fechar:
  ros2 run nav2_map_server map_saver_cli -f ~/lora_ws/mapa_x --ros-args -p map_subscribe_transient_local:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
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
    pkg = get_package_share_directory('lora_robot')
    config_dir = os.path.join(pkg, 'config')

    pi_ip = LaunchConfiguration('pi_ip')
    auto_socat = LaunchConfiguration('auto_socat')
    use_rviz = LaunchConfiguration('use_rviz')
    scan_topic = LaunchConfiguration('scan_topic')
    resolution = LaunchConfiguration('resolution')
    map_publish_period = LaunchConfiguration('map_publish_period')

    # 1. Robô: LiDAR, filtro e ponte com o Pi (/scan_front, /odom, TF odom -> base_link)
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'bringup.launch.py')),
        launch_arguments={'pi_ip': pi_ip, 'auto_socat': auto_socat}.items())

    # 2. SLAM: casa os scans com o mapa e publica a TF map -> odom
    cartographer = Node(
        package='cartographer_ros', executable='cartographer_node', name='cartographer_node',
        output='screen',
        parameters=[{'use_sim_time': False}],
        arguments=['-configuration_directory', config_dir, '-configuration_basename', 'lora_2d.lua'],
        remappings=[('scan', scan_topic), ('odom', '/odom')])

    # 3. Junta os submapas do Cartographer num OccupancyGrid (/map)
    occupancy_grid = Node(
        package='cartographer_ros', executable='cartographer_occupancy_grid_node',
        name='cartographer_occupancy_grid_node', output='screen',
        parameters=[{'use_sim_time': False}],
        arguments=['-resolution', resolution, '-publish_period_sec', map_publish_period])

    # 4. RViz2
    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='screen',
        env=_get_clean_gui_env(),
        arguments=['-d', os.path.join(config_dir, 'lora_slam.rviz')],
        condition=IfCondition(use_rviz))

    return LaunchDescription([
        DeclareLaunchArgument('pi_ip', default_value='192.168.1.23', description='IP do Raspberry Pi'),
        DeclareLaunchArgument('auto_socat', default_value='true',
                              description='Abre o socat do LiDAR se /tmp/ttyLiDAR não existir'),
        DeclareLaunchArgument('use_rviz', default_value='true', description='Abre o RViz2'),
        DeclareLaunchArgument('scan_topic', default_value='/scan_front',
                              description='Scan usado pelo Cartographer (/scan_front ou /scan)'),
        DeclareLaunchArgument('resolution', default_value='0.03',
                              description='Tamanho da célula do mapa em metros'),
        DeclareLaunchArgument('map_publish_period', default_value='0.5',
                              description='Período (s) de publicação do /map; maior deixa o RViz2 mais leve'),
        bringup,
        cartographer,
        occupancy_grid,
        rviz,
    ])
