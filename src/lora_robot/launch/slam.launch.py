#!/usr/bin/env python3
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
    for k in (
        'GTK_PATH', 'GTK_EXE_PREFIX', 'GTK_IM_MODULE_FILE',
        'GIO_MODULE_DIR', 'GIO_EXTRA_MODULES', 'GSETTINGS_SCHEMA_DIR',
        'GDK_PIXBUF_MODULE_FILE', 'GDK_PIXBUF_MODULEDIR',
        'LOCPATH', 'QT_QPA_PLATFORMTHEME',
    ):
        env.pop(k, None)
    for path_var in ('LD_LIBRARY_PATH', 'XDG_DATA_DIRS', 'XDG_CONFIG_DIRS'):
        if path_var in env:
            env[path_var] = ':'.join(p for p in env[path_var].split(':') if '/snap/' not in p)
    return env


def generate_launch_description():
    pkg_lora_robot = get_package_share_directory('lora_robot')

    default_slam_params = os.path.join(pkg_lora_robot, 'config', 'slam_toolbox_params.yaml')
    default_rviz_config = os.path.join(pkg_lora_robot, 'config', 'lora_slam.rviz')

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
        description='Se True, abre o RViz2 pré-configurado'
    )

    slam_params_file_arg = DeclareLaunchArgument(
        'slam_params_file',
        default_value=default_slam_params,
        description='Arquivo YAML de configuracao do slam_toolbox'
    )

    pi_ip = LaunchConfiguration('pi_ip')
    auto_socat = LaunchConfiguration('auto_socat')
    use_rviz = LaunchConfiguration('use_rviz')
    slam_params_file = LaunchConfiguration('slam_params_file')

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

    slam_toolbox_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            slam_params_file,
            {'use_sim_time': False}
        ]
    )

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
        slam_params_file_arg,
        bringup_launch,
        slam_toolbox_node,
        rviz_node,
    ])
