#!/usr/bin/env python3
"""
Navegação do LORA com Nav2 (ROS 2 Humble).

Dois modos, nunca juntos (só um nó pode publicar map -> odom):
  modo:=slam         o Cartographer ao vivo fornece /map e map -> odom; o Nav2 navega por cima.
  modo:=localizacao  map_server + AMCL num mapa salvo (map:=...yaml); o Cartographer não roda.

Uso:
  ros2 launch lora_robot navegacao.launch.py modo:=slam pi_ip:=<ip do Pi> use_rviz:=false
  ros2 launch lora_robot navegacao.launch.py modo:=localizacao pi_ip:=<ip do Pi> map:=$HOME/lora_ws/mapa_corredor.yaml
  RViz2 à parte (se travar, reabre sem derrubar o Nav2):
  ros2 run rviz2 rviz2 -d /opt/ros/humble/share/nav2_bringup/rviz/nav2_default_view.rviz

Feche o teleop antes (ele também publica /cmd_vel e briga com o Nav2). No RViz2 use só Cancel,
nunca Pause/Reset.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def _env_gui_limpo():
    """Remove variáveis do VS Code Snap (core20) que quebram o RViz2 no Ubuntu 22.04."""
    env = dict(os.environ)
    for var in ('GTK_PATH', 'GTK_EXE_PREFIX', 'GTK_IM_MODULE_FILE', 'GIO_MODULE_DIR',
                'GIO_EXTRA_MODULES', 'GSETTINGS_SCHEMA_DIR', 'GDK_PIXBUF_MODULE_FILE'):
        env.pop(var, None)
    for var in ('LD_LIBRARY_PATH', 'XDG_DATA_DIRS', 'XDG_CONFIG_DIRS'):
        if var in env:
            env[var] = ':'.join(p for p in env[var].split(':') if '/snap/' not in p)
    return env


def _montar(context, *args, **kwargs):
    pkg = get_package_share_directory('lora_robot')
    pkg_nav2 = get_package_share_directory('nav2_bringup')

    modo = LaunchConfiguration('modo').perform(context).strip().lower()
    mapa = os.path.expanduser(LaunchConfiguration('map').perform(context))
    pi_ip = LaunchConfiguration('pi_ip').perform(context)
    use_rviz = LaunchConfiguration('use_rviz').perform(context).lower() in ('true', '1', 'yes')
    atraso = float(LaunchConfiguration('atraso_nav2').perform(context))

    if modo not in ('slam', 'localizacao'):
        raise RuntimeError(f"modo invalido '{modo}': use slam ou localizacao")
    localizacao = modo == 'localizacao'
    if localizacao and not os.path.isfile(mapa):
        raise RuntimeError(f"mapa nao encontrado: {mapa}")

    # O map_server publica o /map uma vez só (transient_local): é preciso assinar transient_local.
    # O Cartographer republica o /map de tempos em tempos: volatile funciona com ele.
    params = RewrittenYaml(
        source_file=os.path.join(pkg, 'config', 'nav2_params.yaml'),
        param_rewrites={
            'map_subscribe_transient_local': 'true' if localizacao else 'false',
            'yaml_filename': mapa,
        },
        convert_types=True,
    )

    acoes = []
    if localizacao:
        acoes.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'bringup.launch.py')),
            launch_arguments={'pi_ip': pi_ip}.items()))
        acoes.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_nav2, 'launch', 'localization_launch.py')),
            launch_arguments={'map': mapa, 'params_file': params, 'use_sim_time': 'false',
                              'autostart': 'true', 'use_composition': 'False'}.items()))
    else:
        acoes.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'cartographer.launch.py')),
            launch_arguments={'pi_ip': pi_ip, 'use_rviz': 'false',
                              # o Nav2 não precisa de /map mais rápido que isso, e o RViz2 fica mais leve
                              'map_publish_period': '2.0'}.items()))

    # O Nav2 sobe depois que /scan_front, /odom e map -> odom já existem.
    navegacao = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_nav2, 'launch', 'navigation_launch.py')),
        launch_arguments={'params_file': params, 'use_sim_time': 'false',
                          'autostart': 'true', 'use_composition': 'False'}.items())
    acoes.append(TimerAction(period=atraso, actions=[navegacao]))

    if use_rviz:
        acoes.append(Node(
            package='rviz2', executable='rviz2', name='rviz2_nav2', output='screen',
            env=_env_gui_limpo(),
            arguments=['-d', os.path.join(pkg_nav2, 'rviz', 'nav2_default_view.rviz')]))
    return acoes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('modo', default_value='slam', description='slam | localizacao'),
        DeclareLaunchArgument('map', default_value=os.path.expanduser('~/lora_ws/mapa_corredor.yaml'),
                              description='Mapa .yaml (só no modo localizacao)'),
        DeclareLaunchArgument('pi_ip', default_value='192.168.1.23', description='IP do Raspberry Pi'),
        DeclareLaunchArgument('use_rviz', default_value='true', description='Abre o RViz2'),
        DeclareLaunchArgument('atraso_nav2', default_value='6.0',
                              description='Segundos antes de subir o Nav2 (espera a TF e o scan)'),
        OpaqueFunction(function=_montar),
    ])
