#!/usr/bin/env python3
"""
Bringup do LORA: túnel do LiDAR, driver LD14P, filtro de 180° e ponte com o Pi.

  socat TCP:<pi_ip>:8888 -> /tmp/ttyLiDAR -> ldlidar_sl_ros2 -> /scan -> filtro_node -> /scan_front
  /cmd_vel -> bridge_node -> UDP :5005 -> Pi;  resposta do Pi -> /odom + TF odom -> base_link

Uso: ros2 launch lora_robot bringup.launch.py pi_ip:=<ip do Pi>
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _lidar_e_socat(context, *args, **kwargs):
    """
    Abre o socat (se /tmp/ttyLiDAR ainda não existe) e sobe o driver do LiDAR 1,2 s depois.
    O túnel do Pi aceita um cliente por vez: se já existe um socat aberto, reaproveita.
    """
    pkg_ldlidar = get_package_share_directory('ldlidar_sl_ros2')
    pi_ip = LaunchConfiguration('pi_ip').perform(context)
    auto_socat = LaunchConfiguration('auto_socat').perform(context).lower() in ('true', '1', 'yes')

    ldlidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_ldlidar, 'launch', 'ld14p.launch.py')))

    if os.path.exists('/tmp/ttyLiDAR'):
        print('[lora_bringup] /tmp/ttyLiDAR ja existe: reutilizando o tunel.')
        return [ldlidar]
    if os.path.lexists('/tmp/ttyLiDAR'):   # link quebrado de uma sessão encerrada à força
        try:
            os.unlink('/tmp/ttyLiDAR')
        except OSError:
            pass
    if not auto_socat:
        return [ldlidar]

    print(f'[lora_bringup] socat TCP:{pi_ip}:8888 -> /tmp/ttyLiDAR')
    socat = ExecuteProcess(
        cmd=['socat', 'PTY,link=/tmp/ttyLiDAR,raw,echo=0', f'TCP:{pi_ip}:8888'],
        output='screen')
    return [socat, TimerAction(period=1.2, actions=[ldlidar])]


def generate_launch_description():
    pi_ip = LaunchConfiguration('pi_ip')

    # Mantém só os 180° da frente do scan.
    filtro = Node(
        package='lora_robot', executable='filtro_node', name='lora_filtro_node', output='screen',
        parameters=[{'centro_deg': 180.0, 'meia_largura_deg': 90.0, 'dist_min': 0.05}])

    bridge = Node(
        package='lora_robot', executable='bridge_node', name='lora_bridge_node', output='screen',
        parameters=[{
            'pi_ip': pi_ip,
            'pi_port': 5005,
            'v_min_roda': 0.20,          # m/s: abaixo disso a roda não gira no chão
            'v_max_roda': 0.60,          # m/s
            # Odometria calibrada no chão. ticks_per_rev 29,6 com disco de 20 furos: o encoder conta
            # pulsos a mais (provável ruído). wheel_base 0,181 é o valor efetivo com o giro do Pi.
            'wheel_diameter': 0.066,
            'wheel_base': 0.181,
            'ticks_per_rev': 29.6,
            'publish_tf': True,
            'teleop_rate': 20.0,         # Hz de envio ao Pi (o Pi para sozinho após 250 ms sem comando)
            'cmd_timeout': 0.3,          # s sem /cmd_vel -> PARAR
            'deadzone_linear': 0.05,     # m/s
            'deadzone_angular': 0.1,     # rad/s
        }])

    return LaunchDescription([
        DeclareLaunchArgument('pi_ip', default_value='192.168.1.23', description='IP do Raspberry Pi'),
        DeclareLaunchArgument('auto_socat', default_value='true',
                              description='Abre o socat do LiDAR se /tmp/ttyLiDAR não existir'),
        OpaqueFunction(function=_lidar_e_socat),
        filtro,
        bridge,
    ])
