#!/usr/bin/env python3
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    ExecuteProcess,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup_lidar_and_socat(context, *args, **kwargs):
    pkg_ldlidar = get_package_share_directory('ldlidar_sl_ros2')
    pi_ip_str = LaunchConfiguration('pi_ip').perform(context)
    auto_socat_str = LaunchConfiguration('auto_socat').perform(context).lower()

    ldlidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ldlidar, 'launch', 'ld14p.launch.py')
        )
    )

    # Verifica se já existe um socat vivo mantendo /tmp/ttyLiDAR (Regra 3: exclusividade da porta 8888)
    if os.path.exists('/tmp/ttyLiDAR'):
        print('[lora_bringup] /tmp/ttyLiDAR já está ativa — reutilizando túnel existente.')
        return [ldlidar_launch]

    # Remove symlink órfão caso tenha sobrado de sessão encerrada abruptamente
    if os.path.lexists('/tmp/ttyLiDAR'):
        try:
            os.unlink('/tmp/ttyLiDAR')
        except OSError:
            pass

    if auto_socat_str in ('true', '1', 'yes'):
        print(f'[lora_bringup] Iniciando socat para TCP:{pi_ip_str}:8888 -> /tmp/ttyLiDAR ...')
        socat_process = ExecuteProcess(
            cmd=['socat', 'PTY,link=/tmp/ttyLiDAR,raw,echo=0', f'TCP:{pi_ip_str}:8888'],
            output='screen',
        )
        # Aguarda 1.2s para o socat criar /tmp/ttyLiDAR antes do driver C++ tentar abrir a serial
        delayed_lidar = TimerAction(period=1.2, actions=[ldlidar_launch])
        return [socat_process, delayed_lidar]

    return [ldlidar_launch]


def generate_launch_description():
    # --- Argumentos de Inicialização ---
    pi_ip_arg = DeclareLaunchArgument(
        'pi_ip',
        default_value='192.168.1.133',
        description='Endereco IP do Raspberry Pi'
    )

    bridge_port_arg = DeclareLaunchArgument(
        'bridge_port',
        default_value='5005',
        description='Porta UDP do servidor de motores no Pi'
    )

    use_map_arg = DeclareLaunchArgument(
        'use_map',
        default_value='false',
        description='Se True, abre a janela interativa do mapa metrico'
    )

    auto_socat_arg = DeclareLaunchArgument(
        'auto_socat',
        default_value='true',
        description='Se True e /tmp/ttyLiDAR nao existir, abre o socat automaticamente'
    )

    pi_ip = LaunchConfiguration('pi_ip')
    bridge_port = LaunchConfiguration('bridge_port')
    use_map = LaunchConfiguration('use_map')

    # 1 e 2. Túnel socat inteligente + Driver Oficial LD14P (ldlidar_sl_ros2)
    lidar_and_socat = OpaqueFunction(function=_setup_lidar_and_socat)

    # 3. Filtro Frontal (/scan -> /scan_front)
    filtro_node = Node(
        package='lora_robot',
        executable='filtro_node',
        name='lora_filtro_node',
        output='screen',
        parameters=[{
            'centro_deg': 180.0,
            'meia_largura_deg': 90.0,
            'dist_min': 0.05,
        }]
    )

    # 4. Ponte de Motores e Odometria de Rodas (/cmd_vel -> UDP e Telemetria -> /odom + TF)
    bridge_node = Node(
        package='lora_robot',
        executable='bridge_node',
        name='lora_bridge_node',
        output='screen',
        parameters=[{
            'pi_ip': pi_ip,
            'pi_port': bridge_port,
            'wheel_diameter': 0.066,
            'wheel_base': 0.140,
            'ticks_per_rev': 20.0,
            'publish_tf': True,
            'teleop_rate': 20.0,
            'cmd_timeout': 0.3,
            'deadzone_linear': 0.05,
            'deadzone_angular': 0.1,
        }]
    )

    return LaunchDescription([
        pi_ip_arg,
        bridge_port_arg,
        use_map_arg,
        auto_socat_arg,
        lidar_and_socat,
        filtro_node,
        bridge_node,
    ])
