#!/usr/bin/env python3
"""
Nó ROS 2: lora_filtro
Assina /scan publicado pelo driver oficial ldlidar_sl_ros2 e republica
em /scan_front apenas o setor frontal (padrao 180 graus).

Usa NaN (padrao ROS REP-117 para feixes mascarados/fora do campo de visao)
para que algoritmos de SLAM (Cartographer / SLAM Toolbox) NAO apaguem paredes
ja mapeadas atras do robo como se fossem espaco livre infinito.
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

MASCARADO = float("nan")


def filtrar_frontal(ranges, angle_min, angle_inc, centro_rad, meia_rad, dist_min=0.05):
    novos = []
    mantidos = []
    for i, r in enumerate(ranges):
        ang = angle_min + i * angle_inc
        d = math.atan2(math.sin(ang - centro_rad), math.cos(ang - centro_rad))
        dentro = abs(d) <= meia_rad
        if dentro and math.isfinite(r) and r >= dist_min:
            novos.append(r)
            mantidos.append(True)
        else:
            novos.append(MASCARADO)
            mantidos.append(False)
    return novos, mantidos


class LoraFiltroNode(Node):
    def __init__(self):
        super().__init__("lora_filtro_node")

        self.declare_parameter("centro_deg", 180.0)
        self.declare_parameter("meia_largura_deg", 90.0)
        self.declare_parameter("dist_min", 0.05)

        self.pub = self.create_publisher(LaserScan, "/scan_front", 10)
        self.sub = self.create_subscription(LaserScan, "/scan", self.cb, qos_profile_sensor_data)

        self.get_logger().info("Filtro ativo: /scan -> /scan_front (180 graus frontais com mascara NaN REP-117)")

    def cb(self, msg: LaserScan):
        centro = math.radians(self.get_parameter("centro_deg").value)
        meia = math.radians(self.get_parameter("meia_largura_deg").value)
        dmin = float(self.get_parameter("dist_min").value)

        novos, mantidos = filtrar_frontal(
            msg.ranges, msg.angle_min, msg.angle_increment, centro, meia, dmin
        )

        out = LaserScan()
        out.header = msg.header
        out.angle_min = msg.angle_min
        out.angle_max = msg.angle_max
        out.angle_increment = msg.angle_increment
        # Zera time_increment pois o driver ldlidar estampa header.stamp no FIM da volta;
        # manter time_increment > 0 empurra os feixes +166ms para o futuro em relacao ao /tf
        out.time_increment = 0.0
        out.scan_time = msg.scan_time
        out.range_min = max(msg.range_min, dmin)
        out.range_max = msg.range_max
        out.ranges = novos

        if len(msg.intensities) == len(msg.ranges):
            out.intensities = [v if k else 0.0 for v, k in zip(msg.intensities, mantidos)]
        else:
            out.intensities = list(msg.intensities)

        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    no = LoraFiltroNode()
    try:
        rclpy.spin(no)
    except KeyboardInterrupt:
        pass
    finally:
        no.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
