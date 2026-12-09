#!/usr/bin/env python3
"""
lora_filtro_node: recebe o /scan do driver ldlidar_sl_ros2 e republica em /scan_front só o
setor da frente (180° por padrão).

Os feixes de fora do setor viram NaN, que significa "sem medida". Assim o
Cartographer ignora esses feixes, em vez de tratá-los como espaço livre e apagar paredes já
mapeadas atrás do robô.
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

MASCARADO = float("nan")


def filtrar_frontal(ranges, angle_min, angle_inc, centro_rad, meia_rad, dist_min=0.05):
    """
    Mantém os feixes a até meia_rad de centro_rad e com distância válida (>= dist_min);
    os outros viram NaN. Retorna (distâncias, lista de True/False de quais foram mantidos).
    """
    novos = []
    mantidos = []
    for i, r in enumerate(ranges):
        ang = angle_min + i * angle_inc
        # diferença de ângulo até o centro, em (-pi, pi]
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

        self.get_logger().info(
            f"Filtro ativo: /scan -> /scan_front ({2 * self.get_parameter('meia_largura_deg').value:.0f} graus"
            f" centrados em {self.get_parameter('centro_deg').value:.0f}, fora do setor = NaN)")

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
        # time_increment = 0: o driver carimba o header.stamp no FIM da volta. Com time_increment > 0,
        # os feixes ficariam até 166 ms (uma volta a 6 Hz) no futuro em relação à TF.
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
