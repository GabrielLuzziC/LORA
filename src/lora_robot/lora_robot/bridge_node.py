#!/usr/bin/env python3
"""
lora_bridge_node: ponte notebook <-> Raspberry Pi.

1. /cmd_vel -> comando UDP para o Pi (porta 5005), enviado a 20 Hz:
     andando:     "V,<v_esq>,<v_dir>"     m/s de cada roda
     só girando:  "ESQUERDA" / "DIREITA"  giro no lugar, velocidade fixa
     parado:      "PARAR"                 também quando o /cmd_vel para de chegar
2. O Pi responde com "ticks_e,ticks_d": pulsos acumulados, com sinal (frente +, ré -).
3. Integra a odometria e publica /odom e a TF odom -> base_link.

Zerar a pose:  ros2 service call /reset_odom std_srvs/srv/Empty
"""

import math
import socket
import threading
import time

import rclpy
import tf2_ros
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_srvs.srv import Empty


def normaliza(a):
    return math.atan2(math.sin(a), math.cos(a))


def parse_telemetria(texto):
    """'ticks_e,ticks_d' -> (ne, nd), ou None se o pacote for inválido."""
    try:
        e, d = texto.strip().split(",")
        return int(e), int(d)
    except ValueError:
        return None


def comando_velocidade(vx, wz, base, dz_lin, dz_ang, v_min_roda, v_max_roda):
    """
    /cmd_vel -> comando para o Pi.
    - andando: v_esq = vx - wz*b/2, v_dir = vx + wz*b/2.
        as duas rodas no sentido de vx (o encoder de 1 canal não sabe o sentido);
        no mínimo v_min_roda (abaixo disso o motor não gira);
        acima de v_max_roda, reduz as duas na mesma proporção (mantém a curva).
    - só girando: ESQUERDA / DIREITA.
    - senão: PARAR.
    """
    if abs(vx) >= dz_lin:
        v_e = vx - wz * base / 2.0
        v_d = vx + wz * base / 2.0
        s = 1.0 if vx > 0 else -1.0
        v_e = s * max(s * v_e, v_min_roda)
        v_d = s * max(s * v_d, v_min_roda)
        m = max(abs(v_e), abs(v_d))
        if m > v_max_roda:
            v_e, v_d = v_e * v_max_roda / m, v_d * v_max_roda / m
        return f"V,{v_e:.3f},{v_d:.3f}"
    if abs(wz) >= dz_ang:
        return "ESQUERDA" if wz > 0 else "DIREITA"
    return "PARAR"


class OdometriaRodas:
    """Pose a partir dos pulsos (padrão ROS: x frente, y esquerda, yaw anti-horário)."""

    def __init__(self, diametro, base, ticks_rev):
        self.dist_tick = math.pi * diametro / ticks_rev
        self.base = base
        self.zera()

    def zera(self):
        self.x = self.y = self.yaw = 0.0
        self.vx = self.wz = 0.0
        self._ne = self._nd = self._t = None

    def integra(self, ne, nd, t):
        """Retorna (dn_e, dn_d) do intervalo, ou None na primeira amostra."""
        if self._ne is None or t <= self._t:
            self._ne, self._nd, self._t = ne, nd, t
            return None
        dt = t - self._t
        dn_e, dn_d = ne - self._ne, nd - self._nd
        self._ne, self._nd, self._t = ne, nd, t

        ds_e = dn_e * self.dist_tick
        ds_d = dn_d * self.dist_tick
        ds = 0.5 * (ds_e + ds_d)
        dtheta = (ds_d - ds_e) / self.base
        self.x += ds * math.cos(self.yaw + 0.5 * dtheta)
        self.y += ds * math.sin(self.yaw + 0.5 * dtheta)
        self.yaw = normaliza(self.yaw + dtheta)
        self.vx = ds / dt
        self.wz = dtheta / dt
        return dn_e, dn_d


class LoraBridgeNode(Node):
    def __init__(self):
        super().__init__("lora_bridge_node")

        # Rede e comando
        self.declare_parameter("pi_ip", "192.168.1.23")
        self.declare_parameter("pi_port", 5005)
        self.declare_parameter("teleop_rate", 20.0)      # Hz de envio
        self.declare_parameter("cmd_timeout", 0.3)       # s sem /cmd_vel -> PARAR
        self.declare_parameter("deadzone_linear", 0.05)  # m/s
        self.declare_parameter("deadzone_angular", 0.1)  # rad/s
        self.declare_parameter("v_min_roda", 0.20)       # m/s: menor velocidade sustentável no chão
        self.declare_parameter("v_max_roda", 0.60)       # m/s
        # Calibração
        self.declare_parameter("wheel_diameter", 0.066)
        self.declare_parameter("wheel_base", 0.181)
        self.declare_parameter("ticks_per_rev", 29.6)
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("debug_ticks", False)     # imprime dn_e, dn_d e o comando atual

        p = lambda n: self.get_parameter(n).value
        self.pi_ip = p("pi_ip")
        self.pi_port = int(p("pi_port"))
        self.cmd_timeout = float(p("cmd_timeout"))
        self.dz_lin = float(p("deadzone_linear"))
        self.dz_ang = float(p("deadzone_angular"))
        self.v_min_roda = float(p("v_min_roda"))
        self.v_max_roda = float(p("v_max_roda"))
        self.publish_tf = bool(p("publish_tf"))
        self.debug_ticks = bool(p("debug_ticks"))
        diametro = float(p("wheel_diameter"))
        base = float(p("wheel_base"))
        ticks_rev = float(p("ticks_per_rev"))

        self._lock = threading.Lock()
        self.odo = OdometriaRodas(diametro, base, ticks_rev)
        self.ultimo_tempo_odom = time.monotonic()
        self.ultimo_comando = "PARAR"
        self.ultimo_tempo_cmd = time.monotonic()

        # Um socket só: envia o comando e recebe a resposta do Pi pela mesma porta.
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(0.5)

        self.pub_odom = self.create_publisher(Odometry, "/odom", 10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        self.create_subscription(Twist, "/cmd_vel", self._cmd_vel_callback, 10)
        self.create_service(Empty, "reset_odom", self._reset_callback)
        self.create_timer(1.0 / float(p("teleop_rate")), self._ciclo)

        self.running = True
        threading.Thread(target=self._telemetria_loop, daemon=True).start()

        self.get_logger().info(
            f"LORA ativo! Pi {self.pi_ip}:{self.pi_port} | D={diametro*100:.1f} cm, base={base*100:.1f} cm, "
            f"ticks/volta={ticks_rev:.1f} | v_min_roda={self.v_min_roda:.2f}, v_max_roda={self.v_max_roda:.2f} m/s")

    # ---------------------------------------------------------------- comandos
    def _cmd_vel_callback(self, msg: Twist):
        self.ultimo_tempo_cmd = time.monotonic()
        self.ultimo_comando = comando_velocidade(
            msg.linear.x, msg.angular.z, self.odo.base, self.dz_lin, self.dz_ang,
            self.v_min_roda, self.v_max_roda)

    def _ciclo(self):
        agora = time.monotonic()
        cmd = "PARAR" if agora - self.ultimo_tempo_cmd > self.cmd_timeout else self.ultimo_comando
        try:
            self.sock.sendto(cmd.encode("utf-8"), (self.pi_ip, self.pi_port))
        except OSError as e:
            self.get_logger().warn(f"Erro ao enviar comando UDP: {e}", throttle_duration_sec=2.0)
        self._publicar_odom_e_tf(agora)

    def _reset_callback(self, request, response):
        with self._lock:
            self.odo.zera()
        self.get_logger().info("Odometria zerada: a proxima telemetria define a nova referencia")
        return response

    # -------------------------------------------------------------- telemetria
    def _telemetria_loop(self):
        while self.running and rclpy.ok():
            try:
                data, _ = self.sock.recvfrom(512)
            except socket.timeout:
                continue
            except OSError:
                if not self.running:
                    break
                time.sleep(0.1)
                continue
            pkt = parse_telemetria(data.decode("utf-8", errors="ignore"))
            if pkt is not None:
                self._integrar(*pkt)

    def _integrar(self, ne, nd):
        agora = time.monotonic()
        with self._lock:
            primeira = self.odo._ne is None
            resultado = self.odo.integra(ne, nd, agora)
            self.ultimo_tempo_odom = agora
        if primeira:
            self.get_logger().info(f"Telemetria de encoders conectada! Esq={ne}, Dir={nd}")
        if self.debug_ticks and resultado is not None:
            self.get_logger().info(
                f"cmd={self.ultimo_comando:18s} dn_esq={resultado[0]:+4d} dn_dir={resultado[1]:+4d}"
                f" (esq={ne:+d}, dir={nd:+d})", throttle_duration_sec=0.25)

    # -------------------------------------------------------------- /odom e TF
    def _publicar_odom_e_tf(self, agora):
        stamp = self.get_clock().now().to_msg()
        with self._lock:
            parado = agora - self.ultimo_tempo_odom > 0.25
            vx = 0.0 if parado else self.odo.vx
            wz = 0.0 if parado else self.odo.wz
            x, y, yaw = self.odo.x, self.odo.y, self.odo.yaw
        qz, qw = math.sin(yaw / 2.0), math.cos(yaw / 2.0)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = wz
        for i, v in enumerate((0.01, 0.01, 1e6, 1e6, 1e6, 0.05)):   # x, y, z, roll, pitch, yaw
            odom.pose.covariance[7 * i] = v
            odom.twist.covariance[7 * i] = v
        self.pub_odom.publish(odom)

        if self.publish_tf:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = "odom"
            tf.child_frame_id = "base_link"
            tf.transform.translation.x = x
            tf.transform.translation.y = y
            tf.transform.rotation.z = qz
            tf.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf)

    def destroy_node(self):
        self.running = False
        try:
            self.sock.sendto(b"PARAR", (self.pi_ip, self.pi_port))
            self.sock.close()
        except OSError:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LoraBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
