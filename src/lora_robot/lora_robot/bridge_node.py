#!/usr/bin/env python3
"""
Nó ROS 2: lora_bridge
Ponte Bidirecional de Hardware (Notebook <-> Raspberry Pi):
1. Assina /cmd_vel (Twist) e envia comandos de movimento via UDP (porta 5005).
2. Recebe telemetria de encoders.
3. Calcula a cinemática diferencial das rodas em tempo real.
4. Publica continuamente /odom e a transformada TF (odom -> base_link) a 20 Hz
   para manter a árvore de TF sempre viva e sincronizada para o Cartographer / Nav2.
"""

import math
import socket
import threading
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
import tf2_ros


class LoraBridgeNode(Node):
    def __init__(self):
        super().__init__("lora_bridge_node")

        # --- Parâmetros de Rede e Cinemática ---
        self.declare_parameter("pi_ip", "192.168.1.133")
        self.declare_parameter("pi_port", 5005)
        self.declare_parameter("teleop_rate", 20.0)      # 20 Hz de envio e publicacao de TF
        self.declare_parameter("cmd_timeout", 0.3)       # 300 ms watchdog
        self.declare_parameter("deadzone_linear", 0.05)
        self.declare_parameter("deadzone_angular", 0.1)

        # Calibração Mecânica (padrão rodas amarelas com disco 20 ranhuras)

        """
            Ajustar o whell_diameter se o robo andar 1m e odometria dizer outra coisa
            Ajustar o whell_base caso o robo gire 360 graus reais, mas o /odom disser que girou 330 graus 
        """
        self.declare_parameter("wheel_diameter", 0.066)   # 6.6 cm de diâmetro
        self.declare_parameter("wheel_base", 0.140)       # 14.0 cm entre centros das rodas
        self.declare_parameter("ticks_per_rev", 20.0)     # 20 pulsos por volta
        self.declare_parameter("publish_tf", True)

        self.pi_ip = self.get_parameter("pi_ip").get_parameter_value().string_value
        self.pi_port = self.get_parameter("pi_port").get_parameter_value().integer_value
        self.cmd_timeout = self.get_parameter("cmd_timeout").get_parameter_value().double_value
        self.deadzone_linear = self.get_parameter("deadzone_linear").get_parameter_value().double_value
        self.deadzone_angular = self.get_parameter("deadzone_angular").get_parameter_value().double_value
        self.wheel_diameter = self.get_parameter("wheel_diameter").get_parameter_value().double_value
        self.wheel_base = self.get_parameter("wheel_base").get_parameter_value().double_value
        self.ticks_per_rev = self.get_parameter("ticks_per_rev").get_parameter_value().double_value
        self.publish_tf = self.get_parameter("publish_tf").get_parameter_value().bool_value
        rate = self.get_parameter("teleop_rate").get_parameter_value().double_value

        # Distância linear percorrida por pulso (m/tick)
        self.dist_por_tick = (math.pi * self.wheel_diameter) / self.ticks_per_rev

        # --- Estado da Odometria ---
        self._lock = threading.Lock()
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.vx = 0.0
        self.wz = 0.0
        self.ultimo_ticks_e = None
        self.ultimo_ticks_d = None
        self.ultimo_tempo_odom = time.monotonic()

        # --- Estado do Comando ---
        self.ultimo_comando = "PARAR"
        self.ultimo_tempo_cmd = time.monotonic()

        # Socket UDP
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(0.5)

        # Publishers e TF Broadcaster
        self.pub_odom = self.create_publisher(Odometry, "/odom", 10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        # Subscriber /cmd_vel
        self.sub_cmd_vel = self.create_subscription(
            Twist, "/cmd_vel", self._cmd_vel_callback, 10
        )

        # Timer de envio UDP + publicação contínua de /odom e TF (20 Hz)
        self.timer_envio = self.create_timer(1.0 / rate, self._timer_ciclo_callback)

        # Thread de escuta de telemetria UDP do Pi
        self.running = True
        self.thread_telemetria = threading.Thread(target=self._telemetria_loop, daemon=True)
        self.thread_telemetria.start()

        self.get_logger().info(
            f"LORA ativo! Destino: {self.pi_ip}:{self.pi_port} | D_roda={self.wheel_diameter*100:.1f}cm, Base={self.wheel_base*100:.1f}cm"
        )

    def _cmd_vel_callback(self, msg: Twist):
        self.ultimo_tempo_cmd = time.monotonic()
        vx = msg.linear.x
        wz = msg.angular.z

        if abs(vx) >= self.deadzone_linear:
            comando = "FRENTE" if vx > 0 else "TRAS"
        elif abs(wz) >= self.deadzone_angular:
            comando = "ESQUERDA" if wz > 0 else "DIREITA"
        else:
            comando = "PARAR"

        self.ultimo_comando = comando

    def _timer_ciclo_callback(self):
        agora = time.monotonic()
        if agora - self.ultimo_tempo_cmd > self.cmd_timeout:
            cmd = "PARAR"
        else:
            cmd = self.ultimo_comando

        try:
            self.sock.sendto(cmd.encode("utf-8"), (self.pi_ip, self.pi_port))
        except Exception as e:
            self.get_logger().warn(f"Erro ao enviar comando UDP: {e}", throttle_duration_sec=2.0)

        # Publica /odom e TF continuamente com timestamp atual
        self._publicar_odom_e_tf(agora)

    def _telemetria_loop(self):
        """Ouve as respostas UDP do Pi contendo 'ticks_e,ticks_d'."""
        while self.running and rclpy.ok():
            try:
                data, _ = self.sock.recvfrom(512)
                texto = data.decode("utf-8").strip()
                partes = texto.split(",")
                if len(partes) == 2:
                    ticks_e = int(partes[0])
                    ticks_d = int(partes[1])
                    self._integrar_ticks(ticks_e, ticks_d)
            except socket.timeout:
                continue
            except Exception:
                continue

    def _integrar_ticks(self, ticks_e: int, ticks_d: int):
        agora = time.monotonic()

        with self._lock:
            if self.ultimo_ticks_e is None or self.ultimo_ticks_d is None:
                self.ultimo_ticks_e = ticks_e
                self.ultimo_ticks_d = ticks_d
                self.ultimo_tempo_odom = agora
                self.get_logger().info(f"Telemetria de encoders conectada! Esq={ticks_e}, Dir={ticks_d}")
                return

            dt = agora - self.ultimo_tempo_odom
            if dt <= 0.0:
                return

            dn_e = ticks_e - self.ultimo_ticks_e
            dn_d = ticks_d - self.ultimo_ticks_d

            self.ultimo_ticks_e = ticks_e
            self.ultimo_ticks_d = ticks_d
            self.ultimo_tempo_odom = agora

            ds_e = dn_e * self.dist_por_tick
            ds_d = dn_d * self.dist_por_tick

            ds = (ds_d + ds_e) / 2.0
            dtheta = (ds_d - ds_e) / self.wheel_base

            self.x += ds * math.cos(self.yaw + dtheta / 2.0)
            self.y += ds * math.sin(self.yaw + dtheta / 2.0)
            self.yaw = math.atan2(math.sin(self.yaw + dtheta), math.cos(self.yaw + dtheta))

            self.vx = ds / dt
            self.wz = dtheta / dt

    def _publicar_odom_e_tf(self, agora: float):
        now_ros = self.get_clock().now().to_msg()

        with self._lock:
            # Se faz mais de 250ms sem telemetria nova do Pi, zera velocidades reportadas
            if agora - self.ultimo_tempo_odom > 0.25:
                vx = 0.0
                wz = 0.0
            else:
                vx = self.vx
                wz = self.wz
            x = self.x
            y = self.y
            yaw = self.yaw

        qz = math.sin(yaw / 2.0)
        qw = math.cos(yaw / 2.0)

        # 1. Publica /odom
        odom_msg = Odometry()
        odom_msg.header.stamp = now_ros
        odom_msg.header.frame_id = "odom"
        odom_msg.child_frame_id = "base_link"

        odom_msg.pose.pose.position.x = x
        odom_msg.pose.pose.position.y = y
        odom_msg.pose.pose.position.z = 0.0
        odom_msg.pose.pose.orientation.x = 0.0
        odom_msg.pose.pose.orientation.y = 0.0
        odom_msg.pose.pose.orientation.z = qz
        odom_msg.pose.pose.orientation.w = qw

        odom_msg.twist.twist.linear.x = vx
        odom_msg.twist.twist.linear.y = 0.0
        odom_msg.twist.twist.angular.z = wz

        self.pub_odom.publish(odom_msg)

        # 2. Publica TF (odom -> base_link)
        if self.publish_tf:
            tf_msg = TransformStamped()
            tf_msg.header.stamp = now_ros
            tf_msg.header.frame_id = "odom"
            tf_msg.child_frame_id = "base_link"

            tf_msg.transform.translation.x = x
            tf_msg.transform.translation.y = y
            tf_msg.transform.translation.z = 0.0
            tf_msg.transform.rotation.x = 0.0
            tf_msg.transform.rotation.y = 0.0
            tf_msg.transform.rotation.z = qz
            tf_msg.transform.rotation.w = qw

            self.tf_broadcaster.sendTransform(tf_msg)

    def destroy_node(self):
        self.running = False
        try:
            self.sock.sendto("PARAR".encode("utf-8"), (self.pi_ip, self.pi_port))
            self.sock.close()
        except Exception:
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
