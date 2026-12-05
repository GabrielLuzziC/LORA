#!/usr/bin/env python3
"""
Nó ROS 2: lora_teleop
Teleoperação por teclado via WASD publicando em /cmd_vel (geometry_msgs/msg/Twist).
Loop fixo de 20 Hz sem atrasos de buffer de terminal.
"""

import os
import select
import sys
import termios
import time
import tty
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

MSG = """
---------------------------------------------
 LORA TELEOP (Teclado WASD -> /cmd_vel)
---------------------------------------------
 Movimentação:
        W
   A    S    D

 W: Frente
 S: Ré
 A: Giro para Esquerda
 D: Giro para Direita
 Espaço: Parada imediata
 Soltar tecla: Para automaticamente

 q ou Ctrl+C: Sair
---------------------------------------------
"""


class LoraTeleopNode(Node):
    def __init__(self):
        super().__init__("lora_teleop_node")

        self.declare_parameter("linear_speed", 0.2)   # m/s
        self.declare_parameter("angular_speed", 1.0)  # rad/s

        self.linear_speed = self.get_parameter("linear_speed").get_parameter_value().double_value
        self.angular_speed = self.get_parameter("angular_speed").get_parameter_value().double_value

        self.pub_cmd_vel = self.create_publisher(Twist, "/cmd_vel", 10)

    def run_teleop(self):
        print(MSG)
        settings = termios.tcgetattr(sys.stdin)
        tty.setraw(sys.stdin.fileno())

        twist = Twist()
        try:
            while rclpy.ok():
                rlist, _, _ = select.select([sys.stdin], [], [], 0.08)
                if rlist:
                    tecla = os.read(sys.stdin.fileno(), 3)
                    # Tratamento de tecla única
                    if len(tecla) == 1:
                        char = tecla.decode("utf-8", errors="ignore").lower()
                        if char in ["\x03", "q"]:  # Ctrl+C ou q
                            break
                        elif char == "w":
                            twist.linear.x = self.linear_speed
                            twist.angular.z = 0.0
                        elif char == "s":
                            twist.linear.x = -self.linear_speed
                            twist.angular.z = 0.0
                        elif char == "a":
                            twist.linear.x = 0.0
                            twist.angular.z = self.angular_speed
                        elif char == "d":
                            twist.linear.x = 0.0
                            twist.angular.z = -self.angular_speed
                        elif char == " ":
                            twist.linear.x = 0.0
                            twist.angular.z = 0.0
                    else:
                        # Ignora sequencias de escape (ex: setas direcionais)
                        pass
                else:
                    # Nenhuma tecla pressionada na janela de timeout -> Para
                    twist.linear.x = 0.0
                    twist.angular.z = 0.0

                self.pub_cmd_vel.publish(twist)
                time.sleep(0.04)

        finally:
            # Envia parada ao sair e restaura o terminal
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            self.pub_cmd_vel.publish(twist)
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)


def main(args=None):
    rclpy.init(args=args)
    node = LoraTeleopNode()
    try:
        node.run_teleop()
    except Exception:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
