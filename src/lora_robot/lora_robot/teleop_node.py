#!/usr/bin/env python3
"""
lora_teleop_node: teleoperação pelo teclado (WASD), publicando em /cmd_vel.

Enquanto a tecla está segurada, repete o comando; ao soltar, publica zero.
"""

import os
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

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

# O teclado leva ~0,5 s para começar a repetir uma tecla segurada. Só considerar a tecla solta
# depois desse tempo evita mandar zero no meio de um "w" contínuo (cada parada faz o Pi dar
# de novo o impulso de partida, e o robô dá um tranco).
TEMPO_SOLTA = 0.6   # s


class LoraTeleopNode(Node):
    def __init__(self):
        super().__init__("lora_teleop_node")

        self.declare_parameter("linear_speed", 0.2)   # m/s
        self.declare_parameter("angular_speed", 1.0)  # rad/s

        self.linear_speed = float(self.get_parameter("linear_speed").value)
        self.angular_speed = float(self.get_parameter("angular_speed").value)

        self.pub_cmd_vel = self.create_publisher(Twist, "/cmd_vel", 10)

    def run_teleop(self):
        print(MSG)
        settings = termios.tcgetattr(sys.stdin)
        tty.setraw(sys.stdin.fileno())   # lê cada tecla na hora, sem esperar Enter

        twist = Twist()
        ultima_tecla = 0.0
        try:
            while rclpy.ok():
                rlist, _, _ = select.select([sys.stdin], [], [], 0.08)
                if rlist:
                    tecla = os.read(sys.stdin.fileno(), 3)
                    ultima_tecla = time.time()
                    # Só teclas simples; setas e outras sequências de escape são ignoradas.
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
                elif time.time() - ultima_tecla > TEMPO_SOLTA:
                    twist.linear.x = 0.0
                    twist.angular.z = 0.0

                self.pub_cmd_vel.publish(twist)
                time.sleep(0.04)

        finally:
            # Para o robô e devolve o terminal ao normal.
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            self.pub_cmd_vel.publish(twist)
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)


def main(args=None):
    rclpy.init(args=args)
    node = LoraTeleopNode()
    try:
        node.run_teleop()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
