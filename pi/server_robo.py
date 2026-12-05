#!/usr/bin/env python3
"""
Servidor de Motores, Encoders e Túnel LiDAR para Raspberry Pi Zero 2W.
Roda em Python puro (sem ROS 2) usando estritamente RPi.GPIO e time.monotonic().

Pinagem (BCM):
- Roda Direita:  ENA=22, IN1=17, IN2=27, Encoder=4
- Roda Esquerda: ENA=26, IN1=19, IN2=13, Encoder=10

Serviços iniciados juntos neste script:
1. Túnel socat do LiDAR: /dev/ttyUSB0 (230400 bps) -> TCP porta 8888
2. Servidor UDP (porta 5005): recebe comandos e responde "ticks_e,ticks_d"
"""

import os
import signal
import socket
import subprocess
import time
import RPi.GPIO as GPIO

# --- Mapeamento de Pinos (BCM) ---
WHEEL_D_ENA, WHEEL_D_IN1, WHEEL_D_IN2, WHEEL_D_ENCODER = 22, 17, 27, 4
WHEEL_E_ENA, WHEEL_E_IN1, WHEEL_E_IN2, WHEEL_E_ENCODER = 26, 19, 13, 10

# --- Configuração GPIO ---
GPIO.setmode(GPIO.BCM)
GPIO.setup(
    [WHEEL_D_ENA, WHEEL_D_IN1, WHEEL_D_IN2, WHEEL_E_ENA, WHEEL_E_IN1, WHEEL_E_IN2],
    GPIO.OUT,
)
GPIO.setup(
    [WHEEL_D_ENCODER, WHEEL_E_ENCODER], GPIO.IN, pull_up_down=GPIO.PUD_UP
)

# PWMs nos pinos de Enable a 500 Hz
pwm_d = GPIO.PWM(WHEEL_D_ENA, 500)
pwm_e = GPIO.PWM(WHEEL_E_ENA, 500)
pwm_d.start(0)
pwm_e.start(0)

# --- Contadores de Odometria Cumulativos com Sinal ---
ticks_d = 0
ticks_e = 0
dir_d = 0  # +1 (frente), -1 (ré), 0 (parado)
dir_e = 0


def contar_d(channel):
    global ticks_d, dir_d
    ticks_d += dir_d


def contar_e(channel):
    global ticks_e, dir_e
    ticks_e += dir_e


# Interrupções de contagem na borda de descida (FALLING) com debounce de 3 ms
GPIO.add_event_detect(WHEEL_D_ENCODER, GPIO.FALLING, callback=contar_d, bouncetime=3)
GPIO.add_event_detect(WHEEL_E_ENCODER, GPIO.FALLING, callback=contar_e, bouncetime=3)


def freiar():
    """Freio ativo na L298N (IN1=LOW, IN2=LOW, PWM=0)."""
    global dir_d, dir_e
    dir_d = 0
    dir_e = 0
    GPIO.output([WHEEL_D_IN1, WHEEL_D_IN2, WHEEL_E_IN1, WHEEL_E_IN2], GPIO.LOW)
    pwm_d.ChangeDutyCycle(0)
    pwm_e.ChangeDutyCycle(0)


def clamp(val, min_val=20, max_val=90):
    return max(min(val, max_val), min_val)


# --- Parâmetros do Túnel LiDAR ---
LIDAR_DEV = "/dev/ttyUSB0"
LIDAR_BAUD = 230400
LIDAR_PORT = 8888


def iniciar_tunel_lidar():
    """Inicia o túnel socat do LiDAR em segundo plano."""
    if not os.path.exists(LIDAR_DEV):
        print(f"[AVISO] {LIDAR_DEV} não encontrado agora; socat vai aguardar conexão.")

    cmd = [
        "socat",
        f"TCP-LISTEN:{LIDAR_PORT},reuseaddr,fork",
        f"FILE:{LIDAR_DEV},b{LIDAR_BAUD},raw,echo=0",
    ]
    try:
        proc = subprocess.Popen(cmd, start_new_session=True)
    except FileNotFoundError:
        print("[ERRO] 'socat' não instalado. Instale com: sudo apt install socat")
        return None

    try:
        time.sleep(0.2)
    except BaseException:
        encerrar_tunel_lidar(proc)
        raise

    if proc.poll() is not None:
        print(f"[AVISO] Túnel socat encerrou ao iniciar (porta {LIDAR_PORT} já em uso?).")
        return None

    print(f" Túnel LiDAR ativo: {LIDAR_DEV} ({LIDAR_BAUD} bps) -> TCP {LIDAR_PORT}")
    return proc


def encerrar_tunel_lidar(proc):
    """Encerra o túnel socat e eventuais processos filhos."""
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
        proc.wait(timeout=2.0)
    except Exception:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except Exception:
            pass


# --- Parâmetros de Movimentação e Controle PI ---
VEL_INICIAL = 35     # Arrancada acima da zona morta para os dois motores destravarem juntos
VEL_CRUZEIRO = 50    # Velocidade nominal (0 a 100%)
VEL_GIRO = 45        # Velocidade para giros no próprio eixo
TRIM_D = 0.0         # Ajuste fixo base na direita (ex: -3.0 para segurar um pouco)
TRIM_E = 0.0         # Ajuste fixo base na esquerda (ex: +3.0 para ajudar a esquerda)
KP = 2.5             # Ganho Proporcional (reação imediata ao erro de ticks)
KI = 1.5             # Ganho Integral ("memória" que zera diferença entre motores)
MAX_INTEGRAL = 15.0  # Limite anti-windup do termo integral


def mover_reto(agora, direcao):
    """Aciona os motores em linha reta (frente=+1, ré=-1) com controle PI nos encoders."""
    global dir_d, dir_e, vel_atual, integral_erro, ultimo_tempo_pid, ultimo_log_pid

    dir_d = direcao
    dir_e = direcao
    in1 = GPIO.HIGH if direcao > 0 else GPIO.LOW
    in2 = GPIO.LOW if direcao > 0 else GPIO.HIGH
    GPIO.output(WHEEL_D_IN1, in1)
    GPIO.output(WHEEL_D_IN2, in2)
    GPIO.output(WHEEL_E_IN1, in1)
    GPIO.output(WHEEL_E_IN2, in2)

    if vel_atual < VEL_CRUZEIRO:
        vel_atual = min(VEL_CRUZEIRO, vel_atual + 3)

    dt = max(0.0, agora - ultimo_tempo_pid)
    ultimo_tempo_pid = agora

    delta_d = abs(ticks_d - ref_ticks_d)
    delta_e = abs(ticks_e - ref_ticks_e)
    erro = delta_d - delta_e

    integral_erro = max(-MAX_INTEGRAL, min(MAX_INTEGRAL, integral_erro + erro * dt))
    correcao = (KP * erro) + (KI * integral_erro)

    pwm_d_val = clamp(vel_atual + TRIM_D - correcao)
    pwm_e_val = clamp(vel_atual + TRIM_E + correcao)

    pwm_d.ChangeDutyCycle(pwm_d_val)
    pwm_e.ChangeDutyCycle(pwm_e_val)

    if agora - ultimo_log_pid >= 0.5:
        ultimo_log_pid = agora
        sentido = "FRENTE" if direcao > 0 else "TRAS"
        print(
            f"[{sentido}] ticks D={delta_d} E={delta_e} | erro={erro:+d} "
            f"| I={integral_erro:+.2f} | PWM D={pwm_d_val:.1f}% E={pwm_e_val:.1f}%"
        )


# --- Servidor UDP ---
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", 5005))
sock.settimeout(0.02)  # Leitura não-bloqueante (20 ms)

estado_atual = "PARAR"
ultimo_estado = "PARAR"
tempo_ultimo_msg = time.monotonic()
vel_atual = VEL_INICIAL

# Ticks de referência e estado do controlador PI local
ref_ticks_d = 0
ref_ticks_e = 0
integral_erro = 0.0
ultimo_tempo_pid = time.monotonic()
ultimo_log_pid = 0.0

print("=" * 60)
print(" Servidor de Motores LORA com Odometria Ativo (Porta UDP 5005)")
print(" Telemetria ativada: responde 'ticks_e,ticks_d' a cada comando")
socat_proc = None

try:
    socat_proc = iniciar_tunel_lidar()
    print("=" * 60)
    while True:
        agora = time.monotonic()

        # 1. Leitura do pacote UDP do Notebook
        try:
            data, addr = sock.recvfrom(1024)
            estado_atual = data.decode("utf-8").strip()
            tempo_ultimo_msg = agora

            # Envia imediatamente a telemetria com os ticks acumulados de volta para o PC
            telemetria = f"{ticks_e},{ticks_d}".encode("utf-8")
            sock.sendto(telemetria, addr)

        except socket.timeout:
            # Watchdog de segurança: se ficar 250 ms sem receber comando, para imediatamente
            if agora - tempo_ultimo_msg > 0.25:
                estado_atual = "PARAR"

        # 2. Transição de estado
        if estado_atual != ultimo_estado:
            vel_atual = VEL_INICIAL  # Reinicia rampa acima da zona morta
            ref_ticks_d = ticks_d
            ref_ticks_e = ticks_e
            integral_erro = 0.0
            ultimo_tempo_pid = agora
            ultimo_log_pid = agora - 0.5
            ultimo_estado = estado_atual

        # 3. Execução dos Comandos e Atualização da Direção de Odometria
        if estado_atual == "FRENTE":
            mover_reto(agora, 1)

        elif estado_atual == "TRAS":
            mover_reto(agora, -1)

        elif estado_atual == "ESQUERDA":
            # Giro no próprio eixo: roda direita vai para frente, roda esquerda vai para trás
            dir_d = 1
            dir_e = -1
            GPIO.output(WHEEL_D_IN1, GPIO.HIGH)
            GPIO.output(WHEEL_D_IN2, GPIO.LOW)
            GPIO.output(WHEEL_E_IN1, GPIO.LOW)
            GPIO.output(WHEEL_E_IN2, GPIO.HIGH)
            pwm_d.ChangeDutyCycle(VEL_GIRO)
            pwm_e.ChangeDutyCycle(VEL_GIRO)

        elif estado_atual == "DIREITA":
            # Giro no próprio eixo: roda direita vai para trás, roda esquerda vai para frente
            dir_d = -1
            dir_e = 1
            GPIO.output(WHEEL_D_IN1, GPIO.LOW)
            GPIO.output(WHEEL_D_IN2, GPIO.HIGH)
            GPIO.output(WHEEL_E_IN1, GPIO.HIGH)
            GPIO.output(WHEEL_E_IN2, GPIO.LOW)
            pwm_d.ChangeDutyCycle(VEL_GIRO)
            pwm_e.ChangeDutyCycle(VEL_GIRO)

        else:
            freiar()

        time.sleep(0.01)

except KeyboardInterrupt:
    print("\nEncerrando servidor do robô...")
finally:
    freiar()
    pwm_d.stop()
    pwm_e.stop()
    GPIO.cleanup()
    sock.close()
    encerrar_tunel_lidar(socat_proc)
