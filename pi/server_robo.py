#!/usr/bin/env python3
"""
Servidor do robô (Raspberry Pi): controla os motores, lê os encoders e abre o túnel do LiDAR.

Pinagem (BCM):
- Roda direita:  ENA=22, IN1=17, IN2=27, encoder=4
- Roda esquerda: ENA=26, IN1=19, IN2=13, encoder=10

Serviços:
1. Túnel do LiDAR: /dev/ttyUSB0 (230400 bps) -> TCP 8888 (um cliente por vez), via socat.
2. UDP 5005: recebe um comando e responde "ticks_e,ticks_d" (pulsos acumulados, com sinal).
   Comandos (enviados pelo bridge_node a 20 Hz):
     V,<v_esq>,<v_dir>   velocidade de cada roda em m/s
     ESQUERDA / DIREITA  giro no próprio eixo
     PARAR               solta os motores (qualquer texto desconhecido também)
   Watchdog: 250 ms sem pacote = PARAR.
"""

import math
import os
import signal
import socket
import subprocess
import time
from collections import deque

import RPi.GPIO as GPIO

# =====================================================================================
# Pinos e GPIO
# =====================================================================================
WHEEL_D_ENA, WHEEL_D_IN1, WHEEL_D_IN2, WHEEL_D_ENCODER = 22, 17, 27, 4
WHEEL_E_ENA, WHEEL_E_IN1, WHEEL_E_IN2, WHEEL_E_ENCODER = 26, 19, 13, 10

GPIO.setmode(GPIO.BCM)
GPIO.setup([WHEEL_D_ENA, WHEEL_D_IN1, WHEEL_D_IN2, WHEEL_E_ENA, WHEEL_E_IN1, WHEEL_E_IN2], GPIO.OUT)
GPIO.setup([WHEEL_D_ENCODER, WHEEL_E_ENCODER], GPIO.IN, pull_up_down=GPIO.PUD_UP)

pwm_d = GPIO.PWM(WHEEL_D_ENA, 500)   # PWM de 500 Hz no Enable da L298N
pwm_e = GPIO.PWM(WHEEL_E_ENA, 500)
pwm_d.start(0)
pwm_e.start(0)

# =====================================================================================
# Encoders
# =====================================================================================
ticks_d = 0   # pulsos acumulados com sinal; nunca zerados (o bridge usa as diferenças)
ticks_e = 0
dir_d = 0     # sentido COMANDADO: +1 frente, -1 ré, 0 solto
dir_e = 0
# Sentido usado para CONTAR os pulsos. O encoder tem um canal só e não mede o sentido, então
# o sentido vem do comando. Mas ele não muda junto com o comando: depois de um PARAR a roda
# ainda gira no embalo, e esses pulsos têm de entrar com o sentido antigo. A troca só acontece
# quando a roda para (nenhum pulso por PARADA_S) ou, por segurança, depois de TROCA_MAX_S.
conta_d = 0
conta_e = 0
t_tick_d = 0.0
t_tick_e = 0.0
t_pedido_d = None
t_pedido_e = None
PARADA_S = 0.04      # s sem pulso = roda parada (equivale a ~0,17 m/s)
TROCA_MAX_S = 0.30   # s: troca o sentido mesmo sem ver a roda parar


def contar_d(channel):
    global ticks_d, t_tick_d
    ticks_d += conta_d
    t_tick_d = time.monotonic()


def contar_e(channel):
    global ticks_e, t_tick_e
    ticks_e += conta_e
    t_tick_e = time.monotonic()


def atualiza_sentido_contagem(agora):
    """Passa o sentido comandado para a contagem só quando a roda parou (ou após TROCA_MAX_S).
    Com comando 0 (PARAR) mantém o sentido antigo, para contar o embalo."""
    global conta_d, conta_e, t_pedido_d, t_pedido_e
    if dir_d == 0 or dir_d == conta_d:
        t_pedido_d = None
    else:
        if t_pedido_d is None:
            t_pedido_d = agora
        if agora - t_tick_d > PARADA_S or agora - t_pedido_d > TROCA_MAX_S:
            conta_d = dir_d
            t_pedido_d = None
    if dir_e == 0 or dir_e == conta_e:
        t_pedido_e = None
    else:
        if t_pedido_e is None:
            t_pedido_e = agora
        if agora - t_tick_e > PARADA_S or agora - t_pedido_e > TROCA_MAX_S:
            conta_e = dir_e
            t_pedido_e = None


# Conta na borda de descida, com debounce de 3 ms. Disco de 20 furos.
GPIO.add_event_detect(WHEEL_D_ENCODER, GPIO.FALLING, callback=contar_d, bouncetime=3)
GPIO.add_event_detect(WHEEL_E_ENCODER, GPIO.FALLING, callback=contar_e, bouncetime=3)


def soltar_motores():
    """IN1 = IN2 = LOW e PWM 0: na L298N o motor fica solto e para por atrito (não é freio).
    Zera o sentido comandado; a contagem segue com o sentido antigo enquanto houver embalo."""
    global dir_d, dir_e
    dir_d = 0
    dir_e = 0
    GPIO.output([WHEEL_D_IN1, WHEEL_D_IN2, WHEEL_E_IN1, WHEEL_E_IN2], GPIO.LOW)
    pwm_d.ChangeDutyCycle(0)
    pwm_e.ChangeDutyCycle(0)


# =====================================================================================
# Túnel do LiDAR
# =====================================================================================
LIDAR_DEV = "/dev/ttyUSB0"
LIDAR_BAUD = 230400
LIDAR_PORT = 8888

def iniciar_tunel_lidar():
    """Sobe o socat do LiDAR em segundo plano (num grupo de processos próprio)."""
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
    """Encerra o socat e eventuais processos filhos."""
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


# =====================================================================================
# Giro no próprio eixo (ESQUERDA / DIREITA), em malha aberta
# Um chute curto para sair do repouso e depois o PWM mínimo que mantém cada roda girando.
# O wheel_base do bringup (0,181) foi calibrado com estes valores.
# =====================================================================================
VEL_GIRO = 42        # PWM % do chute
EXTRA_GIRO_E = 12    # no giro ESQUERDA a roda esquerda vai de ré e não arranca com 42: chute = 54
GIRO_CHUTE = 0.15    # s de chute
GIRO_FRENTE = 33     # roda que vai para a frente (~0,25 m/s; com 25 % não gira)
GIRO_RE_D = 38       # direita de ré (~0,15 a 0,20 m/s)
GIRO_RE_E = 54       # esquerda de ré é mais fraca: só gira a partir de ~45 %


def girar(agora, sentido):
    """sentido +1 = ESQUERDA (anti-horário), -1 = DIREITA."""
    global dir_d, dir_e
    dir_d = sentido
    dir_e = -sentido
    GPIO.output(WHEEL_D_IN1, GPIO.HIGH if sentido > 0 else GPIO.LOW)
    GPIO.output(WHEEL_D_IN2, GPIO.LOW if sentido > 0 else GPIO.HIGH)
    GPIO.output(WHEEL_E_IN1, GPIO.LOW if sentido > 0 else GPIO.HIGH)
    GPIO.output(WHEEL_E_IN2, GPIO.HIGH if sentido > 0 else GPIO.LOW)
    chute = agora - t_estado < GIRO_CHUTE
    if sentido > 0:
        pwm_d.ChangeDutyCycle(VEL_GIRO if chute else GIRO_FRENTE)
        pwm_e.ChangeDutyCycle(VEL_GIRO + EXTRA_GIRO_E if chute else GIRO_RE_E)
    else:
        pwm_d.ChangeDutyCycle(VEL_GIRO if chute else GIRO_RE_D)
        pwm_e.ChangeDutyCycle(VEL_GIRO if chute else GIRO_FRENTE)


# =====================================================================================
# Velocidade por roda: "V,<v_esq>,<v_dir>" (m/s, com sinal)
# Em cada roda: chute de arrancada, depois o PWM da tabela medida (feedforward) somado a uma
# correção lenta pela velocidade medida no encoder (integral).
# A inversão de sentido só acontece com a roda parada (o encoder não mede o sentido).
# =====================================================================================
M_POR_TICK = math.pi * 0.066 / 29.6   # m por pulso: mesma calibração do bringup (wheel_diameter, ticks_per_rev)

# Pares (velocidade em m/s, PWM %) medidos no chão. Na parte baixa, a roda já em movimento
# se mantém com menos PWM do que precisa para sair do repouso (~30 %).
TAB_D_FRENTE = [(0.10, 24), (0.20, 27), (0.35, 30), (0.45, 36), (0.55, 40), (0.62, 46), (0.70, 56), (0.73, 60)]
TAB_E_FRENTE = [(0.10, 25), (0.20, 28), (0.35, 30), (0.45, 36), (0.54, 40), (0.61, 45), (0.72, 55), (0.76, 60)]
TAB_D_RE = [(0.10, 27), (0.25, 29), (0.40, 30), (0.49, 35), (0.57, 40), (0.63, 45), (0.69, 50), (0.73, 60)]
TAB_E_RE = [(0.10, 30), (0.23, 32), (0.37, 36), (0.48, 45), (0.59, 55), (0.71, 60)]  # esquerda de ré é mais fraca

V_MIN_RODA = 0.06      # m/s: abaixo disso a roda fica solta (o bridge já manda 0 ou >= 0,20)
PWM_CHUTE = 36.0       # % de arrancada (do repouso precisa de ~30 %)
PWM_CHUTE_E_RE = 48.0  # % de arrancada da esquerda de ré (só sai do repouso a partir de ~45 %)
T_CHUTE = 0.20         # s de chute
T_PARADA = 0.20        # s sem pulso = roda parada
JANELA_V = 0.40        # s de pulsos usados para estimar a velocidade
KI_V = 20.0            # ganho integral: % de PWM por (m/s de erro x s)
MAX_I_V = 10.0         # limite da correção integral (% de PWM)
PWM_MAX_V = 75.0       # % máximo no modo velocidade


def interp_tabela(tab, v):
    """PWM para a velocidade v (>= 0) por interpolação linear; abaixo do 1º ponto usa o 1º."""
    if v <= tab[0][0]:
        return float(tab[0][1])
    for (v0, p0), (v1, p1) in zip(tab, tab[1:]):
        if v <= v1:
            return p0 + (p1 - p0) * (v - v0) / (v1 - v0)
    return float(tab[-1][1])


class RodaVel:
    """Uma roda no modo velocidade: sentido, chute de arrancada, PWM pela tabela e correção integral."""

    def __init__(self, in1, in2, pwm, tab_f, tab_r, chute_f, chute_r):
        self.in1, self.in2, self.pwm = in1, in2, pwm
        self.tab = {1: tab_f, -1: tab_r}
        self.chute = {1: chute_f, -1: chute_r}
        self.dir = 0              # sentido em que a roda está andando (+1, -1 ou 0)
        self.integral = 0.0
        self.fim_chute = 0.0
        self.hist = deque()       # (t, pulsos) dentro da janela de velocidade
        self.ult_ticks = None
        self.t_mov = 0.0          # último instante em que chegou pulso novo
        self.duty = 0.0
        self.v_med = 0.0

    def sincroniza(self, dir_atual, agora):
        """Ao entrar no modo V vindo de um giro ou do PARAR: herda o sentido atual."""
        self.dir = dir_atual
        self.integral = 0.0
        self.hist.clear()
        self.t_mov = agora

    def _solta(self):
        GPIO.output(self.in1, GPIO.LOW)
        GPIO.output(self.in2, GPIO.LOW)
        self.pwm.ChangeDutyCycle(0)
        self.duty = 0.0

    def _mede(self, agora, ticks):
        """Atualiza v_med (m/s, sem sinal) e diz se a roda está girando (pulso nos últimos T_PARADA)."""
        if ticks != self.ult_ticks:
            self.t_mov = agora
            self.ult_ticks = ticks
        self.hist.append((agora, ticks))
        while len(self.hist) > 2 and agora - self.hist[0][0] > JANELA_V:
            self.hist.popleft()
        dt = self.hist[-1][0] - self.hist[0][0]
        self.v_med = abs(self.hist[-1][1] - self.hist[0][1]) * M_POR_TICK / dt if dt > 0.1 else 0.0
        return agora - self.t_mov < T_PARADA

    def atualiza(self, agora, dt, alvo, ticks):
        """Aplica o alvo (m/s, com sinal). Retorna o sentido comandado da roda (vai para dir_d/dir_e)."""
        girando = self._mede(agora, ticks)
        sinal = 0 if abs(alvo) < V_MIN_RODA else (1 if alvo > 0 else -1)

        if sinal == 0 or (self.dir != 0 and sinal != self.dir):
            # Parar ou inverter: solta, e só libera o sentido quando a roda parou de fato.
            self._solta()
            self.integral = 0.0
            if not girando:
                self.dir = 0
            return self.dir

        if self.dir == 0:                       # partindo do repouso
            self.dir = sinal
            self.fim_chute = agora + T_CHUTE
            self.integral = 0.0
        elif not girando and agora > self.fim_chute + 0.3:
            self.fim_chute = agora + T_CHUTE    # travou no meio do caminho: novo chute

        GPIO.output(self.in1, GPIO.HIGH if sinal > 0 else GPIO.LOW)
        GPIO.output(self.in2, GPIO.LOW if sinal > 0 else GPIO.HIGH)
        ff = interp_tabela(self.tab[sinal], abs(alvo))
        if agora < self.fim_chute:
            duty = max(ff, self.chute[sinal])
        else:
            # Fora do chute: tabela + integral do erro de velocidade, com limite (anti-windup).
            erro = abs(alvo) - self.v_med
            self.integral = max(-MAX_I_V, min(MAX_I_V, self.integral + KI_V * erro * dt))
            duty = ff + self.integral
        self.duty = max(0.0, min(PWM_MAX_V, duty))
        self.pwm.ChangeDutyCycle(self.duty)
        return self.dir


roda_d = RodaVel(WHEEL_D_IN1, WHEEL_D_IN2, pwm_d, TAB_D_FRENTE, TAB_D_RE, PWM_CHUTE, PWM_CHUTE)
roda_e = RodaVel(WHEEL_E_IN1, WHEEL_E_IN2, pwm_e, TAB_E_FRENTE, TAB_E_RE, PWM_CHUTE, PWM_CHUTE_E_RE)

# =====================================================================================
# Laço principal
# =====================================================================================
WATCHDOG_S = 0.25

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", 5005))
sock.settimeout(0.02)   # espera no máximo 20 ms por pacote

estado_atual = "PARAR"
ultimo_estado = "PARAR"
t_estado = 0.0
tempo_ultimo_msg = time.monotonic()
alvo_e = alvo_d = 0.0
ultimo_t_vel = time.monotonic()
ultimo_log_vel = 0.0

print("=" * 60)
print(" Servidor de Motores LORA com Odometria Ativo (Porta UDP 5005)")
print(" Telemetria ativada: responde 'ticks_e,ticks_d' a cada comando")
socat_proc = None

try:
    socat_proc = iniciar_tunel_lidar()
    print("=" * 60)
    while True:
        agora = time.monotonic()

        # 1. Recebe o comando do notebook e responde com os pulsos
        try:
            data, addr = sock.recvfrom(1024)
            estado_atual = data.decode("utf-8", "replace").strip()   # texto inválido vira comando desconhecido = solta
            tempo_ultimo_msg = agora
            if estado_atual.startswith("V,"):
                try:
                    _, ve_txt, vd_txt = estado_atual.split(",")
                    alvo_e, alvo_d = float(ve_txt), float(vd_txt)
                    if not (math.isfinite(alvo_e) and math.isfinite(alvo_d)):
                        raise ValueError
                    estado_atual = "VEL"
                except ValueError:
                    estado_atual = "PARAR"
            sock.sendto(f"{ticks_e},{ticks_d}".encode("utf-8"), addr)
        except socket.timeout:
            if agora - tempo_ultimo_msg > WATCHDOG_S:
                estado_atual = "PARAR"

        # 2. Troca de estado
        if estado_atual != ultimo_estado:
            if estado_atual == "VEL":
                roda_d.sincroniza(dir_d, agora)
                roda_e.sincroniza(dir_e, agora)
                ultimo_t_vel = agora
            t_estado = agora
            ultimo_estado = estado_atual

        # 3. Motores
        if estado_atual == "VEL":
            dt_vel = max(0.0, agora - ultimo_t_vel)
            ultimo_t_vel = agora
            dir_d = roda_d.atualiza(agora, dt_vel, alvo_d, ticks_d)
            dir_e = roda_e.atualiza(agora, dt_vel, alvo_e, ticks_e)
            if agora - ultimo_log_vel >= 0.5:
                ultimo_log_vel = agora
                print(f"[VEL] alvo E={alvo_e:+.2f} D={alvo_d:+.2f} | med E={roda_e.v_med:.2f} D={roda_d.v_med:.2f} m/s "
                      f"| PWM E={roda_e.duty:.0f}% D={roda_d.duty:.0f}% | I E={roda_e.integral:+.1f} D={roda_d.integral:+.1f}")
        elif estado_atual == "ESQUERDA":
            girar(agora, 1)
        elif estado_atual == "DIREITA":
            girar(agora, -1)
        else:
            soltar_motores()   # PARAR, watchdog ou comando desconhecido

        # 4. Sentido de contagem dos encoders
        atualiza_sentido_contagem(time.monotonic())
        time.sleep(0.01)

except KeyboardInterrupt:
    print("\nEncerrando servidor do robô...")
finally:
    soltar_motores()
    pwm_d.stop()
    pwm_e.stop()
    GPIO.cleanup()
    sock.close()
    encerrar_tunel_lidar(socat_proc)
